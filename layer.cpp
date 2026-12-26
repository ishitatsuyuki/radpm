#include "radpm_ipc.h"

#include <vulkan/vulkan.h>
#include <vulkan/vk_layer.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <unordered_map>

namespace {

static void *dispatch_key(void *handle) {
    return *(void **)handle;
}

struct InstanceData {
    PFN_vkGetInstanceProcAddr next_gipa = nullptr;
    PFN_vkDestroyInstance destroy_instance = nullptr;
    char app_name[64] = "vulkan_app";
};

struct DeviceData {
    PFN_vkGetDeviceProcAddr next_gdpa = nullptr;
    PFN_vkDestroyDevice destroy_device = nullptr;
    PFN_vkCreateSwapchainKHR create_swapchain = nullptr;
    PFN_vkDestroySwapchainKHR destroy_swapchain = nullptr;
    PFN_vkQueuePresentKHR queue_present = nullptr;
    char app_name[64] = "vulkan_app";
};

// Shared-memory + threshold-kick client state (per-process, lock-free hot path)
struct ShmClient {
    RadpmShm *shm = nullptr;
    int shm_fd = -1;
    int sock_fd = -1;
    struct sockaddr_un sock_addr {};
    socklen_t sock_addr_len = 0;

    int slot_idx = -1;
    std::atomic<int> swapchain_count{0};
    std::mutex init_mu;

    // Hot-path frame pacing state (updated on present)
    uint64_t prev_present_ns = 0;
    double ema_us = 0.0;
    uint32_t frame_num = 0;
    uint64_t last_attach_try_ns = 0;

    const char *shm_name() const {
        const char *env = std::getenv("RADPM_SHM");
        return (env && env[0]) ? env : RADPM_DEFAULT_SHM_NAME;
    }
    const char *sock_path() const {
        const char *env = std::getenv("RADPM_SOCK");
        return (env && env[0]) ? env : RADPM_DEFAULT_SOCK_PATH;
    }

    void send_kick(RadpmKickReason reason) {
        if (sock_fd < 0) return;
        uint8_t msg[2] = {static_cast<uint8_t>(reason),
                          static_cast<uint8_t>(slot_idx >= 0 ? slot_idx : 0xff)};
        (void)sendto(sock_fd, msg, sizeof(msg), MSG_DONTWAIT,
                     reinterpret_cast<struct sockaddr *>(&sock_addr), sock_addr_len);
    }

    bool ensure_attached(const char *app_name) {
        if (shm && slot_idx >= 0) {
            // Verify daemon hasn't recreated/invalidated shm
            if (shm->magic == RADPM_SHM_MAGIC && shm->version == RADPM_SHM_VERSION)
                return true;
        }
        uint64_t now = radpm_now_ns();
        // Throttle reconnect attempts to once per 2s when daemon is not running
        if (now - last_attach_try_ns < 2000000000ULL) return false;

        std::lock_guard<std::mutex> lk(init_mu);
        if (shm && slot_idx >= 0) return true;
        last_attach_try_ns = now;

        if (!shm) {
            int fd = shm_open(shm_name(), O_RDWR, 0);
            if (fd < 0) return false;
            void *p = mmap(nullptr, sizeof(RadpmShm), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if (p == MAP_FAILED) {
                close(fd);
                return false;
            }
            RadpmShm *cand = static_cast<RadpmShm *>(p);
            if (cand->magic != RADPM_SHM_MAGIC || cand->version != RADPM_SHM_VERSION) {
                munmap(p, sizeof(RadpmShm));
                close(fd);
                return false;
            }
            shm_fd = fd;
            shm = cand;
        }

        if (sock_fd < 0) {
            sock_fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
            if (sock_fd >= 0) {
                std::memset(&sock_addr, 0, sizeof(sock_addr));
                sock_addr.sun_family = AF_UNIX;
                std::strncpy(sock_addr.sun_path, sock_path(), sizeof(sock_addr.sun_path) - 1);
                sock_addr_len = sizeof(sock_addr);
            }
        }

        // Claim a free slot atomically
        uint32_t my_pid = static_cast<uint32_t>(getpid());
        for (uint32_t i = 0; i < RADPM_MAX_CLIENTS; ++i) {
            uint32_t expected = RADPM_SLOT_FREE;
            if (shm->slots[i].state.compare_exchange_strong(expected, RADPM_SLOT_ACTIVE,
                                                            std::memory_order_acq_rel)) {
                auto &s = shm->slots[i];
                s.pid.store(my_pid, std::memory_order_relaxed);
                s.generation.fetch_add(1, std::memory_order_relaxed);
                s.flags.store(0, std::memory_order_relaxed);
                s.last_present_ns.store(now, std::memory_order_relaxed);
                s.frame_count.store(0, std::memory_order_relaxed);
                s.ema_frame_us.store(0, std::memory_order_relaxed);
                s.recent_spike_us.store(0, std::memory_order_relaxed);
                s.last_spike_ns.store(0, std::memory_order_relaxed);
                s.kicked_fps_x100.store(0, std::memory_order_relaxed);
                s.last_kick_ns.store(now, std::memory_order_relaxed);
                std::strncpy(s.app_name, app_name ? app_name : "vulkan_app",
                             sizeof(s.app_name) - 1);
                s.app_name[sizeof(s.app_name) - 1] = '\0';
                slot_idx = static_cast<int>(i);
                shm->wake_seq.fetch_add(1, std::memory_order_release);
                send_kick(RADPM_KICK_REGISTER);
                return true;
            }
        }
        return false;
    }

    void detach() {
        std::lock_guard<std::mutex> lk(init_mu);
        if (shm && slot_idx >= 0) {
            auto &s = shm->slots[slot_idx];
            s.state.store(RADPM_SLOT_CLOSING, std::memory_order_release);
            s.pid.store(0, std::memory_order_relaxed);
            s.state.store(RADPM_SLOT_FREE, std::memory_order_release);
            shm->wake_seq.fetch_add(1, std::memory_order_release);
            send_kick(RADPM_KICK_UNREGISTER);
            slot_idx = -1;
        }
        if (shm) {
            munmap(shm, sizeof(RadpmShm));
            shm = nullptr;
        }
        if (shm_fd >= 0) {
            close(shm_fd);
            shm_fd = -1;
        }
        if (sock_fd >= 0) {
            close(sock_fd);
            sock_fd = -1;
        }
    }

    void on_present(const char *app_name) {
        if (!ensure_attached(app_name)) return;
        uint64_t now = radpm_now_ns();
        auto &s = shm->slots[slot_idx];

        uint64_t prev = prev_present_ns;
        prev_present_ns = now;
        frame_num++;

        s.last_present_ns.store(now, std::memory_order_relaxed);
        s.frame_count.fetch_add(1, std::memory_order_relaxed);

        if (prev == 0 || now <= prev) return;
        double dt_us = static_cast<double>(now - prev) / 1000.0;
        // Clamp extreme pauses (> 500 ms) so EMA doesn't get poisoned by alt-tab/loading
        if (dt_us > 500000.0) {
            ema_us = 0.0;
            return;
        }

        bool is_spike = false;
        if (ema_us <= 0.0) {
            ema_us = dt_us;
        } else {
            if (dt_us > ema_us * 1.35 && dt_us > 12000.0) {
                is_spike = true;
                s.recent_spike_us.store(static_cast<uint32_t>(dt_us), std::memory_order_relaxed);
                s.last_spike_ns.store(now, std::memory_order_relaxed);
            }
            // Fast-ish EMA (alpha = 0.125) over frame intervals
            ema_us = ema_us * 0.875 + dt_us * 0.125;
        }

        uint32_t cur_ema_us = static_cast<uint32_t>(ema_us + 0.5);
        s.ema_frame_us.store(cur_ema_us, std::memory_order_release);

        // Threshold-based kick: avoid syscalls on steady-state frames!
        if (cur_ema_us == 0) return;
        uint32_t cur_fps_x100 = static_cast<uint32_t>(100000000.0 / ema_us);
        uint32_t last_fps_x100 = s.kicked_fps_x100.load(std::memory_order_relaxed);
        uint64_t last_kick = s.last_kick_ns.load(std::memory_order_relaxed);
        uint64_t since_kick_ns = (now > last_kick) ? (now - last_kick) : 0;

        bool should_kick = false;
        RadpmKickReason reason = RADPM_KICK_FPS_CHANGE;

        // First stable FPS estimate after 5 frames
        if (last_fps_x100 == 0 && frame_num >= 5) {
            should_kick = true;
            reason = RADPM_KICK_FPS_CHANGE;
        } else if (since_kick_ns >= 250000000ULL) { // >= 250 ms cooldown per client
            double rel_diff = (last_fps_x100 > 0)
                                  ? std::fabs(static_cast<double>(cur_fps_x100) -
                                              static_cast<double>(last_fps_x100)) /
                                        static_cast<double>(last_fps_x100)
                                  : 1.0;
            if (rel_diff >= 0.15) {
                should_kick = true;
                reason = RADPM_KICK_FPS_CHANGE;
            } else if (is_spike && since_kick_ns >= 500000000ULL) {
                should_kick = true;
                reason = RADPM_KICK_SPIKE;
            }
        }

        if (should_kick) {
            s.kicked_fps_x100.store(cur_fps_x100, std::memory_order_relaxed);
            s.last_kick_ns.store(now, std::memory_order_relaxed);
            shm->wake_seq.fetch_add(1, std::memory_order_release);
            send_kick(reason);
        }
    }

    ~ShmClient() { detach(); }
};

static ShmClient g_client;
static std::mutex g_map_mu;
static std::unordered_map<void *, InstanceData> g_instances;
static std::unordered_map<void *, DeviceData> g_devices;

static VkLayerInstanceCreateInfo *get_chain_info(const VkInstanceCreateInfo *pCreateInfo,
                                                 VkLayerFunction func) {
    auto *chain = const_cast<VkLayerInstanceCreateInfo *>(
        static_cast<const VkLayerInstanceCreateInfo *>(pCreateInfo->pNext));
    while (chain &&
           !(chain->sType == VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO &&
             chain->function == func)) {
        chain = const_cast<VkLayerInstanceCreateInfo *>(
            static_cast<const VkLayerInstanceCreateInfo *>(chain->pNext));
    }
    return chain;
}

static VkLayerDeviceCreateInfo *get_chain_info(const VkDeviceCreateInfo *pCreateInfo,
                                               VkLayerFunction func) {
    auto *chain = const_cast<VkLayerDeviceCreateInfo *>(
        static_cast<const VkLayerDeviceCreateInfo *>(pCreateInfo->pNext));
    while (chain &&
           !(chain->sType == VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO &&
             chain->function == func)) {
        chain = const_cast<VkLayerDeviceCreateInfo *>(
            static_cast<const VkLayerDeviceCreateInfo *>(chain->pNext));
    }
    return chain;
}

VKAPI_ATTR VkResult VKAPI_CALL radpm_CreateInstance(const VkInstanceCreateInfo *pCreateInfo,
                                                    const VkAllocationCallbacks *pAllocator,
                                                    VkInstance *pInstance) {
    auto *chain = get_chain_info(pCreateInfo, VK_LAYER_LINK_INFO);
    if (!chain || !chain->u.pLayerInfo) return VK_ERROR_INITIALIZATION_FAILED;

    PFN_vkGetInstanceProcAddr gipa = chain->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    chain->u.pLayerInfo = chain->u.pLayerInfo->pNext;

    auto create_inst = reinterpret_cast<PFN_vkCreateInstance>(gipa(nullptr, "vkCreateInstance"));
    if (!create_inst) return VK_ERROR_INITIALIZATION_FAILED;

    VkResult res = create_inst(pCreateInfo, pAllocator, pInstance);
    if (res != VK_SUCCESS) return res;

    InstanceData data;
    data.next_gipa = gipa;
    data.destroy_instance =
        reinterpret_cast<PFN_vkDestroyInstance>(gipa(*pInstance, "vkDestroyInstance"));
    if (pCreateInfo->pApplicationInfo && pCreateInfo->pApplicationInfo->pApplicationName) {
        std::strncpy(data.app_name, pCreateInfo->pApplicationInfo->pApplicationName,
                     sizeof(data.app_name) - 1);
        data.app_name[sizeof(data.app_name) - 1] = '\0';
    }

    std::lock_guard<std::mutex> lk(g_map_mu);
    g_instances[dispatch_key(*pInstance)] = data;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL radpm_DestroyInstance(VkInstance instance,
                                                 const VkAllocationCallbacks *pAllocator) {
    if (!instance) return;
    PFN_vkDestroyInstance fn = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        auto it = g_instances.find(dispatch_key(instance));
        if (it != g_instances.end()) {
            fn = it->second.destroy_instance;
            g_instances.erase(it);
        }
    }
    if (fn) fn(instance, pAllocator);
}

VKAPI_ATTR VkResult VKAPI_CALL radpm_CreateDevice(VkPhysicalDevice physicalDevice,
                                                  const VkDeviceCreateInfo *pCreateInfo,
                                                  const VkAllocationCallbacks *pAllocator,
                                                  VkDevice *pDevice) {
    auto *chain = get_chain_info(pCreateInfo, VK_LAYER_LINK_INFO);
    if (!chain || !chain->u.pLayerInfo) return VK_ERROR_INITIALIZATION_FAILED;

    PFN_vkGetInstanceProcAddr gipa = chain->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr gdpa = chain->u.pLayerInfo->pfnNextGetDeviceProcAddr;
    chain->u.pLayerInfo = chain->u.pLayerInfo->pNext;

    auto create_dev = reinterpret_cast<PFN_vkCreateDevice>(gipa(nullptr, "vkCreateDevice"));
    if (!create_dev) return VK_ERROR_INITIALIZATION_FAILED;

    VkResult res = create_dev(physicalDevice, pCreateInfo, pAllocator, pDevice);
    if (res != VK_SUCCESS) return res;

    DeviceData data;
    data.next_gdpa = gdpa;
    data.destroy_device =
        reinterpret_cast<PFN_vkDestroyDevice>(gdpa(*pDevice, "vkDestroyDevice"));
    data.create_swapchain =
        reinterpret_cast<PFN_vkCreateSwapchainKHR>(gdpa(*pDevice, "vkCreateSwapchainKHR"));
    data.destroy_swapchain =
        reinterpret_cast<PFN_vkDestroySwapchainKHR>(gdpa(*pDevice, "vkDestroySwapchainKHR"));
    data.queue_present =
        reinterpret_cast<PFN_vkQueuePresentKHR>(gdpa(*pDevice, "vkQueuePresentKHR"));

    std::lock_guard<std::mutex> lk(g_map_mu);
    auto iit = g_instances.find(dispatch_key(physicalDevice));
    if (iit != g_instances.end()) {
        std::memcpy(data.app_name, iit->second.app_name, sizeof(data.app_name));
    }
    g_devices[dispatch_key(*pDevice)] = data;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL radpm_DestroyDevice(VkDevice device,
                                               const VkAllocationCallbacks *pAllocator) {
    if (!device) return;
    PFN_vkDestroyDevice fn = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        auto it = g_devices.find(dispatch_key(device));
        if (it != g_devices.end()) {
            fn = it->second.destroy_device;
            g_devices.erase(it);
        }
    }
    if (fn) fn(device, pAllocator);
}

VKAPI_ATTR VkResult VKAPI_CALL radpm_CreateSwapchainKHR(VkDevice device,
                                                        const VkSwapchainCreateInfoKHR *pCreateInfo,
                                                        const VkAllocationCallbacks *pAllocator,
                                                        VkSwapchainKHR *pSwapchain) {
    DeviceData dev;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        dev = g_devices[dispatch_key(device)];
    }
    VkResult res = dev.create_swapchain(device, pCreateInfo, pAllocator, pSwapchain);
    if (res == VK_SUCCESS) {
        g_client.swapchain_count.fetch_add(1, std::memory_order_relaxed);
        g_client.ensure_attached(dev.app_name);
    }
    return res;
}

VKAPI_ATTR void VKAPI_CALL radpm_DestroySwapchainKHR(VkDevice device,
                                                     VkSwapchainKHR swapchain,
                                                     const VkAllocationCallbacks *pAllocator) {
    DeviceData dev;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        dev = g_devices[dispatch_key(device)];
    }
    dev.destroy_swapchain(device, swapchain, pAllocator);
    if (g_client.swapchain_count.fetch_sub(1, std::memory_order_relaxed) == 1) {
        g_client.detach();
    }
}

VKAPI_ATTR VkResult VKAPI_CALL radpm_QueuePresentKHR(VkQueue queue,
                                                     const VkPresentInfoKHR *pPresentInfo) {
    DeviceData dev;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        dev = g_devices[dispatch_key(queue)];
    }
    VkResult res = dev.queue_present(queue, pPresentInfo);
    if (res == VK_SUCCESS || res == VK_SUBOPTIMAL_KHR) {
        g_client.on_present(dev.app_name);
    }
    return res;
}

} // namespace

extern "C" {

VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL radpm_GetDeviceProcAddr(VkDevice device,
                                                                 const char *pName) {
    if (!pName) return nullptr;
    if (std::strcmp(pName, "vkGetDeviceProcAddr") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_GetDeviceProcAddr);
    if (std::strcmp(pName, "vkDestroyDevice") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_DestroyDevice);
    if (std::strcmp(pName, "vkCreateSwapchainKHR") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_CreateSwapchainKHR);
    if (std::strcmp(pName, "vkDestroySwapchainKHR") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_DestroySwapchainKHR);
    if (std::strcmp(pName, "vkQueuePresentKHR") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_QueuePresentKHR);

    PFN_vkGetDeviceProcAddr next = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        auto it = g_devices.find(dispatch_key(device));
        if (it != g_devices.end()) next = it->second.next_gdpa;
    }
    return next ? next(device, pName) : nullptr;
}

VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL radpm_GetInstanceProcAddr(VkInstance instance,
                                                                   const char *pName) {
    if (!pName) return nullptr;
    if (std::strcmp(pName, "vkGetInstanceProcAddr") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_GetInstanceProcAddr);
    if (std::strcmp(pName, "vkCreateInstance") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_CreateInstance);
    if (std::strcmp(pName, "vkDestroyInstance") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_DestroyInstance);
    if (std::strcmp(pName, "vkCreateDevice") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_CreateDevice);
    if (std::strcmp(pName, "vkGetDeviceProcAddr") == 0)
        return reinterpret_cast<PFN_vkVoidFunction>(radpm_GetDeviceProcAddr);

    PFN_vkGetInstanceProcAddr next = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_map_mu);
        auto it = g_instances.find(dispatch_key(instance));
        if (it != g_instances.end()) next = it->second.next_gipa;
    }
    return next ? next(instance, pName) : nullptr;
}

VKAPI_ATTR VkResult VKAPI_CALL
vkNegotiateLoaderLayerInterfaceVersion(VkNegotiateLayerInterface *pVersionStruct) {
    if (!pVersionStruct || pVersionStruct->sType != LAYER_NEGOTIATE_INTERFACE_STRUCT)
        return VK_ERROR_INITIALIZATION_FAILED;
    if (pVersionStruct->loaderLayerInterfaceVersion >= 2) {
        pVersionStruct->loaderLayerInterfaceVersion = 2;
        pVersionStruct->pfnGetInstanceProcAddr = radpm_GetInstanceProcAddr;
        pVersionStruct->pfnGetDeviceProcAddr = radpm_GetDeviceProcAddr;
        pVersionStruct->pfnGetPhysicalDeviceProcAddr = nullptr;
    }
    return VK_SUCCESS;
}

} // extern "C"
