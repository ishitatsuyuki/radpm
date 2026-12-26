#include "radpm_ipc.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <fstream>
#include <poll.h>
#include <sstream>
#include <string>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace {

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int) { g_stop = 1; }

struct DpmParams {
    bool custom_active = false; // false = auto/default, true = CUSTOM profile
    int gfx_fps = 15;           // TC_sec = 1 / gfx_fps
    int min_freq_step = 5;      // MHz
    int min_act_type = 1;       // 1 = min_freq (allows true idle downclocking)
    int min_act_freq = 0;
    int boost_type = 4;         // 4 = fraction of span
    int boost_freq = 800;       // 80% of span
    int limit_c = 65;           // Target busyness %
    double err_coeff = -0.02;   // P gain
    double err_rate_coeff = 0.0;// D gain (0 to eliminate tick-1 idle drop)

    bool operator==(const DpmParams &o) const {
        return custom_active == o.custom_active && gfx_fps == o.gfx_fps &&
               min_freq_step == o.min_freq_step && min_act_type == o.min_act_type &&
               min_act_freq == o.min_act_freq && boost_type == o.boost_type &&
               boost_freq == o.boost_freq && limit_c == o.limit_c &&
               std::fabs(err_coeff - o.err_coeff) < 1e-4 &&
               std::fabs(err_rate_coeff - o.err_rate_coeff) < 1e-4;
    }
};

struct ClientSnapshot {
    int slot = -1;
    uint32_t pid = 0;
    double fps = 0.0;
    uint32_t ema_us = 0;
    bool recent_spike = false;
    std::string app_name;
};

static std::string detect_amd_card_path() {
    DIR *d = opendir("/sys/class/drm");
    if (!d) return "";
    struct dirent *ent;
    while ((ent = readdir(d)) != nullptr) {
        if (std::strncmp(ent->d_name, "card", 4) != 0) continue;
        if (std::strchr(ent->d_name, '-') != nullptr) continue; // skip connectors
        std::string dev = std::string("/sys/class/drm/") + ent->d_name + "/device";
        std::ifstream vf(dev + "/vendor");
        std::string vendor;
        if (vf && std::getline(vf, vendor) && vendor == "0x1002") {
            std::ifstream pf(dev + "/pp_power_profile_mode");
            if (pf.good()) {
                closedir(d);
                return dev;
            }
        }
    }
    closedir(d);
    return "";
}

static bool write_sysfs(const std::string &path, const std::string &val, bool dry_run) {
    if (dry_run) {
        std::printf("[dry-run] write %s <= \"%s\"\n", path.c_str(), val.c_str());
        return true;
    }
    int fd = open(path.c_str(), O_WRONLY);
    if (fd < 0) {
        std::fprintf(stderr, "radpmd: failed to open %s: %s\n", path.c_str(), strerror(errno));
        return false;
    }
    ssize_t n = write(fd, val.c_str(), val.size());
    int saved = errno;
    close(fd);
    if (n != static_cast<ssize_t>(val.size())) {
        std::fprintf(stderr, "radpmd: failed to write %s: %s\n", path.c_str(), strerror(saved));
        return false;
    }
    return true;
}

// Core principle:
//   - TC = 1/Gfx_FPS should be ~3.5x the frame period T_frame = 1/fps (clamped to [10, 30] Hz)
//     so the EMA averages across multiple frames instead of tracking intra-frame idle.
//   - error_rate_coeff = 0 eliminates immediate tick-1 idle drop.
//   - error_coeff = -0.02..-0.03 keeps steady-state clock ripple < 20 MHz while dropping
//     to min_freq in ~60 ms on true idle.
//   - limit_c = 65% normally (55% if frame-time spikes were recently seen for extra headroom).
static DpmParams compute_target_params(const ClientSnapshot &best) {
    DpmParams p;
    p.custom_active = true;
    double fps = std::max(24.0, std::min(360.0, best.fps));

    // Quantize to coarse steps (10, 15, 20, 25, 30) to reduce pointless SMC churn.
    double raw_gfx_fps = fps / 3.5;
    int quantized = static_cast<int>(std::round(raw_gfx_fps / 5.0)) * 5;
    p.gfx_fps = std::max(10, std::min(30, quantized));

    p.limit_c = best.recent_spike ? 55 : 65;
    p.err_coeff = (fps >= 120.0) ? -0.03 : -0.02;
    p.err_rate_coeff = 0.0;
    p.min_freq_step = 5;
    p.min_act_type = 1;
    p.min_act_freq = 0;
    p.boost_type = 4;
    p.boost_freq = 800;
    return p;
}

// Estimate benefit of issuing an SMC command to transition `cur` -> `tgt`.
// Returns a dimensionless score where >= 1.0 justifies paying the SMC RTOS stutter cost.
static double compute_smc_benefit(const DpmParams &cur, const DpmParams &tgt,
                                  uint64_t idle_duration_ms) {
    if (cur == tgt) return 0.0;

    // Entering CUSTOM from AUTO when a Vulkan client starts presenting: high benefit!
    if (!cur.custom_active && tgt.custom_active) return 3.0;

    // Leaving CUSTOM back to AUTO when all clients stopped: only after sustained idle
    if (cur.custom_active && !tgt.custom_active) {
        return (idle_duration_ms >= 4000) ? 1.5 : 0.0;
    }

    // Both CUSTOM: score how meaningfully the control dynamics actually change
    double tc_cur = 1.0 / cur.gfx_fps;
    double tc_tgt = 1.0 / tgt.gfx_fps;
    double tc_rel = std::fabs(tc_tgt - tc_cur) / tc_cur; // e.g. 0.33 for 15Hz->20Hz

    double lim_diff = std::fabs(static_cast<double>(tgt.limit_c - cur.limit_c));
    double err_rel = std::fabs(tgt.err_coeff - cur.err_coeff) /
                     std::max(0.005, std::fabs(cur.err_coeff));

    // Weighted benefit:
    // - A >= 35% TC change (~1.0), OR a >= 10% limit_c shift (~1.1), OR a >= 50% gain shift (~0.8)
    //   crosses the 1.0 threshold; tiny tweaks stay below 1.0 and skip the SMC command.
    double score = (tc_rel / 0.35) + (lim_diff / 9.0) + (err_rel / 0.65);
    return score;
}

enum SmuProfileAbi {
    ABI_SMU11_10PARAM = 0, // Navi 1x (SMU 11.0) & Navi 2x (SMU 11.0.7+): has MinFreqStep
    ABI_SMU13_14_9PARAM = 1, // Navi 31/32 (SMU 13.0.0/10) & Navi 4x (SMU 14.0.2/3): no MinFreqStep
    ABI_SMU13_0_7_8PARAM = 2, // Navi 33 (SMU 13.0.7): ActHyst/IdlHyst writable, no PD_Data, swapped types
};

static SmuProfileAbi detect_smu_abi(const std::string &card_dev) {
    std::ifstream pf(card_dev + "/pp_power_profile_mode");
    std::string hdr;
    if (!pf || !std::getline(pf, hdr)) return ABI_SMU11_10PARAM;
    if (hdr.find("ActiveHystLimit") != std::string::npos ||
        hdr.find("IdleHystLimit") != std::string::npos) {
        return ABI_SMU13_0_7_8PARAM;
    }
    if (hdr.find("MinFreqType") != std::string::npos ||
        hdr.find("MinFreqStep") != std::string::npos) {
        return ABI_SMU11_10PARAM;
    }
    return ABI_SMU13_14_9PARAM;
}

static const char *abi_name(SmuProfileAbi abi) {
    switch (abi) {
        case ABI_SMU11_10PARAM: return "SMU11(10-param)";
        case ABI_SMU13_14_9PARAM: return "SMU13.0.0/14.0.2(9-param)";
        case ABI_SMU13_0_7_8PARAM: return "SMU13.0.7(8-param)";
    }
    return "unknown";
}

static bool apply_dpm_params(const std::string &card_dev, SmuProfileAbi abi, const DpmParams &cur,
                             const DpmParams &p, bool dry_run) {
    std::string level_path = card_dev + "/power_dpm_force_performance_level";
    std::string profile_path = card_dev + "/pp_power_profile_mode";

    if (!p.custom_active) {
        return write_sysfs(level_path, "auto\n", dry_run);
    }

    // Only write "manual" when transitioning from AUTO -> CUSTOM (avoids extra sysfs/SMC call)
    if (!cur.custom_active) {
        if (!write_sysfs(level_path, "manual\n", dry_run)) return false;
    }

    long lim_c_q16 = static_cast<long>(std::llround(p.limit_c * 65536.0));
    long err_c_q16 = static_cast<long>(std::llround(p.err_coeff * 65536.0));
    long err_rc_q16 = static_cast<long>(std::llround(p.err_rate_coeff * 65536.0));

    std::ostringstream oss;
    if (abi == ABI_SMU11_10PARAM) {
        // Navi 1x / Navi 2x: 6 <clk=0> <FPS> <MinFreqStep> <MinActType> <MinActFreq> <BoostType> <BoostFreq> <limC> <errC> <errRC>
        oss << "6 0 " << p.gfx_fps << " " << p.min_freq_step << " " << p.min_act_type << " "
            << p.min_act_freq << " " << p.boost_type << " " << p.boost_freq << " " << lim_c_q16
            << " " << err_c_q16 << " " << err_rc_q16 << "\n";
    } else if (abi == ABI_SMU13_14_9PARAM) {
        // Navi 31/32 (SMU 13.0.0/10) & Navi 4x (SMU 14.0.2/3): 9 params (MinFreqStep removed)
        oss << "6 0 " << p.gfx_fps << " " << p.min_act_type << " " << p.min_act_freq << " "
            << p.boost_type << " " << p.boost_freq << " " << lim_c_q16 << " " << err_c_q16 << " "
            << err_rc_q16 << "\n";
    } else {
        // Navi 33 (SMU 13.0.7): 8 params, PD_Data not writable, BoosterFreqType before MinActiveFreq!
        // Use ActHyst=1, IdleHyst=30ms, FPS=p.gfx_fps, MinActType=4 (frac), BoostType=4, MinAct=600, Boost=800
        oss << "6 0 1 30 " << p.gfx_fps << " 4 " << p.boost_type << " 600 " << p.boost_freq << "\n";
    }

    return write_sysfs(profile_path, oss.str(), dry_run);
}

static bool pid_alive(uint32_t pid) {
    if (pid == 0) return false;
    return (kill(static_cast<pid_t>(pid), 0) == 0 || errno == EPERM);
}

} // namespace

int main(int argc, char **argv) {
    bool dry_run = false;
    std::string card_dev;
    double benefit_threshold = 1.0;
    uint64_t min_smc_cooldown_ms = 2000;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--dry-run") == 0) {
            dry_run = true;
        } else if (std::strcmp(argv[i], "--card") == 0 && i + 1 < argc) {
            card_dev = argv[++i];
        } else if (std::strcmp(argv[i], "--threshold") == 0 && i + 1 < argc) {
            benefit_threshold = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--cooldown-ms") == 0 && i + 1 < argc) {
            min_smc_cooldown_ms = static_cast<uint64_t>(std::atoll(argv[++i]));
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            std::printf("Usage: radpmd [--dry-run] [--card /sys/class/drm/card0/device] "
                        "[--threshold 1.0] [--cooldown-ms 2000]\n");
            return 0;
        }
    }

    if (card_dev.empty()) {
        card_dev = detect_amd_card_path();
        if (card_dev.empty()) {
            if (dry_run) {
                card_dev = "/sys/class/drm/card0/device";
            } else {
                std::fprintf(stderr, "radpmd: no AMD GPU with pp_power_profile_mode found "
                                     "(use --dry-run or --card)\n");
                return 1;
            }
        }
    }

    const char *shm_name = std::getenv("RADPM_SHM");
    if (!shm_name || !shm_name[0]) shm_name = RADPM_DEFAULT_SHM_NAME;
    const char *sock_path = std::getenv("RADPM_SOCK");
    if (!sock_path || !sock_path[0]) sock_path = RADPM_DEFAULT_SOCK_PATH;

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    // Create shared memory segment
    shm_unlink(shm_name);
    mode_t old_umask = umask(0);
    int shm_fd = shm_open(shm_name, O_CREAT | O_RDWR, 0666);
    umask(old_umask);
    if (shm_fd < 0) {
        std::perror("shm_open");
        return 1;
    }
    if (ftruncate(shm_fd, sizeof(RadpmShm)) != 0) {
        std::perror("ftruncate");
        close(shm_fd);
        return 1;
    }
    void *ptr = mmap(nullptr, sizeof(RadpmShm), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (ptr == MAP_FAILED) {
        std::perror("mmap");
        close(shm_fd);
        return 1;
    }
    std::memset(ptr, 0, sizeof(RadpmShm));
    auto *shm = new (ptr) RadpmShm();
    shm->magic = RADPM_SHM_MAGIC;
    shm->version = RADPM_SHM_VERSION;
    shm->daemon_pid.store(static_cast<uint32_t>(getpid()), std::memory_order_release);

    // Create Unix datagram wake socket
    unlink(sock_path);
    int sock_fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (sock_fd < 0) {
        std::perror("socket");
        return 1;
    }
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path, sizeof(addr.sun_path) - 1);
    old_umask = umask(0);
    int bind_rc = bind(sock_fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr));
    umask(old_umask);
    if (bind_rc != 0) {
        std::perror("bind");
        return 1;
    }

    SmuProfileAbi abi = detect_smu_abi(card_dev);
    std::printf("radpmd: listening on shm=%s sock=%s card=%s abi=%s%s (threshold=%.2f, cooldown=%llums)\n",
                shm_name, sock_path, card_dev.c_str(), abi_name(abi), dry_run ? " [DRY-RUN]" : "",
                benefit_threshold, static_cast<unsigned long long>(min_smc_cooldown_ms));
    std::fflush(stdout);

    DpmParams applied{};
    uint64_t last_smc_cmd_ns = 0;
    uint64_t all_idle_since_ns = 0;

    while (!g_stop) {
        // Sleep until kicked, or sweep every 1000ms if currently in CUSTOM / have active clients
        int timeout_ms = applied.custom_active ? 1000 : 2000;
        struct pollfd pfd { sock_fd, POLLIN, 0 };
        int pr = poll(&pfd, 1, timeout_ms);
        if (pr > 0 && (pfd.revents & POLLIN)) {
            uint8_t buf[64];
            while (recv(sock_fd, buf, sizeof(buf), MSG_DONTWAIT) > 0) {
                // Drain coalesced kicks
            }
        }

        uint64_t now = radpm_now_ns();
        ClientSnapshot fastest{};
        bool found = false;

        for (uint32_t i = 0; i < RADPM_MAX_CLIENTS; ++i) {
            auto &s = shm->slots[i];
            if (s.state.load(std::memory_order_acquire) != RADPM_SLOT_ACTIVE) continue;

            uint32_t pid = s.pid.load(std::memory_order_relaxed);
            if (!pid_alive(pid)) {
                // Reap crashed client slot
                s.state.store(RADPM_SLOT_FREE, std::memory_order_release);
                continue;
            }

            uint64_t last_pres = s.last_present_ns.load(std::memory_order_relaxed);
            if (now > last_pres && (now - last_pres) > 1500000000ULL) {
                // Client hasn't presented in > 1.5s -> not actively presenting
                continue;
            }

            uint32_t ema_us = s.ema_frame_us.load(std::memory_order_acquire);
            if (ema_us == 0) continue; // Wait until client has >=2 frames

            double fps = 1000000.0 / static_cast<double>(ema_us);
            if (!found || ema_us < fastest.ema_us) {
                found = true;
                fastest.slot = static_cast<int>(i);
                fastest.pid = pid;
                fastest.ema_us = ema_us;
                fastest.fps = fps;
                uint64_t spike_ns = s.last_spike_ns.load(std::memory_order_relaxed);
                fastest.recent_spike = (spike_ns != 0 && now > spike_ns &&
                                        (now - spike_ns) < 3000000000ULL);
                fastest.app_name = std::string(s.app_name, strnlen(s.app_name, sizeof(s.app_name)));
            }
        }

        DpmParams target{};
        uint64_t idle_ms = 0;
        if (found) {
            all_idle_since_ns = 0;
            target = compute_target_params(fastest);
        } else {
            target.custom_active = false;
            if (all_idle_since_ns == 0) all_idle_since_ns = now;
            idle_ms = (now - all_idle_since_ns) / 1000000ULL;
        }

        double benefit = compute_smc_benefit(applied, target, idle_ms);
        uint64_t since_cmd_ms =
            (last_smc_cmd_ns == 0) ? min_smc_cooldown_ms : (now - last_smc_cmd_ns) / 1000000ULL;

        if (benefit >= benefit_threshold &&
            (since_cmd_ms >= min_smc_cooldown_ms || (!applied.custom_active && target.custom_active))) {
            if (found) {
                std::printf("radpmd: fastest=%s(pid=%u, %.1f Hz%s) -> CUSTOM "
                            "Gfx_FPS=%d limC=%d errC=%.3f (benefit=%.2f)\n",
                            fastest.app_name.c_str(), fastest.pid, fastest.fps,
                            fastest.recent_spike ? ", SPIKE" : "", target.gfx_fps,
                            target.limit_c, target.err_coeff, benefit);
            } else {
                std::printf("radpmd: no active presenters for %llums -> AUTO (benefit=%.2f)\n",
                            static_cast<unsigned long long>(idle_ms), benefit);
            }
            std::fflush(stdout);

            if (apply_dpm_params(card_dev, abi, applied, target, dry_run)) {
                applied = target;
                last_smc_cmd_ns = now;
            }
        }
    }

    // Restore AUTO on clean shutdown if we modified DPM
    if (applied.custom_active) {
        DpmParams auto_p{};
        auto_p.custom_active = false;
        apply_dpm_params(card_dev, abi, applied, auto_p, dry_run);
    }

    close(sock_fd);
    unlink(sock_path);
    munmap(shm, sizeof(RadpmShm));
    close(shm_fd);
    shm_unlink(shm_name);
    return 0;
}
