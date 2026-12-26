#pragma once

#include <atomic>
#include <cstdint>
#include <ctime>

#define RADPM_SHM_MAGIC 0x5244504Du /* "RDPM" */
#define RADPM_SHM_VERSION 1u
#define RADPM_MAX_CLIENTS 64u
#define RADPM_DEFAULT_SHM_NAME "/radpm_shm_v1"
#define RADPM_DEFAULT_SOCK_PATH "/tmp/radpm.sock"

enum RadpmSlotState : uint32_t {
    RADPM_SLOT_FREE = 0,
    RADPM_SLOT_ACTIVE = 1,
    RADPM_SLOT_CLOSING = 2,
};

enum RadpmKickReason : uint8_t {
    RADPM_KICK_REGISTER = 1,
    RADPM_KICK_UNREGISTER = 2,
    RADPM_KICK_FPS_CHANGE = 3,
    RADPM_KICK_SPIKE = 4,
};

struct alignas(64) RadpmClientSlot {
    std::atomic<uint32_t> state;
    std::atomic<uint32_t> pid;
    std::atomic<uint32_t> generation;
    std::atomic<uint32_t> flags;

    std::atomic<uint64_t> last_present_ns;
    std::atomic<uint64_t> frame_count;

    // Exponentially smoothed frame interval in microseconds (0 if <2 frames)
    std::atomic<uint32_t> ema_frame_us;
    // Recent max frame time in microseconds (decayed/cleared by client)
    std::atomic<uint32_t> recent_spike_us;
    // Monotonic timestamp (ns) of last spike
    std::atomic<uint64_t> last_spike_ns;

    // Last FPS (x100) reported via kick, used for threshold gating
    std::atomic<uint32_t> kicked_fps_x100;
    std::atomic<uint64_t> last_kick_ns;

    char app_name[64];
};

struct RadpmShm {
    uint32_t magic;
    uint32_t version;
    std::atomic<uint32_t> daemon_pid;
    std::atomic<uint32_t> wake_seq;
    RadpmClientSlot slots[RADPM_MAX_CLIENTS];
};

static inline uint64_t radpm_now_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}
