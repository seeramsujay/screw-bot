#pragma once
#include <stdint.h>

static constexpr uint16_t HDR_TELEMETRY = 0xAA55;
static constexpr uint16_t HDR_CMD       = 0x55AA;
static constexpr uint16_t HDR_BIN_DROP  = 0xCC33;
static constexpr uint16_t HDR_BIN_ACK   = 0x33CC;
static constexpr uint16_t HDR_CLK_PING  = 0xA55A;
static constexpr uint16_t HDR_CLK_PONG  = 0x5AA5;
static constexpr uint16_t HDR_TOF       = 0x7EF0;
static constexpr uint8_t  TOF_MAX_ZONES = 64;

static constexpr uint8_t FLAG_BUMPER     = 0x01;
static constexpr uint8_t FLAG_DRUM_STALL = 0x02;

#pragma pack(push, 1)
struct TelemetryPacket {
    uint16_t header;
    uint32_t seq;
    uint64_t rover_timestamp_us;
    int32_t enc_l_ticks;
    int32_t enc_r_ticks;
    float gyro_z_rads;
    float accel_z_ms2;
    uint8_t flags;
    uint8_t crc8;
};

struct VelocityCommandPacket {
    uint16_t header;
    uint32_t seq;
    float linear_v_ms;
    float angular_w_rads;
    uint8_t drum_pwm;
    uint8_t crc8;
};

struct BinDropPacket {
    uint16_t header;
    uint32_t event_id;
    uint64_t drop_timestamp_us;
    uint8_t bin_id;
    uint16_t peak_piezo_mv;
    uint16_t frame_noise_mv;
    uint8_t crc8;
};

struct BinAckPacket {
    uint16_t header;
    uint32_t event_id;
};

struct ClockPingPacket {
    uint16_t header;
    uint32_t seq;
    uint64_t t1_dock_us;
};

struct ClockPongPacket {
    uint16_t header;
    uint32_t seq;
    uint64_t t1_dock_us;
    uint64_t t2_esp_rx_us;
    uint64_t t3_esp_tx_us;
};

// Rotating ToF head frame. Variable length on the wire:
// header fields, then n_zones x uint16 dist_mm (0 = no valid target), then crc8.
struct ToFFrameHeader {
    uint16_t header;
    uint32_t seq;
    uint64_t rover_timestamp_us;  // middle of the integration window
    int16_t  angle_cdeg;          // head angle vs rover forward, CCW +
    uint8_t  n_zones;
};

struct FpvChunkHeader {
    uint16_t frame_id;
    uint8_t chunk_idx;
    uint8_t total_chunks;
};
#pragma pack(pop)

inline uint8_t crc8_maxim(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
        }
    }
    return crc;
}
