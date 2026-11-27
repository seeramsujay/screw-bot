#include <Arduino.h>
#include <WiFiUdp.h>
#include <esp_camera.h>
#include "protocol.h"

static WiFiUDP s_udp_fpv;
static IPAddress s_dock_addr;
static uint16_t s_frame_id = 0;
static constexpr size_t CHUNK_PAYLOAD_BYTES = 512;

void udp_camera_init(const char* dock_ip) {
    s_dock_addr.fromString(dock_ip);
    s_udp_fpv.begin(5008);

    camera_config_t cfg{};
    cfg.pixel_format = PIXFORMAT_JPEG;
    cfg.frame_size = FRAMESIZE_SVGA; // 800x600
    cfg.jpeg_quality = 20;
    cfg.fb_count = 2;
    cfg.xclk_freq_hz = 20000000;
    cfg.grab_mode = CAMERA_GRAB_LATEST;
    esp_camera_init(&cfg);
}

void udp_camera_stream_frame() {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return;

    uint8_t total_chunks = static_cast<uint8_t>((fb->len + CHUNK_PAYLOAD_BYTES - 1) / CHUNK_PAYLOAD_BYTES);
    uint16_t fid = ++s_frame_id;
    uint8_t buf[sizeof(FpvChunkHeader) + CHUNK_PAYLOAD_BYTES];

    for (uint8_t idx = 0; idx < total_chunks; ++idx) {
        size_t offset = static_cast<size_t>(idx) * CHUNK_PAYLOAD_BYTES;
        size_t chunk_len = min(CHUNK_PAYLOAD_BYTES, fb->len - offset);
        FpvChunkHeader hdr{fid, idx, total_chunks};
        memcpy(buf, &hdr, sizeof(hdr));
        memcpy(buf + sizeof(hdr), fb->buf + offset, chunk_len);

        s_udp_fpv.beginPacket(s_dock_addr, 5008);
        s_udp_fpv.write(buf, sizeof(hdr) + chunk_len);
        s_udp_fpv.endPacket();
    }
    esp_camera_fb_return(fb);
}
