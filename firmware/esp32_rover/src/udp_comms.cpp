#include <Arduino.h>
#include <WiFiUdp.h>
#include "protocol.h"

static WiFiUDP s_udp_telem;
static WiFiUDP s_udp_cmd;
static WiFiUDP s_udp_bindrop;
static WiFiUDP s_udp_clk;
static IPAddress s_dock_addr;

void udp_comms_init(const char* dock_ip) {
    s_dock_addr.fromString(dock_ip);
    s_udp_telem.begin(5005);
    s_udp_cmd.begin(5006);
    s_udp_bindrop.begin(5007);
    s_udp_clk.begin(5009);
}

void udp_comms_send_telemetry(const TelemetryPacket& pkt) {
    s_udp_telem.beginPacket(s_dock_addr, 5005);
    s_udp_telem.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    s_udp_telem.endPacket();
}

bool udp_comms_poll_cmd(VelocityCommandPacket* out_cmd, uint32_t* out_last_rx_ms) {
    int size = s_udp_cmd.parsePacket();
    if (size != sizeof(VelocityCommandPacket)) return false;
    VelocityCommandPacket pkt{};
    s_udp_cmd.read(reinterpret_cast<uint8_t*>(&pkt), sizeof(pkt));
    if (pkt.header != HDR_CMD) return false;
    if (crc8_maxim(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1) != pkt.crc8) return false;
    *out_cmd = pkt;
    *out_last_rx_ms = millis();
    return true;
}

void udp_comms_send_bin_drop(const BinDropPacket& pkt) {
    s_udp_bindrop.beginPacket(s_dock_addr, 5007);
    s_udp_bindrop.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
    s_udp_bindrop.endPacket();
}

bool udp_comms_poll_bin_ack(uint32_t* out_event_id) {
    int size = s_udp_bindrop.parsePacket();
    if (size != sizeof(BinAckPacket)) return false;
    BinAckPacket ack{};
    s_udp_bindrop.read(reinterpret_cast<uint8_t*>(&ack), sizeof(ack));
    if (ack.header != HDR_BIN_ACK) return false;
    *out_event_id = ack.event_id;
    return true;
}

void udp_comms_poll_clock_sync() {
    int size = s_udp_clk.parsePacket();
    if (size != sizeof(ClockPingPacket)) return;
    uint64_t t2 = static_cast<uint64_t>(esp_timer_get_time());
    ClockPingPacket ping{};
    s_udp_clk.read(reinterpret_cast<uint8_t*>(&ping), sizeof(ping));
    if (ping.header != HDR_CLK_PING) return;

    ClockPongPacket pong{};
    pong.header = HDR_CLK_PONG;
    pong.seq = ping.seq;
    pong.t1_dock_us = ping.t1_dock_us;
    pong.t2_esp_rx_us = t2;
    pong.t3_esp_tx_us = static_cast<uint64_t>(esp_timer_get_time());

    s_udp_clk.beginPacket(s_dock_addr, 5009);
    s_udp_clk.write(reinterpret_cast<const uint8_t*>(&pong), sizeof(pong));
    s_udp_clk.endPacket();
}
