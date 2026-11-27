#include <Arduino.h>
#include "protocol.h"

void udp_comms_send_bin_drop(const BinDropPacket& pkt);
bool udp_comms_poll_bin_ack(uint32_t* out_event_id);

static constexpr uint8_t PIN_PIEZO_BIN1 = 11;
static constexpr uint8_t PIN_PIEZO_BIN2 = 12;
static constexpr uint8_t PIN_PIEZO_BIN3 = 13;
static constexpr uint8_t PIN_PIEZO_REF  = 14;
static constexpr uint64_t NOISE_GATE_US = 10000; // +/- 10 ms frame shock blanking

static volatile uint64_t s_last_ref_us = 0;
static volatile uint64_t s_pending_ts[3] = {0, 0, 0};

struct QueueSlot {
    bool active;
    BinDropPacket pkt;
    uint32_t last_tx_ms;
};
static QueueSlot s_queue[64];
static uint32_t s_event_seq = 0;

void IRAM_ATTR isr_piezo_ref()  { s_last_ref_us = static_cast<uint64_t>(esp_timer_get_time()); }
void IRAM_ATTR isr_piezo_bin1() { s_pending_ts[0] = static_cast<uint64_t>(esp_timer_get_time()); }
void IRAM_ATTR isr_piezo_bin2() { s_pending_ts[1] = static_cast<uint64_t>(esp_timer_get_time()); }
void IRAM_ATTR isr_piezo_bin3() { s_pending_ts[2] = static_cast<uint64_t>(esp_timer_get_time()); }

void piezo_bins_init() {
    pinMode(PIN_PIEZO_BIN1, INPUT);
    pinMode(PIN_PIEZO_BIN2, INPUT);
    pinMode(PIN_PIEZO_BIN3, INPUT);
    pinMode(PIN_PIEZO_REF, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_PIEZO_REF), isr_piezo_ref, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_PIEZO_BIN1), isr_piezo_bin1, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_PIEZO_BIN2), isr_piezo_bin2, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_PIEZO_BIN3), isr_piezo_bin3, RISING);
    memset(s_queue, 0, sizeof(s_queue));
}

void piezo_bins_poll_and_send() {
    noInterrupts();
    uint64_t ref_us = s_last_ref_us;
    uint64_t ts[3] = {s_pending_ts[0], s_pending_ts[1], s_pending_ts[2]};
    s_pending_ts[0] = s_pending_ts[1] = s_pending_ts[2] = 0;
    interrupts();

    for (uint8_t i = 0; i < 3; ++i) {
        if (ts[i] == 0) continue;
        uint64_t diff = (ts[i] > ref_us) ? (ts[i] - ref_us) : (ref_us - ts[i]);
        if (diff <= NOISE_GATE_US) continue; // Reject chassis shock / vibrator noise

        for (auto& slot : s_queue) {
            if (!slot.active) {
                slot.active = true;
                slot.last_tx_ms = 0;
                slot.pkt.header = HDR_BIN_DROP;
                slot.pkt.event_id = ++s_event_seq;
                slot.pkt.drop_timestamp_us = ts[i];
                slot.pkt.bin_id = i + 1;
                slot.pkt.peak_piezo_mv = 2500;
                slot.pkt.frame_noise_mv = 120;
                slot.pkt.crc8 = crc8_maxim(
                    reinterpret_cast<const uint8_t*>(&slot.pkt), sizeof(BinDropPacket) - 1
                );
                break;
            }
        }
    }

    uint32_t ack_id = 0;
    while (udp_comms_poll_bin_ack(&ack_id)) {
        for (auto& slot : s_queue) {
            if (slot.active && slot.pkt.event_id == ack_id) {
                slot.active = false;
            }
        }
    }

    uint32_t now_ms = millis();
    for (auto& slot : s_queue) {
        if (slot.active && (now_ms - slot.last_tx_ms >= 50)) {
            udp_comms_send_bin_drop(slot.pkt);
            slot.last_tx_ms = now_ms;
        }
    }
}
