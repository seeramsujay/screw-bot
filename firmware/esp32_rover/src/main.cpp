#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "protocol.h"

// Module entry points
void motor_odometry_init();
void motor_odometry_step(float v_cmd, float w_cmd, uint8_t drum_pwm, float dt_s, int32_t* out_enc_l, int32_t* out_enc_r);
void motor_stop_all();

void imu_init();
void imu_read(float* out_gyro_z_rads, float* out_accel_z_ms2);

void piezo_bins_init();
void piezo_bins_poll_and_send();

void udp_comms_init(const char* dock_ip);
bool udp_comms_poll_cmd(VelocityCommandPacket* out_cmd, uint32_t* out_last_rx_ms);
void udp_comms_send_telemetry(const TelemetryPacket& pkt);
void udp_comms_poll_clock_sync();

bool tof_head_init(const char* dock_ip);
void tof_head_stop();

void udp_camera_init(const char* dock_ip);
void udp_camera_stream_frame();

static constexpr char WIFI_SSID[] = "GARAGE_DOCK_WIFI";
static constexpr char WIFI_PASS[] = "CHANGE_ME";
static constexpr char DOCK_IP[]   = "192.168.1.10";
static constexpr uint8_t PIN_BUMPER_SW = 21;
static constexpr uint32_t WATCHDOG_TIMEOUT_MS = 500;

static float g_target_v = 0.0f;
static float g_target_w = 0.0f;
static uint8_t g_drum_pwm = 0;
static uint32_t g_last_cmd_ms = 0;
static uint32_t g_telem_seq = 0;

void camera_task(void* pvParameters) {
    udp_camera_init(DOCK_IP);
    for (;;) {
        udp_camera_stream_frame();
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

void control_task(void* pvParameters) {
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10); // 100 Hz

    for (;;) {
        vTaskDelayUntil(&last_wake, period);

        VelocityCommandPacket cmd{};
        if (udp_comms_poll_cmd(&cmd, &g_last_cmd_ms)) {
            g_target_v = cmd.linear_v_ms;
            g_target_w = cmd.angular_w_rads;
            g_drum_pwm = cmd.drum_pwm;
        }

        if ((millis() - g_last_cmd_ms) > WATCHDOG_TIMEOUT_MS) {
            g_target_v = 0.0f;
            g_target_w = 0.0f;
            g_drum_pwm = 0;
            motor_stop_all();
        }

        int32_t enc_l = 0, enc_r = 0;
        motor_odometry_step(g_target_v, g_target_w, g_drum_pwm, 0.01f, &enc_l, &enc_r);

        float gyro_z = 0.0f, accel_z = 9.81f;
        imu_read(&gyro_z, &accel_z);

        uint8_t flags = 0;
        if (digitalRead(PIN_BUMPER_SW) == LOW) {
            flags |= FLAG_BUMPER;
        }

        TelemetryPacket pkt{};
        pkt.header = HDR_TELEMETRY;
        pkt.seq = ++g_telem_seq;
        pkt.rover_timestamp_us = static_cast<uint64_t>(esp_timer_get_time());
        pkt.enc_l_ticks = enc_l;
        pkt.enc_r_ticks = enc_r;
        pkt.gyro_z_rads = gyro_z;
        pkt.accel_z_ms2 = accel_z;
        pkt.flags = flags;
        pkt.crc8 = crc8_maxim(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt) - 1);
        udp_comms_send_telemetry(pkt);

        piezo_bins_poll_and_send();
        udp_comms_poll_clock_sync();
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BUMPER_SW, INPUT_PULLUP);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    while (WiFi.status() != WL_CONNECTED) {
        delay(200);
    }
    esp_wifi_set_ps(WIFI_PS_NONE);

    motor_odometry_init();
    imu_init();
    piezo_bins_init();
    udp_comms_init(DOCK_IP);
    tof_head_init(DOCK_IP);
    g_last_cmd_ms = millis();

    xTaskCreatePinnedToCore(camera_task, "cam_task", 8192, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(control_task, "ctrl_task", 8192, nullptr, 3, nullptr, 1);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
