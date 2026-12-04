#include <Arduino.h>

static constexpr uint8_t PIN_ENC_L_A = 4;
static constexpr uint8_t PIN_ENC_L_B = 5;
static constexpr uint8_t PIN_ENC_R_A = 6;
static constexpr uint8_t PIN_ENC_R_B = 7;

static constexpr uint8_t PIN_PWM_L   = 15;
static constexpr uint8_t PIN_DIR_L1  = 16;
static constexpr uint8_t PIN_DIR_L2  = 17;
static constexpr uint8_t PIN_PWM_R   = 18;
static constexpr uint8_t PIN_DIR_R1  = 8;
static constexpr uint8_t PIN_DIR_R2  = 9;
static constexpr uint8_t PIN_DRUM_PWM = 10;

static constexpr float TRACK_WIDTH_M = 0.200f;
static constexpr float WHEEL_RADIUS_M = 0.030f;
static constexpr float TICKS_PER_REV = 700.0f;

void motor_stop_all();

static volatile int32_t s_enc_l = 0;
static volatile int32_t s_enc_r = 0;
static int32_t s_prev_l = 0;
static int32_t s_prev_r = 0;
static float s_int_l = 0.0f;
static float s_int_r = 0.0f;

void IRAM_ATTR isr_enc_l() {
    s_enc_l += digitalRead(PIN_ENC_L_B) ? 1 : -1;
}

void IRAM_ATTR isr_enc_r() {
    s_enc_r += digitalRead(PIN_ENC_R_B) ? 1 : -1;
}

static void drive_channel(uint8_t pin_pwm, uint8_t d1, uint8_t d2, float norm_u) {
    float clamped = constrain(norm_u, -1.0f, 1.0f);
    digitalWrite(d1, clamped >= 0.0f ? HIGH : LOW);
    digitalWrite(d2, clamped >= 0.0f ? LOW : HIGH);
    analogWrite(pin_pwm, static_cast<int>(fabsf(clamped) * 255.0f));
}

void motor_odometry_init() {
    pinMode(PIN_ENC_L_A, INPUT_PULLUP);
    pinMode(PIN_ENC_L_B, INPUT_PULLUP);
    pinMode(PIN_ENC_R_A, INPUT_PULLUP);
    pinMode(PIN_ENC_R_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_L_A), isr_enc_l, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_R_A), isr_enc_r, RISING);

    for (uint8_t p : {PIN_PWM_L, PIN_DIR_L1, PIN_DIR_L2, PIN_PWM_R, PIN_DIR_R1, PIN_DIR_R2, PIN_DRUM_PWM}) {
        pinMode(p, OUTPUT);
    }
    motor_stop_all();
}

void motor_stop_all() {
    analogWrite(PIN_PWM_L, 0);
    analogWrite(PIN_PWM_R, 0);
    analogWrite(PIN_DRUM_PWM, 0);
    s_int_l = 0.0f;
    s_int_r = 0.0f;
}

void motor_odometry_step(
    float v_cmd, float w_cmd, uint8_t drum_pwm, float dt_s, int32_t* out_enc_l, int32_t* out_enc_r
) {
    noInterrupts();
    int32_t cl = s_enc_l;
    int32_t cr = s_enc_r;
    interrupts();

    *out_enc_l = cl;
    *out_enc_r = cr;

    float m_per_tick = (2.0f * PI * WHEEL_RADIUS_M) / TICKS_PER_REV;
    float vl_meas = ((cl - s_prev_l) * m_per_tick) / dt_s;
    float vr_meas = ((cr - s_prev_r) * m_per_tick) / dt_s;
    s_prev_l = cl;
    s_prev_r = cr;

    float vl_ref = v_cmd - 0.5f * TRACK_WIDTH_M * w_cmd;
    float vr_ref = v_cmd + 0.5f * TRACK_WIDTH_M * w_cmd;

    const float kp = 1.6f;
    const float ki = 4.0f;
    float err_l = vl_ref - vl_meas;
    float err_r = vr_ref - vr_meas;
    s_int_l = constrain(s_int_l + err_l * dt_s, -0.3f, 0.3f);
    s_int_r = constrain(s_int_r + err_r * dt_s, -0.3f, 0.3f);

    drive_channel(PIN_PWM_L, PIN_DIR_L1, PIN_DIR_L2, kp * err_l + ki * s_int_l);
    drive_channel(PIN_PWM_R, PIN_DIR_R1, PIN_DIR_R2, kp * err_r + ki * s_int_r);
    analogWrite(PIN_DRUM_PWM, drum_pwm);
}
