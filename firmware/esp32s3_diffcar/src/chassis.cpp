#include "chassis.h"
#include "config.h"

#include <Arduino.h>
#include <cmath>
#include "driver/ledc.h"
#include "driver/pcnt.h"

static int16_t s_rawL = 0, s_rawR = 0;
static int32_t s_tickL = 0, s_tickR = 0;
static float   s_intL = 0, s_intR = 0;
static int16_t s_spL = 0, s_spR = 0;
static int16_t s_measL = 0, s_measR = 0;

static const ledc_channel_t CH_L = LEDC_CHANNEL_0;
static const ledc_channel_t CH_R = LEDC_CHANNEL_1;

// PCNT 正交解码：一个 unit 的两个通道分别看 A、B，得到 4 倍频
static void pcntInitUnit(pcnt_unit_t unit, int pinA, int pinB) {
  pcnt_config_t c = {};
  c.pulse_gpio_num = pinA;
  c.ctrl_gpio_num  = pinB;
  c.lctrl_mode     = PCNT_MODE_REVERSE;
  c.hctrl_mode     = PCNT_MODE_KEEP;
  c.pos_mode       = PCNT_COUNT_INC;
  c.neg_mode       = PCNT_COUNT_DEC;
  c.counter_h_lim  = 30000;
  c.counter_l_lim  = -30000;
  c.unit           = unit;
  c.channel        = PCNT_CHANNEL_0;
  pcnt_unit_config(&c);

  c.pulse_gpio_num = pinB;
  c.ctrl_gpio_num  = pinA;
  c.channel        = PCNT_CHANNEL_1;
  pcnt_unit_config(&c);

  pcnt_set_filter_value(unit, 100);   // 100 x 12.5ns = 1.25us 毛刺滤除
  pcnt_filter_enable(unit);
  pcnt_counter_pause(unit);
  pcnt_counter_clear(unit);
  pcnt_counter_resume(unit);
}

// u 为 PWM 值（-1023~1023），带死区补偿
static void motorWrite(ledc_channel_t ch, int pin1, int pin2, float u) {
  int duty = 0;
  if (u > 1.0f) {
    float frac = u > PWM_MAX ? 1.0f : u / PWM_MAX;
    duty = PWM_MIN_RUN + (int)((PWM_MAX - PWM_MIN_RUN) * frac);
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
  } else if (u < -1.0f) {
    float a = -u;
    float frac = a > PWM_MAX ? 1.0f : a / PWM_MAX;
    duty = PWM_MIN_RUN + (int)((PWM_MAX - PWM_MIN_RUN) * frac);
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
  if (duty > PWM_MAX) duty = PWM_MAX;
  ledcWrite(ch, duty);
}

void chassisBegin() {
  pinMode(PIN_M_L_IN1, OUTPUT);
  pinMode(PIN_M_L_IN2, OUTPUT);
  pinMode(PIN_M_R_IN1, OUTPUT);
  pinMode(PIN_M_R_IN2, OUTPUT);

  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcSetup(1, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_M_L_PWM, 0);
  ledcAttachPin(PIN_M_R_PWM, 1);
  ledcWrite(0, 0);
  ledcWrite(1, 0);

  pcntInitUnit(PCNT_UNIT_0, PIN_ENC_L_A, PIN_ENC_L_B);
  pcntInitUnit(PCNT_UNIT_1, PIN_ENC_R_A, PIN_ENC_R_B);
}

void chassisSetTwist(float v, float w) {
  if (v >  MAX_V_MMPS)   v =  MAX_V_MMPS;
  if (v < -MAX_V_MMPS)   v = -MAX_V_MMPS;
  if (w >  MAX_W_MRADPS) w =  MAX_W_MRADPS;
  if (w < -MAX_W_MRADPS) w = -MAX_W_MRADPS;
  float half = (w / 1000.0f) * (TRACK_MM * 0.5f);   // mm/s
  s_spL = (int16_t)(v - half);
  s_spR = (int16_t)(v + half);
}

void chassisUpdate() {
  int16_t r = 0;
  pcnt_get_counter_value(PCNT_UNIT_0, &r);
  int32_t dL = (int16_t)(r - s_rawL);
  s_rawL = r;
  pcnt_get_counter_value(PCNT_UNIT_1, &r);
  int32_t dR = (int16_t)(r - s_rawR);
  s_rawR = r;

  if (ENC_L_INVERT) dL = -dL;
  if (ENC_R_INVERT) dR = -dR;

  s_tickL += dL;
  s_tickR += dR;
  s_measL = (int16_t)(dL / COUNTS_PER_MM * CTRL_HZ);
  s_measR = (int16_t)(dR / COUNTS_PER_MM * CTRL_HZ);

  float eL = (float)s_spL - s_measL;
  float eR = (float)s_spR - s_measR;

  // 目标为 0 且已停住时清积分，避免松开摇杆后残余占空比
  if (s_spL == 0 && abs(s_measL) < 8) s_intL = 0;
  if (s_spR == 0 && abs(s_measR) < 8) s_intR = 0;

  s_intL += eL * (1.0f / CTRL_HZ);
  s_intR += eR * (1.0f / CTRL_HZ);
  if (s_intL >  600.0f) s_intL =  600.0f;
  if (s_intL < -600.0f) s_intL = -600.0f;
  if (s_intR >  600.0f) s_intR =  600.0f;
  if (s_intR < -600.0f) s_intR = -600.0f;

  float uL = FF_GAIN * s_spL + KP * eL + KI * s_intL;
  float uR = FF_GAIN * s_spR + KP * eR + KI * s_intR;
  if (uL >  PWM_MAX) uL =  PWM_MAX;
  if (uL < -PWM_MAX) uL = -PWM_MAX;
  if (uR >  PWM_MAX) uR =  PWM_MAX;
  if (uR < -PWM_MAX) uR = -PWM_MAX;

  motorWrite(CH_L, PIN_M_L_IN1, PIN_M_L_IN2, uL);
  motorWrite(CH_R, PIN_M_R_IN1, PIN_M_R_IN2, uR);
}

int32_t chassisTickL() { return s_tickL; }
int32_t chassisTickR() { return s_tickR; }
int16_t chassisSpeedL() { return s_measL; }
int16_t chassisSpeedR() { return s_measR; }

void chassisResetOdom() {
  s_tickL = 0;
  s_tickR = 0;
  s_intL = s_intR = 0;
}
