#include "sensors.h"
#include "config.h"

#include <Arduino.h>

static volatile uint16_t s_distMm = 0xFFFF;

uint16_t sensorsDistanceMm() { return s_distMm; }

void sensorsBegin() {
  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  digitalWrite(PIN_US_TRIG, LOW);
}

// 单独任务跑测距，避免 pulseIn 阻塞 50Hz 控制环
void sensorsTask(void*) {
  for (;;) {
    digitalWrite(PIN_US_TRIG, LOW);
    delayMicroseconds(3);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(12);
    digitalWrite(PIN_US_TRIG, LOW);

    uint32_t us = pulseIn(PIN_US_ECHO, HIGH, 25000UL);
    s_distMm = (us == 0) ? 0xFFFF : (uint16_t)(us * 343UL / 2000UL);

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
