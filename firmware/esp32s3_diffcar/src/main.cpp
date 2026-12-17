#include <Arduino.h>
#include "config.h"
#include "protocol.h"
#include "chassis.h"
#include "sensors.h"
#include "net.h"

static uint32_t s_nextCtl = 0;
static uint32_t s_nextTlm = 0;
static uint8_t  s_tlmSeq  = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== icv teaching car / ESP32-S3 ===");

  chassisBegin();
  sensorsBegin();
  netBegin();

  // 测距任务固定跑在 core0，控制环留在 core1
  xTaskCreatePinnedToCore(sensorsTask, "us_task", 4096, nullptr, 2, nullptr, 0);

  s_nextCtl = millis();
  s_nextTlm = millis();
  Serial.println("[sys] ready");
}

void loop() {
  netPollCtrl();
  uint32_t now = millis();

  // ---- 50Hz 控制环 ----
  if ((int32_t)(now - s_nextCtl) >= 0) {
    s_nextCtl += 1000 / CTRL_HZ;

    if (g_cmd.flags & 0x02) {          // bit1 清里程计
      chassisResetOdom();
      g_cmd.flags &= (uint8_t)~0x02;
    }

    bool estop = (g_cmd.flags & 0x01) != 0;
    bool lost  = (millis() - g_cmd.stampMs) > LINK_TIMEOUT_MS;

    chassisSetTwist(estop || lost ? 0.0f : g_cmd.v_mmps,
                    estop || lost ? 0.0f : g_cmd.w_mradps);
    chassisUpdate();
  }

  // ---- 20Hz 遥测 ----
  if ((int32_t)(now - s_nextTlm) >= 0) {
    s_nextTlm += 50;
    TlmPkt t = {};
    t.seq      = s_tlmSeq++;
    t.tick_l   = chassisTickL();
    t.tick_r   = chassisTickR();
    t.v_l_mmps = chassisSpeedL();
    t.v_r_mmps = chassisSpeedR();
    t.dist_mm  = sensorsDistanceMm();
    t.batt_mv  = 0;
    t.flags    = ((millis() - g_cmd.stampMs) <= LINK_TIMEOUT_MS) ? 0x01 : 0x00;
    t.ms       = millis();
    netSendTlm(&t);
  }
}
