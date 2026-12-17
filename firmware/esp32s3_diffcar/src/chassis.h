#pragma once
#include <stdint.h>

void    chassisBegin();
void    chassisSetTwist(float v_mmps, float w_mradps);
void    chassisUpdate();          // 必须按 CTRL_HZ 周期调用
int32_t chassisTickL();
int32_t chassisTickR();
int16_t chassisSpeedL();
int16_t chassisSpeedR();
void    chassisResetOdom();
