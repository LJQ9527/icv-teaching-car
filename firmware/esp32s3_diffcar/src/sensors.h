#pragma once
#include <stdint.h>

void     sensorsBegin();
uint16_t sensorsDistanceMm();     // 0xFFFF 表示无回波
void     sensorsTask(void* arg); // FreeRTOS 任务，10Hz 测距
