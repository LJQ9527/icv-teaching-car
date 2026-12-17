#pragma once
#include <stdint.h>
#include "protocol.h"

struct CtrlState {
  volatile float    v_mmps;
  volatile float    w_mradps;
  volatile uint8_t  flags;
  volatile uint32_t stampMs;
  volatile uint8_t  seq;
  volatile uint32_t recvCount;
};

extern CtrlState g_cmd;

void netBegin();
void netPollCtrl();                 // 每轮 loop 调用，收 UDP 控制帧
void netSendTlm(TlmPkt* t);         // 填好字段后调用，自动补 magic 与 crc
