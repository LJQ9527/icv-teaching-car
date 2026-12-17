#pragma once
#include <stdint.h>
#include <stddef.h>

// 上下行都是定长小端结构体，1 字节对齐，和 Python struct 一一对应
static const uint8_t CTRL_MAGIC = 0xA5;
static const uint8_t TLM_MAGIC  = 0x5A;

#pragma pack(push, 1)

// PC -> 车  16 字节
struct CtrlPkt {
  uint8_t  magic;      // 0xA5
  uint8_t  seq;
  int16_t  v_mmps;     // 线速度
  int16_t  w_mradps;   // 角速度
  uint8_t  flags;      // bit0 急停, bit1 清里程计
  uint8_t  rsv[7];
  uint16_t crc;        // 前 14 字节的 CRC16-CCITT
};

// 车 -> PC  28 字节
struct TlmPkt {
  uint8_t  magic;      // 0x5A
  uint8_t  seq;
  int32_t  tick_l;     // 左轮累计计数
  int32_t  tick_r;
  int16_t  v_l_mmps;   // 左轮实测轮速
  int16_t  v_r_mmps;
  uint16_t dist_mm;    // 超声波，0xFFFF = 无回波
  uint16_t batt_mv;    // 预留，当前固定 0
  uint8_t  flags;      // bit0 链路正常
  uint32_t ms;         // 车端 millis
  uint8_t  rsv[3];
  uint16_t crc;        // 前 26 字节
};

#pragma pack(pop)

static_assert(sizeof(CtrlPkt) == 16, "CtrlPkt 必须是 16 字节");
static_assert(sizeof(TlmPkt)  == 28, "TlmPkt 必须是 28 字节");

inline uint16_t crc16_ccitt(const uint8_t* d, size_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*d++) << 8;
    for (uint8_t i = 0; i < 8; i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}
