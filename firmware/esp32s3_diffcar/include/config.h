#pragma once

// ============================================================
//  1. WiFi —— 整节课都要改的地方
//     家里/教室路由：填路由 SSID
//     现场无路由：留空则自动开热点 ICV-CAR / 12345678
// ============================================================
#define WIFI_SSID   "icv_lab_2g"
#define WIFI_PASS   "12345678"
#define AP_SSID     "ICV-CAR"
#define AP_PASS     "12345678"

// ============================================================
//  2. 电机驱动 TB6612（STBY 直接接 3V3 常使能）
// ============================================================
#define PIN_M_L_PWM 38
#define PIN_M_L_IN1 39
#define PIN_M_L_IN2 40
#define PIN_M_R_PWM 41
#define PIN_M_R_IN1 42
#define PIN_M_R_IN2 47

// ============================================================
//  3. 编码器（PCNT 硬件正交解码，4 倍频）
// ============================================================
#define PIN_ENC_L_A 48
#define PIN_ENC_L_B 21
#define PIN_ENC_R_A 1
#define PIN_ENC_R_B 2

// 只有一侧装反了才改，不要两边都翻
#define ENC_L_INVERT 0
#define ENC_R_INVERT 0

// ============================================================
//  4. 超声波 HC-SR04（ECHO 5V 必须 1k+2k 分压到 3.3V）
// ============================================================
#define PIN_US_TRIG 14
#define PIN_US_ECHO 3

// ============================================================
//  5. 摄像头引脚 —— 换板子必须按原理图逐条改！
//     下面是 Freenove ESP32-S3-WROOM CAM 的映射
// ============================================================
#define CAM_PIN_PWDN  -1
#define CAM_PIN_RESET -1
#define CAM_PIN_XCLK  15
#define CAM_PIN_SIOD  4
#define CAM_PIN_SIOC  5
#define CAM_PIN_D7    16
#define CAM_PIN_D6    17
#define CAM_PIN_D5    18
#define CAM_PIN_D4    12
#define CAM_PIN_D3    10
#define CAM_PIN_D2    8
#define CAM_PIN_D1    9
#define CAM_PIN_D0    11
#define CAM_PIN_VSYNC 6
#define CAM_PIN_HREF  7
#define CAM_PIN_PCLK  13

#define CAM_XCLK_HZ   20000000
#define CAM_FRAMESIZE FRAMESIZE_VGA   // 640x480；求帧率改 FRAMESIZE_QVGA
#define CAM_JPEG_Q    12
#define CAM_FB_COUNT  2

// ============================================================
//  6. 机械与里程参数
// ============================================================
constexpr float WHEEL_DIAM_MM = 65.0f;    // 轮径，卡尺量
constexpr float TRACK_MM      = 150.0f;   // 轮距（两轮触地点中心距）
constexpr float GEAR_RATIO    = 30.0f;    // JGB37-520 减速比
constexpr float ENC_PPR       = 11.0f;    // 电机轴霍尔每转脉冲数
constexpr float ENC_CPR       = ENC_PPR * GEAR_RATIO * 4.0f;              // 1320
constexpr float COUNTS_PER_MM = ENC_CPR / (3.1415926f * WHEEL_DIAM_MM);   // 6.46

// ============================================================
//  7. 控制参数
// ============================================================
constexpr int   CTRL_HZ      = 50;
constexpr int   PWM_FREQ     = 20000;
constexpr int   PWM_BITS     = 10;      // 0~1023
constexpr int   PWM_MAX      = (1 << PWM_BITS) - 1;
constexpr int   PWM_MIN_RUN  = 55;      // 死区补偿：低于这个占空比电机不转
constexpr float FF_GAIN      = 2.05f;   // 前馈：PWM / (mm/s)
constexpr float KP           = 1.10f;
constexpr float KI           = 5.50f;
constexpr float MAX_V_MMPS   = 500.0f;
constexpr float MAX_W_MRADPS = 2500.0f;

constexpr uint32_t LINK_TIMEOUT_MS = 300;   // 掉线保护

// ============================================================
//  8. 端口
// ============================================================
constexpr uint16_t PORT_CTRL = 5005;   // PC -> 车
constexpr uint16_t PORT_TLM  = 5006;   // 车 -> PC
