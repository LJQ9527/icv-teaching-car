#include "net.h"
#include "config.h"
#include "sensors.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_http_server.h>
#include "esp_camera.h"

CtrlState g_cmd = {0.0f, 0.0f, 0, 0, 0, 0};

static WiFiUDP   s_udp;
static IPAddress s_pcIp;
static uint16_t  s_pcPort = PORT_TLM;
static bool      s_havePc = false;
static httpd_handle_t s_http = nullptr;
static bool      s_camOk = false;

// ---------------- 摄像头 ----------------
static bool camBegin() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_2;
  c.ledc_timer   = LEDC_TIMER_2;
  c.pin_pwdn     = CAM_PIN_PWDN;
  c.pin_reset    = CAM_PIN_RESET;
  c.pin_xclk     = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7;  c.pin_d6 = CAM_PIN_D6;
  c.pin_d5 = CAM_PIN_D5;  c.pin_d4 = CAM_PIN_D4;
  c.pin_d3 = CAM_PIN_D3;  c.pin_d2 = CAM_PIN_D2;
  c.pin_d1 = CAM_PIN_D1;  c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC;
  c.pin_href  = CAM_PIN_HREF;
  c.pin_pclk  = CAM_PIN_PCLK;
  c.xclk_freq_hz = CAM_XCLK_HZ;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = CAM_FRAMESIZE;
  c.jpeg_quality = CAM_JPEG_Q;
  c.fb_count     = CAM_FB_COUNT;
  c.fb_location  = CAMERA_FB_IN_PSRAM;
  c.grab_mode    = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("[cam] init failed 0x%x\n", err);
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
    s->set_brightness(s, 0);
  }
  return true;
}

// ---------------- HTTP ----------------
#define BOUNDARY "123456789000000000000987654321"

static esp_err_t streamHandler(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=" BOUNDARY);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  char hdr[96];
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { res = ESP_FAIL; break; }
    int n = snprintf(hdr, sizeof(hdr),
                     "\r\n--" BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                     (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, hdr, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
  }
  return res;
}

static esp_err_t jpgHandler(httpd_req_t* req) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return ESP_OK;
}

// 浏览器直接拖滑块就能试电机，不依赖 ROS
static esp_err_t ctlHandler(httpd_req_t* req) {
  char q[128] = {0};
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    char val[24];
    if (httpd_query_key_value(q, "v", val, sizeof(val)) == ESP_OK)
      g_cmd.v_mmps = atof(val);
    if (httpd_query_key_value(q, "w", val, sizeof(val)) == ESP_OK)
      g_cmd.w_mradps = atof(val);
    if (httpd_query_key_value(q, "stop", val, sizeof(val)) == ESP_OK)
      g_cmd.flags = atoi(val) ? 0x01 : 0x00;
    g_cmd.stampMs = millis();
  }
  char out[192];
  int n = snprintf(out, sizeof(out),
                   "{\"v\":%.0f,\"w\":%.0f,\"flags\":%u,\"tick_l\":%ld,\"tick_r\":%ld,\"dist_mm\":%u,\"ip\":\"%s\"}",
                   (double)g_cmd.v_mmps, (double)g_cmd.w_mradps, (unsigned)g_cmd.flags,
                   (long)chassisTickL(), (long)chassisTickR(),
                   (unsigned)sensorsDistanceMm(), WiFi.localIP().toString().c_str());
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, out, n);
}

static esp_err_t statusHandler(httpd_req_t* req) {
  char out[192];
  int n = snprintf(out, sizeof(out),
                   "{\"ip\":\"%s\",\"rssi\":%d,\"cam\":%d,\"dist_mm\":%u,\"tick_l\":%ld,\"tick_r\":%ld,\"recv\":%lu}",
                   WiFi.localIP().toString().c_str(), WiFi.RSSI(), (int)s_camOk,
                   (unsigned)sensorsDistanceMm(),
                   (long)chassisTickL(), (long)chassisTickR(),
                   (unsigned long)g_cmd.recvCount);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, out, n);
}

static void httpStart() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port      = 80;
  cfg.ctrl_port        = 32768;
  cfg.max_open_sockets = 4;
  cfg.lru_purge_enable = true;
  if (httpd_start(&s_http, &cfg) != ESP_OK) {
    Serial.println("[http] start failed");
    return;
  }
  httpd_uri_t u;
  u.uri = "/stream"; u.method = HTTP_GET; u.handler = streamHandler; u.user_ctx = nullptr;
  httpd_register_uri_handler(s_http, &u);
  u.uri = "/jpg"; u.handler = jpgHandler;
  httpd_register_uri_handler(s_http, &u);
  u.uri = "/ctl"; u.handler = ctlHandler;
  httpd_register_uri_handler(s_http, &u);
  u.uri = "/status"; u.handler = statusHandler;
  httpd_register_uri_handler(s_http, &u);
}

// ---------------- 对外接口 ----------------
void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) delay(200);

  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("[net] STA ok, IP = %s\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("[net] STA failed, AP = %s\n", WiFi.softAPIP().toString().c_str());
  }

  s_udp.begin(PORT_TLM);
  s_camOk = camBegin();
  httpStart();
  Serial.println("[net] http://<ip>/stream  http://<ip>/ctl  http://<ip>/status");
}

void netPollCtrl() {
  while (s_udp.parsePacket() > 0) {
    uint8_t buf[64];
    int len = s_udp.read(buf, sizeof(buf));
    if (len != (int)sizeof(CtrlPkt)) continue;
    CtrlPkt* p = (CtrlPkt*)buf;
    if (p->magic != CTRL_MAGIC) continue;
    if (p->crc != crc16_ccitt(buf, sizeof(CtrlPkt) - 2)) continue;

    g_cmd.v_mmps   = p->v_mmps;
    g_cmd.w_mradps = p->w_mradps;
    g_cmd.flags    = p->flags;
    g_cmd.seq      = p->seq;
    g_cmd.stampMs  = millis();
    g_cmd.recvCount++;

    s_pcIp   = s_udp.remoteIP();
    s_pcPort = s_udp.remotePort();
    s_havePc = true;
  }
}

void netSendTlm(TlmPkt* t) {
  t->magic = TLM_MAGIC;
  t->crc   = crc16_ccitt((const uint8_t*)t, sizeof(TlmPkt) - 2);
  if (!s_havePc) return;
  s_udp.beginPacket(s_pcIp, s_pcPort);
  s_udp.write((const uint8_t*)t, sizeof(TlmPkt));
  s_udp.endPacket();
}
