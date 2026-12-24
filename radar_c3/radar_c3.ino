#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include "LovyanGFX.hpp"
#include <cmath>

// ================= 用户配置 =================
#define WIFI_SSID "602"
#define WIFI_PASS "13870961620"

// 你的 SPI 屏引脚
#define PIN_SCL 4
#define PIN_SDA 6
#define PIN_RES 5
#define PIN_DC  7
#define PIN_CS  10
#define PIN_BLK 3

// 运动触发阈值，可按现场调
#define SCORE_TRIGGER 12.0f
// 长方形胖宽度比例
#define BOX_W_RATIO 0.46f
// 长方形高度比例
#define BOX_H_RATIO 0.72f
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // 若为 ILI9341 改 Panel_ILI9341
  lgfx::Bus_SPI _bus;

public:
  LGFX() {
    auto bus_cfg = _bus.config();
    bus_cfg.spi_host   = SPI2_HOST;
    bus_cfg.spi_mode   = 0;
    bus_cfg.freq_write = 40000000;
    bus_cfg.freq_read  = 16000000;
    bus_cfg.spi_3wire  = true;
    bus_cfg.use_lock   = true;
    bus_cfg.dma_channel = 1;
    bus_cfg.pin_sclk = PIN_SCL;
    bus_cfg.pin_mosi = PIN_SDA;
    bus_cfg.pin_miso = -1;
    bus_cfg.pin_dc   = PIN_DC;
    _bus.config(bus_cfg);
    _panel.setBus(&_bus);

    auto pcfg = _panel.config();
    pcfg.pin_cs       = PIN_CS;
    pcfg.pin_rst      = PIN_RES;
    pcfg.panel_width  = 240;  // 若是 240x320 竖屏改 height=320
    pcfg.panel_height = 240;
    pcfg.offset_x     = 0;
    pcfg.offset_y     = 0;
    pcfg.invert       = true;
    pcfg.rgb_order    = false;
    _panel.config(pcfg);
    setPanel(&_panel);
  }
};

LGFX tft;
WiFiUDP udp;

// ================= CSI 状态 =================
static portMUX_TYPE csiMux = portMUX_INITIALIZER_UNLOCKED;

volatile float g_rawDiff = 0.0f;
volatile uint32_t g_csiPackets = 0;
volatile bool g_csiReady = false;
volatile int g_rssi = -80;

static float g_baseMag[64];
static bool  g_baseInit = false;
static uint32_t g_calibFrames = 0;
static float g_subDiff[64];

// 平滑后显示值
static float g_dispScore = 0.0f;
static float g_dispRssi  = -75.0f;
static float g_targetX   = 0.0f; // -1..1 示意横坐标
static float g_targetY   = 0.0f; // -1..1 示意纵坐标

// ================= CSI 回调 =================
void csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 8) return;

  int n = info->len / 2;
  if (n > 64) n = 64;

  int rssiNow = info->rx_ctrl.rssi;
  float sumDiff = 0.0f;

  portENTER_CRITICAL(&csiMux);
  g_rssi = rssiNow;

  if (!g_baseInit) {
    for (int i = 0; i < n; i++) {
      int im = (int8_t)info->buf[2 * i];
      int re = (int8_t)info->buf[2 * i + 1];
      g_baseMag[i] = fabsf((float)re) + fabsf((float)im);
      g_subDiff[i] = 0.0f;
    }
    g_baseInit = true;
    g_calibFrames = 0;
  } else {
    for (int i = 0; i < n; i++) {
      int im = (int8_t)info->buf[2 * i];
      int re = (int8_t)info->buf[2 * i + 1];
      float mag = fabsf((float)re) + fabsf((float)im);

      float d = fabsf(mag - g_baseMag[i]);
      g_subDiff[i] = d;
      sumDiff += d;

      if (d < 10.0f) {
        g_baseMag[i] = g_baseMag[i] * 0.985f + mag * 0.015f;
      }
    }

    if (g_calibFrames < 100) {
      g_calibFrames++;
      sumDiff = 0.0f;
    }

    float avgDiff = sumDiff / (float)n;
    g_rawDiff = g_rawDiff * 0.78f + avgDiff * 0.22f;
    g_csiPackets++;
    g_csiReady = true;
  }

  portEXIT_CRITICAL(&csiMux);
}

// ================= 触发下行包 =================
void sendTriggerPacket() {
  static const uint8_t dnsQuery[] = {
    0x12, 0x34, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x01, 'a', 0x00,
    0x00, 0x01, 0x00, 0x01
  };

  IPAddress target = WiFi.gatewayIP();
  if (target == IPAddress(0, 0, 0, 0)) {
    target = IPAddress(223, 5, 5, 5);
  }

  udp.beginPacket(target, 53);
  udp.write(dnsQuery, sizeof(dnsQuery));
  udp.endPacket();
}

// ================= 估算示意位置 =================
void updateEstimate() {
  float score, sub[64];
  int rssi;
  bool ready;
  uint32_t pkts;

  portENTER_CRITICAL(&csiMux);
  score = g_rawDiff;
  rssi = g_rssi;
  ready = g_csiReady;
  pkts = g_csiPackets;
  for (int i = 0; i < 64; i++) sub[i] = g_subDiff[i];
  portEXIT_CRITICAL(&csiMux);

  g_dispScore = g_dispScore * 0.7f + score * 0.3f;
  g_dispRssi  = g_dispRssi * 0.8f + (float)rssi * 0.2f;

  if (!ready || g_dispScore < SCORE_TRIGGER) {
    // 无人/未触发，回到中心附近淡出
    g_targetX *= 0.92f;
    g_targetY *= 0.92f;
    return;
  }

  // 用子载波能量质心做“示意横坐标”
  float sumW = 0.0f, sumIX = 0.0f;
  for (int i = 0; i < 64; i++) {
    float w = sub[i];
    if (w < 1.0f) continue;
    sumW += w;
    sumIX += w * ((float)i - 31.5f) / 31.5f;
  }
  float cx = (sumW > 1.0f) ? (sumIX / sumW) : 0.0f;

  // 用 RSSI 粗估“近/远”做纵坐标：越近越靠下
  // 这只是粗略示意，不是真实距离
  float near = constrain((g_dispRssi + 85.0f) / 40.0f, 0.0f, 1.0f);
  float cy = near * 2.0f - 1.0f; // -1 远 ... +1 近

  g_targetX = g_targetX * 0.75f + constrain(cx, -0.9f, 0.9f) * 0.25f;
  g_targetY = g_targetY * 0.75f + constrain(cy, -0.9f, 0.9f) * 0.25f;
}

// ================= 画胖竖长方形 =================
void drawBox() {
  int w = tft.width();
  int h = tft.height();

  int boxW = (int)(w * BOX_W_RATIO);
  int boxH = (int)(h * BOX_H_RATIO);

  int boxX = (w - boxW) / 2;
  int boxY = (h - boxH) / 2 + 6;

  tft.startWrite();
  tft.fillScreen(TFT_BLACK);

  // 外框
  tft.drawRect(boxX, boxY, boxW, boxH, TFT_CYAN);
  tft.drawRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, TFT_DARKGREEN);

  // 内部横线：分 3 段 近/中/远
  for (int i = 1; i < 3; i++) {
    int y = boxY + boxH * i / 3;
    tft.drawFastHLine(boxX + 2, y, boxW - 4, TFT_DARKGREEN);
  }

  // 中间竖线
  tft.drawFastVLine(boxX + boxW / 2, boxY + 2, boxH - 4, tft.color565(0, 45, 45));

  // 子载波/热区柱状背景（底部小刻度）
  int cols = 16;
  int colW = max(2, (boxW - 8) / cols);
  for (int i = 0; i < cols; i++) {
    int x = boxX + 4 + i * colW;
    tft.drawFastVLine(x, boxY + boxH - 22, 18, tft.color565(0, 35, 0));
  }

  // 区段文字
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(boxX + 4, boxY + 4);
  tft.print("FAR");
  tft.setCursor(boxX + 4, boxY + boxH / 2 - 4);
  tft.print("MID");
  tft.setCursor(boxX + 4, boxY + boxH - 14);
  tft.print("NEAR");

  // HUD
  tft.setCursor(4, 2);
  char buf[64];
  snprintf(buf, sizeof(buf), "CSI BOX  score:%.1f  rssi:%d",
           g_dispScore, (int)g_dispRssi);
  tft.print(buf);

  tft.setCursor(4, h - 12);
  if (g_dispScore > SCORE_TRIGGER) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.print("MOTION: target area highlighted");
  } else {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("IDLE");
  }

  tft.endWrite();
}

// ================= 画位置光斑/热区 =================
void drawTarget() {
  int w = tft.width();
  int h = tft.height();

  int boxW = (int)(w * BOX_W_RATIO);
  int boxH = (int)(h * BOX_H_RATIO);
  int boxX = (w - boxW) / 2;
  int boxY = (h - boxH) / 2 + 6;

  // 重画框内背景简略恢复
  drawBox();

  if (g_dispScore <= SCORE_TRIGGER) return;

  // 映射到框内
  int px = boxX + boxW / 2 + (int)(g_targetX * (boxW / 2 - 10));
  int py = boxY + boxH / 2 + (int)(g_targetY * (boxH / 2 - 14));

  px = constrain(px, boxX + 6, boxX + boxW - 6);
  py = constrain(py, boxY + 6, boxY + boxH - 6);

  float norm = constrain((g_dispScore - SCORE_TRIGGER) / 18.0f, 0.0f, 1.0f);
  int blobR = 4 + (int)(norm * 10.0f);

  tft.startWrite();
  // 外圈光晕
  tft.drawCircle(px, py, blobR + 6, tft.color565(120, 30, 0));
  tft.drawCircle(px, py, blobR + 3, TFT_ORANGE);
  tft.fillCircle(px, py, blobR, TFT_RED);
  tft.fillCircle(px, py, max(2, blobR / 2), TFT_YELLOW);

  // 横纵参考线
  tft.drawFastHLine(boxX + 2, py, boxW - 4, tft.color565(0, 90, 0));
  tft.drawFastVLine(px, boxY + 2, boxH - 4, tft.color565(0, 90, 0));

  // 底部子载波强度条
  float sub[64];
  portENTER_CRITICAL(&csiMux);
  for (int i = 0; i < 64; i++) sub[i] = g_subDiff[i];
  portEXIT_CRITICAL(&csiMux);

  int cols = 16;
  int colW = max(2, (boxW - 8) / cols);
  for (int c = 0; c < cols; c++) {
    float maxV = 0.0f;
    for (int k = 0; k < 4; k++) {
      int idx = c * 4 + k;
      if (idx < 64 && sub[idx] > maxV) maxV = sub[idx];
    }
    int bh = (int)(constrain(maxV / 20.0f, 0.0f, 1.0f) * 18.0f);
    int x = boxX + 4 + c * colW;
    tft.fillRect(x, boxY + boxH - 4 - bh, max(1, colW - 1), bh, TFT_GREEN);
  }

  tft.endWrite();
}

// ================= setup / loop =================
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_BLK, OUTPUT);
  digitalWrite(PIN_BLK, HIGH);

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.printf("[WiFi] connecting %s ...\n", WIFI_SSID);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(200);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] IP=%s GW=%s RSSI=%d\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(),
                  WiFi.RSSI());
  }

  udp.begin(12345);

  wifi_csi_config_t csi_cfg = {};
  csi_cfg.lltf_en           = true;
  csi_cfg.htltf_en          = true;
  csi_cfg.stbc_htltf2_en    = false;
  csi_cfg.ltf_merge_en      = true;
  csi_cfg.channel_filter_en = false;
  csi_cfg.manu_scale        = false;

  esp_wifi_set_csi_config(&csi_cfg);
  esp_wifi_set_csi_rx_cb(csi_rx_cb, nullptr);
  esp_wifi_set_csi(true);

  drawBox();
}

void loop() {
  static uint32_t lastTrig = 0;
  static uint32_t lastDraw = 0;
  static uint32_t lastLog  = 0;

  if (millis() - lastTrig > 50) {
    lastTrig = millis();
    sendTriggerPacket();
  }

  updateEstimate();

  if (millis() - lastDraw > 150) {
    lastDraw = millis();
    drawTarget();
  }

  if (millis() - lastLog > 1000) {
    lastLog = millis();
    Serial.printf("[CSI] score=%.2f rssi=%.0f x=%.2f y=%.2f pkts=%lu\n",
                  g_dispScore, g_dispRssi, g_targetX, g_targetY,
                  (unsigned long)g_csiPackets);
  }

  delay(5);
}
