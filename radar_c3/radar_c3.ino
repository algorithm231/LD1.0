#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include "LovyanGFX.hpp"
#include <cmath>

// ================= 用户配置 =================
#define WIFI_SSID "602"
#define WIFI_PASS "13870961620"

// 屏幕引脚
#define PIN_SCL 4
#define PIN_SDA 6
#define PIN_RES 5
#define PIN_DC  7
#define PIN_CS  10
#define PIN_BLK 3

// 总运动触发阈值（可先降到 4~6 方便测试）
#define SCORE_TRIGGER   4.5f
// 单个子载波桶触发阈值
#define BUCKET_TRIGGER  1.8f

// 胖竖长方形比例
#define BOX_W_RATIO 0.56f
#define BOX_H_RATIO 0.72f

// 最多同时显示的点
#define MAX_POINTS 16
// 点余晖保留时间（毫秒）
#define POINT_TTL_MS 2200
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // 若是 ILI9341 改 Panel_ILI9341
  lgfx::Bus_SPI _bus;

public:
  LGFX() {
    auto bus_cfg = _bus.config();
    bus_cfg.spi_host    = SPI2_HOST;
    bus_cfg.spi_mode    = 0;
    bus_cfg.freq_write  = 40000000;
    bus_cfg.freq_read   = 16000000;
    bus_cfg.spi_3wire   = true;
    bus_cfg.use_lock    = true;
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
    pcfg.panel_width  = 240;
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

// ================= CSI 共享状态 =================
static portMUX_TYPE csiMux = portMUX_INITIALIZER_UNLOCKED;

static const int SUB_N     = 64;
static const int BUCKET_N  = 16; // 64 / 4

volatile float g_rawDiff = 0.0f;
volatile float g_bucketEnergy[BUCKET_N] = {0};
volatile uint32_t g_csiPackets = 0;
volatile bool g_csiReady = false;
volatile int g_rssi = -80;

static float g_baseMag[SUB_N];
static bool  g_baseInit = false;
static uint32_t g_calibFrames = 0;
static float g_subDiff[SUB_N];

// 显示侧平滑
static float g_dispScore = 0.0f;
static float g_dispRssi  = -75.0f;

// ================= 多点回波结构 =================
struct EchoPoint {
  bool  active;
  float x;       // 归一化 -1..1
  float y;       // 归一化 -1..1
  float energy;  // 强度
  uint32_t bornMs;
};

static EchoPoint g_points[MAX_POINTS];

// 16 个桶在长方形内的候选槽位（交错网格，避免全挤在中心）
static const float kSlotX[BUCKET_N] = {
  -0.75f, -0.25f,  0.25f,  0.75f,
  -0.60f, -0.10f,  0.40f,  0.85f,
  -0.85f, -0.35f,  0.15f,  0.65f,
  -0.50f,  0.00f,  0.50f, -0.15f
};

// ================= CSI 回调 =================
void csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 8) return;

  int n = info->len / 2;
  if (n > SUB_N) n = SUB_N;

  int rssiNow = info->rx_ctrl.rssi;
  float sumDiff = 0.0f;
  float bucketAcc[BUCKET_N] = {0};
  int   bucketCnt[BUCKET_N] = {0};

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

      int b = (i * BUCKET_N) / SUB_N;
      if (b >= BUCKET_N) b = BUCKET_N - 1;
      bucketAcc[b] += d;
      bucketCnt[b]++;

      // 慢速跟踪基线
      if (d < 10.0f) {
        g_baseMag[i] = g_baseMag[i] * 0.985f + mag * 0.015f;
      }
    }

    if (g_calibFrames < 100) {
      g_calibFrames++;
      sumDiff = 0.0f;
      for (int b = 0; b < BUCKET_N; b++) bucketAcc[b] = 0;
    }

    float avgDiff = sumDiff / (float)n;
    g_rawDiff = g_rawDiff * 0.78f + avgDiff * 0.22f;

    for (int b = 0; b < BUCKET_N; b++) {
      float v = (bucketCnt[b] > 0) ? (bucketAcc[b] / bucketCnt[b]) : 0.0f;
      g_bucketEnergy[b] = g_bucketEnergy[b] * 0.72f + v * 0.28f;
    }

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

// ================= 更新多点回波 =================
void updatePoints() {
  float score;
  int rssi;
  bool ready;
  float bucket[BUCKET_N];

  portENTER_CRITICAL(&csiMux);
  score = g_rawDiff;
  rssi = g_rssi;
  ready = g_csiReady;
  for (int b = 0; b < BUCKET_N; b++) bucket[b] = g_bucketEnergy[b];
  portEXIT_CRITICAL(&csiMux);

  g_dispScore = g_dispScore * 0.7f + score * 0.3f;
  g_dispRssi  = g_dispRssi * 0.8f + (float)rssi * 0.2f;

  uint32_t now = millis();

  if (!ready || g_dispScore < SCORE_TRIGGER) {
    return;
  }

  // RSSI 粗估纵向近/远：越近越靠下（y=+1），越远越靠上（y=-1）
  float near = constrain((g_dispRssi + 85.0f) / 40.0f, 0.0f, 1.0f);
  float baseY = near * 2.0f - 1.0f;

  for (int b = 0; b < BUCKET_N; b++) {
    if (bucket[b] < BUCKET_TRIGGER) continue;

    // 行错位：不同桶略微分布在不同纵向位置
    int row = b % 4;
    float rowOffset = ((float)row - 1.5f) * 0.35f;
    float y = constrain(baseY + rowOffset, -0.88f, 0.88f);

    // 横向用候选槽位 + 桶能量轻微扰动
    float jitter = (bucket[b] / 20.0f) * 0.15f;
    float x = constrain(kSlotX[b] + sinf((float)now * 0.004f + b) * jitter,
                        -0.88f, 0.88f);

    // 找同槽位已有活跃点则更新，否则找空位/最老的点
    int idx = -1;
    for (int i = 0; i < MAX_POINTS; i++) {
      if (g_points[i].active &&
          fabsf(g_points[i].x - kSlotX[b]) < 0.25f &&
          fabsf(g_points[i].y - y) < 0.35f) {
        idx = i;
        break;
      }
    }
    if (idx < 0) {
      for (int i = 0; i < MAX_POINTS; i++) {
        if (!g_points[i].active) { idx = i; break; }
      }
    }
    if (idx < 0) {
      uint32_t oldest = now;
      for (int i = 0; i < MAX_POINTS; i++) {
        if (g_points[i].bornMs < oldest) {
          oldest = g_points[i].bornMs;
          idx = i;
        }
      }
    }

    if (idx >= 0) {
      g_points[idx].active = true;
      g_points[idx].x = x;
      g_points[idx].y = y;
      g_points[idx].energy = bucket[b];
      g_points[idx].bornMs = now;
    }
  }

  // 清理过期点
  for (int i = 0; i < MAX_POINTS; i++) {
    if (g_points[i].active && now - g_points[i].bornMs > POINT_TTL_MS) {
      g_points[i].active = false;
    }
  }
}

// ================= 绘制 =================
static void getBox(int &boxX, int &boxY, int &boxW, int &boxH) {
  int w = tft.width();
  int h = tft.height();
  boxW = (int)(w * BOX_W_RATIO);
  boxH = (int)(h * BOX_H_RATIO);
  boxX = (w - boxW) / 2;
  boxY = (h - boxH) / 2 + 6;
}

void drawFrame() {
  int boxX, boxY, boxW, boxH;
  getBox(boxX, boxY, boxW, boxH);
  int w = tft.width();
  int h = tft.height();

  tft.startWrite();
  tft.fillScreen(TFT_BLACK);

  // 外框
  tft.drawRect(boxX, boxY, boxW, boxH, TFT_CYAN);
  tft.drawRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, TFT_DARKGREEN);

  // FAR / MID / NEAR 分隔
  for (int i = 1; i < 3; i++) {
    int y = boxY + boxH * i / 3;
    tft.drawFastHLine(boxX + 2, y, boxW - 4, TFT_DARKGREEN);
  }
  // 中竖线
  tft.drawFastVLine(boxX + boxW / 2, boxY + 2, boxH - 4, tft.color565(0, 45, 45));

  // 文字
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
  snprintf(buf, sizeof(buf), "CSI MULTI  score:%.1f  rssi:%d",
           g_dispScore, (int)g_dispRssi);
  tft.print(buf);

  tft.setCursor(4, h - 12);
  if (g_dispScore > SCORE_TRIGGER) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.print("MOTION: multi-echo active");
  } else {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("IDLE");
  }
  tft.endWrite();
}

void drawPointsAndBars() {
  int boxX, boxY, boxW, boxH;
  getBox(boxX, boxY, boxW, boxH);

  // 只清空框内部，避免整屏闪烁
  tft.startWrite();
  tft.fillRect(boxX + 2, boxY + 2, boxW - 4, boxH - 4, TFT_BLACK);

  // 补回框内分隔线/中竖线
  for (int i = 1; i < 3; i++) {
    int y = boxY + boxH * i / 3;
    tft.drawFastHLine(boxX + 2, y, boxW - 4, TFT_DARKGREEN);
  }
  tft.drawFastVLine(boxX + boxW / 2, boxY + 2, boxH - 4, tft.color565(0, 45, 45));

  // 补回 FAR/MID/NEAR
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(boxX + 4, boxY + 4);            tft.print("FAR");
  tft.setCursor(boxX + 4, boxY + boxH / 2 - 4); tft.print("MID");
  tft.setCursor(boxX + 4, boxY + boxH - 14);    tft.print("NEAR");

  uint32_t now = millis();

  // 画多个回波点
  for (int i = 0; i < MAX_POINTS; i++) {
    if (!g_points[i].active) continue;

    uint32_t age = now - g_points[i].bornMs;
    if (age > POINT_TTL_MS) continue;

    float life = 1.0f - (float)age / (float)POINT_TTL_MS; // 1 -> 0
    float eNorm = constrain(g_points[i].energy / 12.0f, 0.0f, 1.0f);
    float strength = eNorm * (0.35f + 0.65f * life);

    int px = boxX + boxW / 2 + (int)(g_points[i].x * (boxW / 2 - 10));
    int py = boxY + boxH / 2 + (int)(g_points[i].y * (boxH / 2 - 14));
    px = constrain(px, boxX + 6, boxX + boxW - 6);
    py = constrain(py, boxY + 6, boxY + boxH - 20);

    int r = 2 + (int)(strength * 5.0f);

    // 十字参考
    tft.drawFastHLine(boxX + 2, py, boxW - 4, tft.color565(0, 35, 20));
    tft.drawFastVLine(px, boxY + 2, boxH - 22, tft.color565(0, 35, 20));

    // 光晕 + 红心
    tft.drawCircle(px, py, r + 3, tft.color565(110, 25, 0));
    tft.drawCircle(px, py, r + 1, TFT_ORANGE);
    tft.fillCircle(px, py, r, TFT_RED);
    tft.fillCircle(px, py, max(1, r / 2), TFT_YELLOW);
  }

  // 底部 16 桶能量柱
  float bucket[BUCKET_N];
  portENTER_CRITICAL(&csiMux);
  for (int b = 0; b < BUCKET_N; b++) bucket[b] = g_bucketEnergy[b];
  portEXIT_CRITICAL(&csiMux);

  int barAreaW = boxW - 8;
  int colW = max(2, barAreaW / BUCKET_N);
  int baseY = boxY + boxH - 4;

  for (int b = 0; b < BUCKET_N; b++) {
    float v = constrain(bucket[b] / 12.0f, 0.0f, 1.0f);
    int bh = (int)(v * 16.0f);
    int x = boxX + 4 + b * colW;
    uint16_t col = (bucket[b] > BUCKET_TRIGGER) ? TFT_GREEN : tft.color565(0, 45, 0);
    tft.fillRect(x, baseY - bh, max(1, colW - 1), bh, col);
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

  for (int i = 0; i < MAX_POINTS; i++) g_points[i].active = false;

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

  drawFrame();
}

void loop() {
  static uint32_t lastTrig = 0;
  static uint32_t lastDraw = 0;
  static uint32_t lastLog  = 0;

  if (millis() - lastTrig > 50) {
    lastTrig = millis();
    sendTriggerPacket();
  }

  updatePoints();

  if (millis() - lastDraw > 150) {
    lastDraw = millis();
    drawPointsAndBars();
  }

  if (millis() - lastLog > 1000) {
    lastLog = millis();
    int activeCnt = 0;
    for (int i = 0; i < MAX_POINTS; i++) if (g_points[i].active) activeCnt++;

    Serial.printf("[CSI-MULTI] score=%.2f rssi=%.0f activePts=%d pkts=%lu\n",
                  g_dispScore, g_dispRssi, activeCnt,
                  (unsigned long)g_csiPackets);
  }

  delay(5);
}
