#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include "LovyanGFX.hpp"
#include <cmath>

// ================= 用户配置 =================
#define WIFI_SSID "602"
#define WIFI_PASS "13870961620"
#define PIN_SCL 4
#define PIN_SDA 6
#define PIN_RES 5
#define PIN_DC  7
#define PIN_CS  10
#define PIN_BLK 3

// 运动阈值
#define MOTION_TRIGGER   5.0f
#define BUCKET_TRIGGER   1.8f
// 呼吸阈值（相对幅度 * 1000），按现场可调
#define BREATH_TRIGGER   1.2f
// 静止判定前，运动停止后的保持时间
#define HOLD_MS          3000
// 胖竖长方形比例
#define BOX_W_RATIO      0.48f
#define BOX_H_RATIO      0.72f
// 最多同时显示的运动点
#define MAX_POINTS       16
#define POINT_TTL_MS     2200
// 呼吸采样参数：10Hz，64点 = 6.4秒窗口
#define BREATH_FS_HZ     10.0f
#define BREATH_N         64
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // ILI9341 改 Panel_ILI9341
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

// ================= CSI 状态 =================
static portMUX_TYPE csiMux = portMUX_INITIALIZER_UNLOCKED;

static const int SUB_N    = 64;
static const int BUCKET_N = 16;

volatile float g_rawDiff = 0.0f;
volatile float g_bucketEnergy[BUCKET_N] = {0};
volatile uint32_t g_csiPackets = 0;
volatile bool g_csiReady = false;
volatile int g_rssi = -80;
volatile float g_latestAmpSum = 0.0f;

static float g_baseMag[SUB_N];
static bool  g_baseInit = false;
static uint32_t g_calibFrames = 0;
static float g_subDiff[SUB_N];

// 显示侧平滑
static float g_dispScore = 0.0f;
static float g_dispRssi  = -75.0f;

// ================= 多点回波 =================
struct EchoPoint {
  bool  active;
  float x;
  float y;
  float energy;
  uint32_t bornMs;
};
static EchoPoint g_points[MAX_POINTS];

static const float kSlotX[BUCKET_N] = {
  -0.75f, -0.25f,  0.25f,  0.75f,
  -0.60f, -0.10f,  0.40f,  0.85f,
  -0.85f, -0.35f,  0.15f,  0.65f,
  -0.50f,  0.00f,  0.50f, -0.15f
};

// ================= 静止/呼吸检测状态 =================
enum DetectState {
  STATE_CALIB,
  STATE_EMPTY,
  STATE_MOVING,
  STATE_HOLD,
  STATE_STILL
};

static DetectState g_state = STATE_CALIB;

static float g_breathBuf[BREATH_N];
static int   g_breathIdx   = 0;
static int   g_breathCount = 0;

static float g_breathScore = 0.0f;   // 相对幅度 * 1000
static float g_breathBpm   = 0.0f;
static float g_emptyFloor  = 0.35f;  // 空房间呼吸底噪
static uint32_t g_lastMotionMs = 0;
static uint32_t g_bootMs = 0;
static uint32_t g_lastSampleMs = 0;

// ================= CSI 回调 =================
void csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 8) return;

  int n = info->len / 2;
  if (n > SUB_N) n = SUB_N;

  int rssiNow = info->rx_ctrl.rssi;
  float sumDiff = 0.0f;
  float ampSum = 0.0f;
  float bucketAcc[BUCKET_N] = {0};
  int   bucketCnt[BUCKET_N] = {0};

  portENTER_CRITICAL(&csiMux);
  g_rssi = rssiNow;

  if (!g_baseInit) {
    for (int i = 0; i < n; i++) {
      int im = (int8_t)info->buf[2 * i];
      int re = (int8_t)info->buf[2 * i + 1];
      float mag = fabsf((float)re) + fabsf((float)im);
      g_baseMag[i] = mag;
      g_subDiff[i] = 0.0f;
      ampSum += mag;
    }
    g_latestAmpSum = ampSum;
    g_baseInit = true;
    g_calibFrames = 0;
  } else {
    for (int i = 0; i < n; i++) {
      int im = (int8_t)info->buf[2 * i];
      int re = (int8_t)info->buf[2 * i + 1];
      float mag = fabsf((float)re) + fabsf((float)im);
      ampSum += mag;

      float d = fabsf(mag - g_baseMag[i]);
      g_subDiff[i] = d;
      sumDiff += d;

      int b = (i * BUCKET_N) / SUB_N;
      if (b >= BUCKET_N) b = BUCKET_N - 1;
      bucketAcc[b] += d;
      bucketCnt[b]++;

      if (d < 10.0f) {
        g_baseMag[i] = g_baseMag[i] * 0.985f + mag * 0.015f;
      }
    }

    if (g_calibFrames < 80) {
      g_calibFrames++;
      sumDiff = 0.0f;
      for (int b = 0; b < BUCKET_N; b++) bucketAcc[b] = 0;
    }

    float avgDiff = sumDiff / (float)n;
    g_rawDiff = g_rawDiff * 0.78f + avgDiff * 0.22f;
    g_latestAmpSum = g_latestAmpSum * 0.7f + ampSum * 0.3f;

    for (int b = 0; b < BUCKET_N; b++) {
      float v = (bucketCnt[b] > 0) ? (bucketAcc[b] / bucketCnt[b]) : 0.0f;
      g_bucketEnergy[b] = g_bucketEnergy[b] * 0.72f + v * 0.28f;
    }

    g_csiPackets++;
    g_csiReady = true;
  }
  portEXIT_CRITICAL(&csiMux);
}

// ================= 下行流量触发 =================
void sendTriggerPacket() {
  static const uint8_t dnsQuery[] = {
    0x12, 0x34, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00,
    0x01, 'a', 0x00,
    0x00, 0x01, 0x00, 0x01
  };

  IPAddress gw = WiFi.gatewayIP();
  if (gw != IPAddress(0, 0, 0, 0)) {
    udp.beginPacket(gw, 53);
    udp.write(dnsQuery, sizeof(dnsQuery));
    udp.endPacket();
  }

  // 再发一个外部 DNS，提高下行 OFDM 回包概率
  static uint32_t lastExt = 0;
  if (millis() - lastExt > 120) {
    lastExt = millis();
    udp.beginPacket(IPAddress(223, 5, 5, 5), 53);
    udp.write(dnsQuery, sizeof(dnsQuery));
    udp.endPacket();
  }
}

// ================= Goertzel 呼吸分析 =================
static float goertzelMag(const float *buf, int N, float mean, int k) {
  float w = 2.0f * (float)PI * k / (float)N;
  float coeff = 2.0f * cosf(w);
  float s0 = 0, s1 = 0, s2 = 0;

  for (int i = 0; i < N; i++) {
    float x = buf[i] - mean;
    s0 = x + coeff * s1 - s2;
    s2 = s1;
    s1 = s0;
  }
  float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
  if (power < 0) power = 0;
  return sqrtf(power) * 2.0f / (float)N;
}

static void analyzeBreath() {
  if (g_breathCount < BREATH_N) {
    g_breathScore = 0.0f;
    g_breathBpm = 0.0f;
    return;
  }

  // 拷贝并去均值
  float mean = 0.0f;
  for (int i = 0; i < BREATH_N; i++) mean += g_breathBuf[i];
  mean /= (float)BREATH_N;
  if (mean < 1.0f) mean = 1.0f;

  // 10Hz, N=64: bin k=1..4 对应 0.156~0.625Hz ≈ 9~37 bpm
  float bestMag = 0.0f;
  float totalMag = 0.0f;
  int   bestK = 1;

  for (int k = 1; k <= 4; k++) {
    float m = goertzelMag(g_breathBuf, BREATH_N, mean, k);
    if (m > bestMag) {
      bestMag = m;
      bestK = k;
    }
    totalMag += m;
  }

  // 相对幅度指标，避免原始幅度大小差异
  g_breathScore = (bestMag / mean) * 1000.0f;
  float freqHz = (float)bestK * BREATH_FS_HZ / (float)BREATH_N;
  g_breathBpm = freqHz * 60.0f;

  // 如果整体不显著，压低分数
  if (totalMag < bestMag * 1.15f) {
    // ok
  }
}

// ================= 状态机与多点更新 =================
void updateEstimate() {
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
  bool motion = (ready && g_dispScore > MOTION_TRIGGER);

  if (motion) {
    g_lastMotionMs = now;
    g_state = STATE_MOVING;

    // 运动时呼吸缓冲作废，重新积累
    g_breathCount = 0;
    g_breathIdx = 0;
    g_breathScore = 0.0f;
    g_breathBpm = 0.0f;

    // 更新多点
    float near = constrain((g_dispRssi + 85.0f) / 40.0f, 0.0f, 1.0f);
    float baseY = near * 2.0f - 1.0f;

    for (int b = 0; b < BUCKET_N; b++) {
      if (bucket[b] < BUCKET_TRIGGER) continue;

      int row = b % 4;
      float rowOffset = ((float)row - 1.5f) * 0.35f;
      float y = constrain(baseY + rowOffset, -0.88f, 0.88f);

      float jitter = (bucket[b] / 20.0f) * 0.15f;
      float x = constrain(kSlotX[b] + sinf((float)now * 0.004f + b) * jitter,
                          -0.88f, 0.88f);

      int idx = -1;
      for (int i = 0; i < MAX_POINTS; i++) {
        if (g_points[i].active &&
            fabsf(g_points[i].x - kSlotX[b]) < 0.25f &&
            fabsf(g_points[i].y - y) < 0.35f) {
          idx = i; break;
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
            oldest = g_points[i].bornMs; idx = i;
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
  } else {
    // 清理运动点余晖
    for (int i = 0; i < MAX_POINTS; i++) {
      if (g_points[i].active && now - g_points[i].bornMs > POINT_TTL_MS) {
        g_points[i].active = false;
      }
    }

    if (now - g_bootMs < 8000) {
      g_state = STATE_CALIB;
    } else if (now - g_lastMotionMs < HOLD_MS) {
      g_state = STATE_HOLD;
    } else {
      // 分析呼吸
      analyzeBreath();
      float th = BREATH_TRIGGER;
      if (th < g_emptyFloor * 1.8f) th = g_emptyFloor * 1.8f;

      if (g_breathCount >= BREATH_N && g_breathScore > th) {
        g_state = STATE_STILL;
      } else {
        g_state = STATE_EMPTY;
        // 缓慢学习空房间底噪
        g_emptyFloor = g_emptyFloor * 0.98f + g_breathScore * 0.02f;
      }
    }
  }
}

// ================= 绘制 =================
static void getBox(int &boxX, int &boxY, int &boxW, int &boxH) {
  int w = tft.width(), h = tft.height();
  boxW = (int)(w * BOX_W_RATIO);
  boxH = (int)(h * BOX_H_RATIO);
  boxX = (w - boxW) / 2;
  boxY = (h - boxH) / 2 + 6;
}

static const char* stateName() {
  switch (g_state) {
    case STATE_CALIB:  return "CALIBRATING";
    case STATE_EMPTY:  return "EMPTY";
    case STATE_MOVING: return "MOVING";
    case STATE_HOLD:   return "HOLD";
    case STATE_STILL:  return "STILL: BREATH";
  }
  return "";
}

void drawFrame() {
  int boxX, boxY, boxW, boxH;
  getBox(boxX, boxY, boxW, boxH);
  int w = tft.width(), h = tft.height();

  tft.startWrite();
  tft.fillScreen(TFT_BLACK);

  tft.drawRect(boxX, boxY, boxW, boxH, TFT_CYAN);
  tft.drawRect(boxX + 1, boxY + 1, boxW - 2, boxH - 2, TFT_DARKGREEN);

  for (int i = 1; i < 3; i++) {
    int y = boxY + boxH * i / 3;
    tft.drawFastHLine(boxX + 2, y, boxW - 4, TFT_DARKGREEN);
  }
  tft.drawFastVLine(boxX + boxW / 2, boxY + 2, boxH - 4, tft.color565(0, 45, 45));

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(boxX + 4, boxY + 4);            tft.print("FAR");
  tft.setCursor(boxX + 4, boxY + boxH / 2 - 4); tft.print("MID");
  tft.setCursor(boxX + 4, boxY + boxH - 14);    tft.print("NEAR");

  tft.setCursor(4, 2);
  char buf[64];
  snprintf(buf, sizeof(buf), "CSI RADAR  %.1f  rssi:%d", g_dispScore, (int)g_dispRssi);
  tft.print(buf);

  tft.setCursor(4, h - 12);
  uint16_t c = TFT_GREEN;
  if (g_state == STATE_MOVING || g_state == STATE_STILL) c = TFT_RED;
  else if (g_state == STATE_CALIB || g_state == STATE_HOLD) c = TFT_YELLOW;
  tft.setTextColor(c, TFT_BLACK);
  tft.print(stateName());

  tft.endWrite();
}

void drawBreathWave(int boxX, int boxY, int boxW, int boxH) {
  if (g_breathCount < BREATH_N) return;

  float mean = 0.0f;
  for (int i = 0; i < BREATH_N; i++) mean += g_breathBuf[i];
  mean /= (float)BREATH_N;

  // 找最大偏差用于缩放
  float maxDev = 1.0f;
  for (int i = 0; i < BREATH_N; i++) {
    float d = fabsf(g_breathBuf[i] - mean);
    if (d > maxDev) maxDev = d;
  }

  int y0 = boxY + boxH - 26;
  int hWave = 20;
  int xStart = boxX + 6;
  int xEnd   = boxX + boxW - 6;

  int prevX = xStart;
  int prevY = y0;

  for (int i = 0; i < BREATH_N; i++) {
    int idx = (g_breathIdx + i) % BREATH_N;
    float dev = (g_breathBuf[idx] - mean) / maxDev;
    int x = xStart + (xEnd - xStart) * i / (BREATH_N - 1);
    int y = y0 + (int)(-dev * hWave * 0.5f);
    y = constrain(y, y0 - hWave, y0 + hWave);

    if (i > 0) tft.drawLine(prevX, prevY, x, y, TFT_CYAN);
    prevX = x; prevY = y;
  }
}

void drawDynamic() {
  int boxX, boxY, boxW, boxH;
  getBox(boxX, boxY, boxW, boxH);

  tft.startWrite();
  tft.fillRect(boxX + 2, boxY + 2, boxW - 4, boxH - 4, TFT_BLACK);

  for (int i = 1; i < 3; i++) {
    int y = boxY + boxH * i / 3;
    tft.drawFastHLine(boxX + 2, y, boxW - 4, TFT_DARKGREEN);
  }
  tft.drawFastVLine(boxX + boxW / 2, boxY + 2, boxH - 4, tft.color565(0, 45, 45));

  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(boxX + 4, boxY + 4);            tft.print("FAR");
  tft.setCursor(boxX + 4, boxY + boxH / 2 - 4); tft.print("MID");
  tft.setCursor(boxX + 4, boxY + boxH - 14);    tft.print("NEAR");

  uint32_t now = millis();

  if (g_state == STATE_MOVING || g_state == STATE_HOLD) {
    // 画运动多点
    for (int i = 0; i < MAX_POINTS; i++) {
      if (!g_points[i].active) continue;
      uint32_t age = now - g_points[i].bornMs;
      if (age > POINT_TTL_MS) continue;

      float life = 1.0f - (float)age / (float)POINT_TTL_MS;
      float eNorm = constrain(g_points[i].energy / 12.0f, 0.0f, 1.0f);
      float strength = eNorm * (0.35f + 0.65f * life);

      int px = boxX + boxW / 2 + (int)(g_points[i].x * (boxW / 2 - 10));
      int py = boxY + boxH / 2 + (int)(g_points[i].y * (boxH / 2 - 14));
      px = constrain(px, boxX + 6, boxX + boxW - 6);
      py = constrain(py, boxY + 6, boxY + boxH - 24);

      int r = 2 + (int)(strength * 5.0f);

      tft.drawFastHLine(boxX + 2, py, boxW - 4, tft.color565(0, 35, 20));
      tft.drawFastVLine(px, boxY + 2, boxH - 26, tft.color565(0, 35, 20));

      tft.drawCircle(px, py, r + 3, tft.color565(110, 25, 0));
      tft.drawCircle(px, py, r + 1, TFT_ORANGE);
      tft.fillCircle(px, py, r, TFT_RED);
      tft.fillCircle(px, py, max(1, r / 2), TFT_YELLOW);
    }
  } else if (g_state == STATE_STILL) {
    // 静止呼吸：画呼吸波形 + 脉动圈
    drawBreathWave(boxX, boxY, boxW, boxH);

    float phase = (sinf((float)now * 0.004f) + 1.0f) * 0.5f;
    int cx = boxX + boxW / 2;
    int cy = boxY + boxH / 2 - 10;
    int r = 8 + (int)(phase * 10.0f);

    tft.drawCircle(cx, cy, r + 4, tft.color565(0, 80, 80));
    tft.drawCircle(cx, cy, r, TFT_CYAN);
    tft.fillCircle(cx, cy, 4, TFT_GREEN);

    char buf[48];
    snprintf(buf, sizeof(buf), "BREATH %.0f bpm  sc:%.1f", g_breathBpm, g_breathScore);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(boxX + 4, boxY + boxH / 2 - 24);
    tft.print(buf);
  } else {
    // EMPTY / CALIB：画底部呼吸能量条
    float v = constrain(g_breathScore / 5.0f, 0.0f, 1.0f);
    int bw = (int)((boxW - 12) * v);
    int y = boxY + boxH - 20;
    tft.drawRect(boxX + 6, y, boxW - 12, 8, TFT_DARKGREEN);
    tft.fillRect(boxX + 6, y, bw, 8, TFT_GREEN);

    if (g_state == STATE_CALIB) {
      tft.setTextColor(TFT_YELLOW, TFT_BLACK);
      tft.setCursor(boxX + 6, boxY + boxH - 34);
      tft.print("Keep quiet, calibrating...");
    }
  }

  // 底部 16 桶柱（运动/静止都显示）
  float bucket[BUCKET_N];
  portENTER_CRITICAL(&csiMux);
  for (int b = 0; b < BUCKET_N; b++) bucket[b] = g_bucketEnergy[b];
  portEXIT_CRITICAL(&csiMux);

  int barAreaW = boxW - 8;
  int colW = max(2, barAreaW / BUCKET_N);
  int baseY = boxY + boxH - 4;
  for (int b = 0; b < BUCKET_N; b++) {
    float v = constrain(bucket[b] / 12.0f, 0.0f, 1.0f);
    int bh = (int)(v * 14.0f);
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
  for (int i = 0; i < BREATH_N; i++) g_breathBuf[i] = 0.0f;

  g_bootMs = millis();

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

  if (millis() - lastTrig > 30) {
    lastTrig = millis();
    sendTriggerPacket();
  }

  // 10Hz 采样 CSI 幅度和，用于呼吸分析
  if (millis() - g_lastSampleMs >= 100) {
    g_lastSampleMs = millis();

    float amp;
    portENTER_CRITICAL(&csiMux);
    amp = g_latestAmpSum;
    portEXIT_CRITICAL(&csiMux);

    // 运动时不要污染呼吸窗口
    if (g_state != STATE_MOVING) {
      g_breathBuf[g_breathIdx] = amp;
      g_breathIdx = (g_breathIdx + 1) % BREATH_N;
      if (g_breathCount < BREATH_N) g_breathCount++;
    }
  }

  updateEstimate();

  if (millis() - lastDraw > 150) {
    lastDraw = millis();
    drawDynamic();
  }

  if (millis() - lastLog > 1000) {
    lastLog = millis();
    Serial.printf("[%s] motion=%.2f breath=%.2f (floor=%.2f) bpm=%.0f pkts=%lu\n",
                  stateName(), g_dispScore, g_breathScore, g_emptyFloor,
                  g_breathBpm, (unsigned long)g_csiPackets);
  }

  delay(5);
}
