#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include "LovyanGFX.hpp"
#include <cmath>

// ================= 用户配置 =================
#define WIFI_SSID "602"
#define WIFI_PASS "13870961620"

// 屏幕引脚（按你之前提供的）
#define PIN_SCL 4
#define PIN_SDA 6
#define PIN_RES 5
#define PIN_DC  7
#define PIN_CS  10
#define PIN_BLK 3

// CSI 运动阈值（可按现场调）
#define SCORE_TRIGGER 18.0f
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // 如果屏幕是 ILI9341 改 Panel_ILI9341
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

volatile float g_score = 0.0f;
volatile float g_rawDiff = 0.0f;
volatile uint32_t g_csiPackets = 0;
volatile bool g_csiReady = false;

static float g_baseMag[64];
static bool  g_baseInit = false;
static uint32_t g_calibFrames = 0;
static float g_subDiff[64]; // 64 子载波差异，供雷达显示

// ================= CSI 回调 =================
void csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 8) return;

  int n = info->len / 2; // 每个子载波 2 字节（imag, real）
  if (n > 64) n = 64;

  float sumDiff = 0.0f;

  portENTER_CRITICAL(&csiMux);
  if (!g_baseInit) {
    for (int i = 0; i < n; i++) {
      int re = (int)info->buf[2 * i + 1];
      int im = (int)info->buf[2 * i];
      g_baseMag[i] = (float)(abs(re) + abs(im));
      g_subDiff[i] = 0.0f;
    }
    g_baseInit = true;
    g_calibFrames = 0;
  } else {
    for (int i = 0; i < n; i++) {
      int re = (int)info->buf[2 * i + 1];
      int im = (int)info->buf[2 * i];
      float mag = (float)(abs(re) + abs(im));

      float d = fabsf(mag - g_baseMag[i]);
      sumDiff += d;
      g_subDiff[i] = d;

      // 慢速跟踪基线，只在非剧烈变化时更新
      if (d < 12.0f) {
        g_baseMag[i] = g_baseMag[i] * 0.985f + mag * 0.015f;
      }
    }

    // 上电前 120 帧只用于稳定基线
    if (g_calibFrames < 120) {
      g_calibFrames++;
      sumDiff = 0.0f;
    }

    float avgDiff = sumDiff / (float)n;
    g_rawDiff = g_rawDiff * 0.75f + avgDiff * 0.25f;
    g_csiPackets++;
    g_csiReady = true;
  }
  portEXIT_CRITICAL(&csiMux);
}

// ================= 发送下行触发包 =================
// 向网关/公共 DNS 发 UDP DNS 查询，让路由器回包，持续产生下行 CSI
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

// ================= 雷达绘制 =================
static float g_sweepDeg = 0.0f;
static float g_displayScore = 0.0f;

void drawRadar() {
  int w = tft.width();
  int h = tft.height();
  int cx = w / 2;
  int cy = h / 2;
  int R  = min(cx, cy) - 18;
  int r0 = 10; // 中心小圆，避免中心线叠成一团亮斑

  tft.startWrite();
  tft.fillScreen(TFT_BLACK);

  // 距离环
  for (int k = 1; k <= 4; k++) {
    int r = R * k / 4;
    tft.drawCircle(cx, cy, r, TFT_DARKGREEN);
  }

  // 十字线
  tft.drawFastHLine(cx - R, cy, R * 2, TFT_DARKGREEN);
  tft.drawFastVLine(cx, cy - R, R * 2, TFT_DARKGREEN);

  // 中心原点
  tft.drawCircle(cx, cy, r0, TFT_CYAN);
  tft.fillCircle(cx, cy, 2, TFT_CYAN);

  // 扫描线 + 余晖（从 r0 开始画，不到中心）
  for (int k = 0; k < 5; k++) {
    float a = (g_sweepDeg - k * 8.0f) * DEG_TO_RAD;
    uint16_t col = (k == 0) ? TFT_GREEN :
                   (k == 1) ? tft.color565(0, 160, 0) :
                   (k == 2) ? tft.color565(0, 110, 0) :
                   (k == 3) ? tft.color565(0, 70, 0) :
                              tft.color565(0, 35, 0);

    int x0 = cx + (int)(cosf(a) * r0);
    int y0 = cy + (int)(sinf(a) * r0);
    int x1 = cx + (int)(cosf(a) * R);
    int y1 = cy + (int)(sinf(a) * R);
    tft.drawLine(x0, y0, x1, y1, col);
  }

  // 子载波 CSI 回波点：把 64 个子载波映射到圆环上
  float scoreNow;
  float subCopy[64];
  bool ready;
  uint32_t pkts;

  portENTER_CRITICAL(&csiMux);
  scoreNow = g_rawDiff;
  ready = g_csiReady;
  pkts = g_csiPackets;
  for (int i = 0; i < 64; i++) subCopy[i] = g_subDiff[i];
  portEXIT_CRITICAL(&csiMux);

  if (ready && scoreNow > SCORE_TRIGGER) {
    float norm = constrain((scoreNow - SCORE_TRIGGER) / 20.0f, 0.0f, 1.0f);

    for (int i = 0; i < 64; i++) {
      float d = subCopy[i];
      if (d < 2.0f) continue;

      float ang = ((float)i / 64.0f) * 360.0f * DEG_TO_RAD;
      float dn = constrain(d / 20.0f, 0.0f, 1.0f);
      float rad = (float)r0 + (R - r0) * (0.25f + 0.7f * dn);

      int px = cx + (int)(cosf(ang) * rad);
      int py = cy + (int)(sinf(ang) * rad);

      uint16_t col;
      if (dn > 0.75f) col = TFT_RED;
      else if (dn > 0.45f) col = TFT_ORANGE;
      else col = TFT_YELLOW;

      int blob = 2 + (int)(dn * 4.0f) + (int)(norm * 2.0f);
      tft.fillCircle(px, py, blob, col);
    }
  }

  // HUD
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 4);

  char buf[64];
  if (!ready) {
    snprintf(buf, sizeof(buf), "CSI RADAR  CALIBRATING...");
  } else {
    snprintf(buf, sizeof(buf), "CSI RADAR  diff:%.1f  pkts:%lu",
             scoreNow, (unsigned long)pkts);
  }
  tft.print(buf);

  tft.setCursor(4, h - 12);
  if (ready && scoreNow > SCORE_TRIGGER) {
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.print("MOTION DETECTED");
  } else {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.print("IDLE / NO MOTION");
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
  } else {
    Serial.println("\n[WiFi] connect timeout, CSI may not work");
  }

  udp.begin(12345);

  // 配置 CSI
  wifi_csi_config_t csi_cfg = {};
  csi_cfg.lltf_en           = true;
  csi_cfg.htltf_en          = true;
  csi_cfg.stbc_htltf2_en    = false;
  csi_cfg.ltf_merge_en      = true;
  csi_cfg.channel_filter_en = false;
  csi_cfg.manu_scale        = false;

  esp_err_t err = esp_wifi_set_csi_config(&csi_cfg);
  if (err != ESP_OK) {
    Serial.printf("[CSI] set config failed: %d\n", (int)err);
  }

  err = esp_wifi_set_csi_rx_cb(csi_rx_cb, nullptr);
  if (err != ESP_OK) {
    Serial.printf("[CSI] set cb failed: %d\n", (int)err);
  }

  err = esp_wifi_set_csi(true);
  if (err != ESP_OK) {
    Serial.printf("[CSI] enable failed: %d\n", (int)err);
  } else {
    Serial.println("[CSI] enabled");
  }

  drawRadar();
}

void loop() {
  // 每 50ms 发一个 UDP DNS 查询，触发路由器下行回包
  static uint32_t lastTrig = 0;
  if (millis() - lastTrig > 50) {
    lastTrig = millis();
    sendTriggerPacket();
  }

  // 屏幕约 6~7 FPS 刷新
  static uint32_t lastDraw = 0;
  if (millis() - lastDraw > 150) {
    lastDraw = millis();
    g_sweepDeg += 14.0f;
    if (g_sweepDeg >= 360.0f) g_sweepDeg -= 360.0f;
    drawRadar();
  }

  // 串口状态
  static uint32_t lastLog = 0;
  if (millis() - lastLog > 1000) {
    lastLog = millis();
    float rd, sc;
    bool ready;
    uint32_t pkts;
    portENTER_CRITICAL(&csiMux);
    rd = g_rawDiff;
    sc = g_score;
    ready = g_csiReady;
    pkts = g_csiPackets;
    portEXIT_CRITICAL(&csiMux);
    Serial.printf("[CSI] ready=%d pkts=%lu diff=%.2f\n",
                  ready ? 1 : 0, (unsigned long)pkts, rd);
  }

  delay(5);
}
