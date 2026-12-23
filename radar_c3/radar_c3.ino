#include <WiFi.h>
#include <ESPectre.h>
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
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // 如为 ILI9341 改 Panel_ILI9341
  lgfx::Bus_SPI _bus;

public:
  LGFX() {
    auto bus_cfg = _bus.config();
    bus_cfg.spi_host   = SPI2_HOST;
    bus_cfg.spi_mode   = 0;
    bus_cfg.freq_write = 40000000;
    bus_cfg.spi_3wire  = true;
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
    pcfg.invert       = true;
    _panel.config(pcfg);
    setPanel(&_panel);
  }
};

LGFX tft;
ESPectre sensor;

// CSI 运动分数与状态
volatile float g_motion_score = 0.0f;
volatile bool  g_motion_detected = false;
volatile bool  g_sensor_ready = false;

// 雷达动画状态
float g_blob_radius = 0.0f;
float g_blob_alpha  = 0.0f;
uint32_t g_last_draw = 0;

// ================= 雷达绘制 =================
void draw_radar() {
  int w = tft.width(), h = tft.height();
  int cx = w / 2, cy = h / 2;
  int R  = min(cx, cy) - 18;

  tft.fillScreen(TFT_BLACK);

  // 距离环
  for (int m = 2; m <= 10; m += 2) {
    int r = (int)(R * m / 10.0f);
    tft.drawCircle(cx, cy, r, TFT_DARKGREEN);
  }
  tft.drawFastHLine(cx - R, cy, R * 2, TFT_DARKGREEN);
  tft.drawFastVLine(cx, cy - R, R * 2, TFT_DARKGREEN);

  // 扫描线（纯装饰，与 CSI 数据无关）
  static float sweep = 0;
  for (int k = 0; k < 3; k++) {
    float a = (sweep - k * 12.0f) * DEG_TO_RAD;
    uint16_t col = (k == 0) ? TFT_GREEN :
                   (k == 1) ? tft.color565(0, 120, 0) :
                              tft.color565(0, 60, 0);
    tft.drawLine(cx, cy,
                 cx + cosf(a) * R,
                 cy + sinf(a) * R, col);
  }
  sweep += 8.0f;
  if (sweep >= 360.0f) sweep -= 360.0f;

  // CSI 运动光斑：分数越高，光斑越大越亮
  if (g_motion_detected && g_sensor_ready) {
    int blobR = (int)(g_blob_radius);
    if (blobR < 4) blobR = 4;
    int px = cx + (int)(cosf(-90.0f * DEG_TO_RAD) * R * 0.45f);
    int py = cy + (int)(sinf(-90.0f * DEG_TO_RAD) * R * 0.45f);

    tft.fillCircle(px, py, blobR, TFT_RED);
    tft.drawCircle(px, py, blobR + 4, TFT_ORANGE);
    tft.drawCircle(px, py, blobR + 8, tft.color565(120, 40, 0));
  }

  // HUD
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 4);
  char buf[64];
  snprintf(buf, sizeof(buf), "CSI RADAR  score:%.0f", g_motion_score);
  tft.print(buf);

  tft.setCursor(4, h - 12);
  snprintf(buf, sizeof(buf), "%s", g_motion_detected ? "MOTION" : "IDLE");
  tft.print(buf);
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

  // 等待 Wi-Fi 连接（不阻塞过久）
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
  }

  // 启动 CSI 运动传感器
  sensor.onMotion([](bool motion) {
    g_motion_detected = motion;
  });
  sensor.begin();
  Serial.println("[CSI] sensor.begin() called, calibrating...");
}

void loop() {
  sensor.loop();

  // 读取运动分数
  if (sensor.ready()) {
    g_sensor_ready = true;
    g_motion_score = sensor.motionScore();

    // 分数映射到光斑半径和亮度
    float norm = constrain(g_motion_score / 100.0f, 0.0f, 1.0f);
    g_blob_radius = 4.0f + norm * 18.0f;
    g_blob_alpha  = norm;
  }

  // 约 8 FPS 刷新屏幕
  if (millis() - g_last_draw > 120) {
    g_last_draw = millis();
    draw_radar();
  }

  delay(10);
}
