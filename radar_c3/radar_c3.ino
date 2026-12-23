#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include "LovyanGFX.hpp"
#include <cmath>

// ================= 用户配置 =================
#define WIFI_SSID "YOUR_WIFI_SSID"
#define WIFI_PASS "YOUR_WIFI_PASSWORD"

// 你的 SPI 屏引脚
#define PIN_SCL 4
#define PIN_SDA 6
#define PIN_RES 5
#define PIN_DC  7
#define PIN_CS  10
#define PIN_BLK 3

// 雷达最大显示距离（米）
#define MAX_DIST_M 10.0f
// 假设目标方向：屏幕正上方 -90°，扇区半宽 ±20°
#define ASSUMED_DEG     -90.0f
#define SECTOR_HALF_DEG  20.0f
// ============================================

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789 _panel; // 如果是 ILI9341 改成 Panel_ILI9341；ST7735 改成 Panel_ST7735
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
    pcfg.panel_width  = 240; // 根据你的屏幕改
    pcfg.panel_height = 240; // 根据你的屏幕改
    pcfg.offset_x     = 0;
    pcfg.offset_y     = 0;
    pcfg.invert       = true; // ST7789 常见需要 true；颜色反了改 false
    pcfg.rgb_order    = false;
    _panel.config(pcfg);
    setPanel(&_panel);
  }
};

LGFX tft;

// ================= FTM / WiFi 状态 =================
static volatile bool     g_connected     = false;
static volatile bool     g_ftm_active    = false;
static volatile bool     g_ftm_inflight  = false;
static volatile float    g_ftm_dist_m    = -1.0f;
static volatile uint32_t g_last_ftm_ms   = 0;
static volatile uint32_t g_ftm_start_ms  = 0;

static uint8_t g_ap_bssid[6];
static uint8_t g_ap_channel = 1;

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) {
  if (event_base != WIFI_EVENT) return;

  if (event_id == WIFI_EVENT_STA_CONNECTED) {
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
      memcpy(g_ap_bssid, ap.bssid, 6);
      g_ap_channel = ap.primary;
      g_connected = true;
      Serial.printf("[WiFi] connected, AP ch=%u\n", g_ap_channel);
    }
  } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
    g_connected = false;
    g_ftm_active = false;
    Serial.println("[WiFi] disconnected");
  }
#if defined(CONFIG_ESP_WIFI_FTM_ENABLE) && CONFIG_ESP_WIFI_FTM_ENABLE
  else if (event_id == WIFI_EVENT_FTM_REPORT) {
    auto* r = (wifi_event_ftm_report_t*)event_data;
    g_ftm_inflight = false;
    if (r && r->status == 0 && r->dist_est > 0) {
      float d = r->dist_est / 100.0f; // cm -> m
      if (d > 0.2f && d < 100.0f) {
        g_ftm_dist_m = d;
        g_ftm_active = true;
        g_last_ftm_ms = millis();
        Serial.printf("[FTM] dist=%.2fm\n", d);
      }
    } else {
      Serial.println("[FTM] report failed");
    }
  }
#endif
}

static bool start_ftm() {
#if defined(CONFIG_ESP_WIFI_FTM_ENABLE) && CONFIG_ESP_WIFI_FTM_ENABLE
  if (!g_connected) return false;
  wifi_ftm_initiator_cfg_t cfg = {};
  memcpy(cfg.resp_mac, g_ap_bssid, 6);
  cfg.channel = g_ap_channel;
  cfg.frm_count = 32;
  cfg.burst_period = 0;
  esp_err_t err = esp_wifi_ftm_initiate_session(&cfg);
  if (err == ESP_OK) {
    g_ftm_start_ms = millis();
    return true;
  }
  Serial.printf("[FTM] initiate err=%d\n", (int)err);
  return false;
#else
  return false;
#endif
}

// 距离滤波：FTM 优先，失败则 RSSI 粗估 + 呼吸动画
static float get_display_distance(bool &is_ftm) {
  static float filt = -1.0f;
  if (g_ftm_active && g_ftm_dist_m > 0.0f) {
    is_ftm = true;
    float raw = g_ftm_dist_m;
    if (filt <= 0.0f) filt = raw;
    else filt = filt * 0.7f + raw * 0.3f;
    return constrain(filt, 0.3f, MAX_DIST_M);
  }

  is_ftm = false;
  int rssi = WiFi.RSSI();
  if (rssi < -100 || rssi > 0) rssi = -70;
  float est = powf(10.0f, (-40.0f - rssi) / 22.0f);
  est = constrain(est, 1.0f, MAX_DIST_M);
  est += sinf(millis() * 0.001f) * 0.35f;
  return constrain(est, 0.5f, MAX_DIST_M);
}

// ================= 雷达绘制 =================
static void draw_radar(float dist_m, bool is_ftm, float sweep_deg) {
  int w = tft.width();
  int h = tft.height();
  int cx = w / 2;
  int cy = h / 2;
  int R  = min(cx, cy) - 18;

  tft.fillScreen(TFT_BLACK);

  // 1. 假设方向扇区：-90° ± 20°
  float secStart = ASSUMED_DEG - SECTOR_HALF_DEG;
  float secEnd   = ASSUMED_DEG + SECTOR_HALF_DEG;
  uint16_t sectorColor = tft.color565(0, 45, 75);
  for (float a = secStart; a <= secEnd; a += 2.0f) {
    float rad = a * DEG_TO_RAD;
    int x = cx + cosf(rad) * R;
    int y = cy + sinf(rad) * R;
    tft.drawLine(cx, cy, x, y, sectorColor);
  }
  {
    float r1 = secStart * DEG_TO_RAD;
    float r2 = secEnd * DEG_TO_RAD;
    tft.drawLine(cx, cy, cx + cosf(r1) * R, cy + sinf(r1) * R, TFT_CYAN);
    tft.drawLine(cx, cy, cx + cosf(r2) * R, cy + sinf(r2) * R, TFT_CYAN);
  }

  // 2. 距离环，每 2m 一圈
  for (int m = 2; m <= (int)MAX_DIST_M; m += 2) {
    int r = (int)(R * m / MAX_DIST_M);
    tft.drawCircle(cx, cy, r, TFT_DARKGREEN);
  }
  tft.drawFastHLine(cx - R, cy, R * 2, TFT_DARKGREEN);
  tft.drawFastVLine(cx, cy - R, R * 2, TFT_DARKGREEN);

  // 3. 扫描线 + 余晖
  for (int k = 0; k < 4; k++) {
    float ac = sweep_deg - k * 10.0f;
    uint16_t col = (k == 0) ? TFT_GREEN :
                   (k == 1) ? tft.color565(0, 170, 0) :
                   (k == 2) ? tft.color565(0, 100, 0) :
                              tft.color565(0, 50, 0);
    for (float a = ac - 4.0f; a <= ac + 4.0f; a += 2.0f) {
      float rad = a * DEG_TO_RAD;
      tft.drawLine(cx, cy,
                   cx + cosf(rad) * R,
                   cy + sinf(rad) * R, col);
    }
  }

  // 4. 目标光斑：落在假设方向 -90° 上，半径由距离决定
  float pr = (dist_m / MAX_DIST_M) * R;
  float radT = ASSUMED_DEG * DEG_TO_RAD;
  int px = cx + (int)(cosf(radT) * pr);
  int py = cy + (int)(sinf(radT) * pr);
  int blob = max(4, (int)(2.0f / MAX_DIST_M * R)); // ±2m 误差光斑

  tft.fillCircle(px, py, blob, TFT_RED);
  tft.drawCircle(px, py, blob, TFT_ORANGE);
  tft.drawCircle(px, py, blob + 3, TFT_ORANGE);

  // 5. HUD
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(4, 4);
  char buf[64];
  snprintf(buf, sizeof(buf), "RADAR C3  %s", is_ftm ? "FTM" : "RSSI-SIM");
  tft.print(buf);

  tft.setCursor(4, h - 12);
  snprintf(buf, sizeof(buf), "D:%.1fm  Sector:-90+/-20", dist_m);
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

  esp_event_handler_instance_register(
      WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, nullptr, nullptr);

  Serial.printf("[WiFi] connecting to %s ...\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void loop() {
  // 周期触发 FTM
  if (g_connected && !g_ftm_inflight && millis() - g_last_ftm_ms > 2500) {
    if (start_ftm()) {
      g_ftm_inflight = true;
    }
  }
  // FTM 超时
  if (g_ftm_inflight && millis() - g_ftm_start_ms > 4000) {
    g_ftm_inflight = false;
  }

  static float sweep_deg = 0.0f;
  static uint32_t last_draw = 0;

  if (millis() - last_draw > 120) {
    last_draw = millis();

    bool is_ftm = false;
    float dist = get_display_distance(is_ftm);
    draw_radar(dist, is_ftm, sweep_deg);

    sweep_deg += 12.0f;
    if (sweep_deg >= 360.0f) sweep_deg -= 360.0f;
  }

  delay(5);
}
