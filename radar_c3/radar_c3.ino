#include <WiFi.h>
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include "esp_wifi.h"
#include <math.h>

// ================ 1. 硬件引脚配置（你的截图原样保留） ================
#define PIN_SCL   4
#define PIN_SDA   6
#define PIN_RES   5
#define PIN_DC    7
#define PIN_CS    10
#define PIN_BLK   3

// ================ 2. Wi-Fi 配置（必须是 2.4GHz） ================
const char* WIFI_SSID = "602";
const char* WIFI_PASS = "13870961620";

// ================ 3. 屏幕初始化 ================
// ST7789 240x240，按你给的引脚初始化
Adafruit_ST7789 tft = Adafruit_ST7789(PIN_CS, PIN_DC, PIN_SDA, PIN_SCL, PIN_RES);

static const int SCR_W = 240;
static const int SCR_H = 240;
static const int N_SC = 64;          // HT20 常用 64 子载波

// ================ 4. 颜色定义 (RGB565) ================
#define COL_BG      0x0000
#define COL_CYAN    0x07FF
#define COL_DCYAN   0x0410
#define COL_GRID    0x0210
#define COL_RED     0xF800
#define COL_MAG     0xF81F
#define COL_YEL     0xFFE0
#define COL_GRN     0x07E0
#define COL_WHITE   0xFFFF
#define COL_GRAY    0x4208

// ================ 5. CSI 共享缓冲 ================
struct CsiFrame {
  int8_t  buf[128];   // 最多 64 对 I/Q
  uint16_t len;
  int8_t   rssi;
};

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static volatile CsiFrame gRaw;
static volatile bool gNewCsi = false;
static volatile uint32_t gFrameCount = 0;

// ================ 6. 感知状态 ================
static float baseAmp[N_SC];         // 校准基线
static float emaAmp[N_SC];          // 滑动均值
static float scActivity[N_SC];      // 每个子载波活跃度（驱动地面网格）
static float quietDiff = 0.0f;      // 安静基线差异
static float motionScore = 0.0f;    // 0~100
static bool  isMoving = false;
static uint32_t lockHoldMs = 0;
static int   calibrateRemain = 10;  // 10 秒校准

// 动画相位
static float animPhase = 0.0f;
static float radarAngle = 0.0f;

// ================ 7. CSI 回调 ================
static void csiRxCb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || info->len < 4) return;

  portENTER_CRITICAL(&mux);
  uint16_t cp = min<uint16_t>(info->len, sizeof(gRaw.buf));
  memcpy((void*)gRaw.buf, info->buf, cp);
  gRaw.len = cp;
  gRaw.rssi = info->rx_ctrl.rssi;
  gNewCsi = true;
  gFrameCount++;
  portEXIT_CRITICAL(&mux);
}

static void startCsi() {
  wifi_csi_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.lltf_en = true;
  cfg.htltf_en = true;
  cfg.ltf_merge_en = true;
  cfg.channel_filter_en = false;
  cfg.manu_scale = false;

  esp_wifi_set_csi_config(&cfg);
  esp_wifi_set_csi_rx_cb(csiRxCb, nullptr);
  esp_wifi_set_csi(true);
}

// ================ 8. 处理一帧 CSI ================
static void processCsi(const CsiFrame &f, bool calibrating) {
  int pairs = f.len / 2;
  if (pairs < 8) return;

  float amp[N_SC];
  float mean = 0.0f;
  int valid = min(pairs, N_SC);

  for (int i = 0; i < valid; i++) {
    // ESP-CSI 交替 I/Q：注意不同 core 可能顺序相反，用平方和无影响
    int8_t a = f.buf[2 * i];
    int8_t b = f.buf[2 * i + 1];
    amp[i] = sqrtf((float)a * a + (float)b * b);
    mean += amp[i];
  }
  mean /= valid;
  if (mean < 0.01f) return;

  float diffSum = 0.0f;
  for (int i = 0; i < N_SC; i++) {
    int idx = i % valid;
    float norm = amp[idx] / mean;

    if (calibrating) {
      baseAmp[i] = baseAmp[i] * 0.92f + norm * 0.08f;
      emaAmp[i]  = baseAmp[i];
      scActivity[i] = 0.0f;
    } else {
      float d = fabsf(norm - emaAmp[i]);
      diffSum += d;

      // 慢速 EMA，保留人体扰动
      emaAmp[i] = emaAmp[i] * 0.94f + norm * 0.06f;

      // 子载波相对基线活跃度，驱动地面格子
      float act = fabsf(norm - baseAmp[i]);
      scActivity[i] = scActivity[i] * 0.75f + act * 0.25f;
    }
  }

  if (calibrating) return;

  float rawDiff = diffSum / N_SC;

  // 安静期动态更新噪声底
  if (rawDiff < 0.08f) {
    quietDiff = quietDiff * 0.98f + rawDiff * 0.02f;
  }
  quietDiff = constrain(quietDiff, 0.015f, 0.12f);

  // 映射到 0~100
  float score = (rawDiff - quietDiff) * 220.0f;
  score = constrain(score, 0.0f, 100.0f);

  // 平滑
  motionScore = motionScore * 0.75f + score * 0.25f;

  if (motionScore > 32.0f) {
    isMoving = true;
    lockHoldMs = millis();   // 保持 TRACK LOCK 状态 3 秒
  } else if (millis() - lockHoldMs > 3000) {
    isMoving = false;
  }
}

// ================ 9. 3D 透视投影 ================
struct P3 { float x, y, z; };
struct P2 { int x, y; };

static P2 project3D(float x, float y, float z) {
  // 相机在 (0, 2.2, -3.0) 看向 (0, 0.8, 2.0)
  float camX = 0.0f, camY = 2.2f, camZ = -3.0f;
  float dx = x - camX;
  float dy = y - camY;
  float dz = z - camZ;

  float fov = 190.0f;
  float sx = SCR_W * 0.5f + (dx / dz) * fov;
  float sy = 122.0f - (dy / dz) * fov;

  P2 p;
  p.x = (int)constrain(sx, 0.0f, (float)SCR_W - 1);
  p.y = (int)constrain(sy, 32.0f, (float)SCR_H - 1);
  return p;
}

// ================ 10. 绘制全息地板网格 + 64 子载波瓷砖 ================
static void drawHoloFloor() {
  // 地面透视区域：x [-4,4], z [0,9]
  // 先画 8x8 网格单元，每格对应 1 个子载波
  for (int iz = 0; iz < 8; iz++) {
    for (int ix = 0; ix < 8; ix++) {
      int sc = iz * 8 + ix;
      float act = scActivity[sc];
      float lift = constrain(act * 1.8f, 0.0f, 0.9f); // 活跃度抬高方块

      float x0 = -4.0f + ix * 1.0f;
      float x1 = x0 + 0.82f;
      float z0 = 0.6f + iz * 1.0f;
      float z1 = z0 + 0.82f;

      P2 a = project3D(x0, lift, z0);
      P2 b = project3D(x1, lift, z0);
      P2 c = project3D(x1, lift, z1);
      P2 d = project3D(x0, lift, z1);

      uint16_t col = COL_GRID;
      if (act > 0.06f) col = COL_DCYAN;
      if (act > 0.12f) col = COL_CYAN;
      if (act > 0.22f) col = COL_YEL;
      if (act > 0.35f) col = COL_MAG;

      // 填充中心小矩形 / 画轮廓
      if (act > 0.10f) {
        int cx = (a.x + b.x + c.x + d.x) / 4;
        int cy = (a.y + b.y + c.y + d.y) / 4;
        int r = (int)constrain(act * 14.0f, 1.0f, 5.0f);
        tft.fillRect(cx - r, cy - r / 2, r * 2, max(1, r), col);
      }
      tft.drawLine(a.x, a.y, b.x, b.y, col);
      tft.drawLine(b.x, b.y, c.x, c.y, col);
      tft.drawLine(c.x, c.y, d.x, d.y, col);
      tft.drawLine(d.x, d.y, a.x, a.y, col);
    }
  }
}

// ================ 11. 绘制雷达扫描弧与全息骨架 ================
static void drawSkeletonAndRadar() {
  float centerX = 0.0f;
  float centerZ = 3.8f;

  // 运动时骨架稍微左右移动，增加“锁定追踪”感
  if (isMoving) {
    centerX = sinf(animPhase * 1.7f) * 0.45f;
  }

  float bounce = isMoving ? fabsf(sinf(animPhase * 3.0f)) * 0.12f : sinf(animPhase) * 0.025f;
  float stride = isMoving ? sinf(animPhase * 3.0f) * 0.40f : 0.0f;

  uint16_t bodyCol = isMoving ? COL_MAG : COL_CYAN;
  uint16_t hiCol   = isMoving ? COL_RED : COL_DCYAN;

  // 头部
  P2 head = project3D(centerX, 2.28f + bounce, centerZ);
  tft.drawCircle(head.x, head.y, 7, bodyCol);
  tft.drawCircle(head.x, head.y, 8, hiCol);

  // 脊柱
  P2 neck   = project3D(centerX, 2.08f + bounce, centerZ);
  P2 chest  = project3D(centerX, 1.78f + bounce, centerZ);
  P2 pelvis = project3D(centerX, 1.28f + bounce, centerZ);
  tft.drawLine(head.x, head.y + 7, neck.x, neck.y, bodyCol);
  tft.drawLine(neck.x, neck.y, chest.x, chest.y, bodyCol);
  tft.drawLine(chest.x, chest.y, pelvis.x, pelvis.y, bodyCol);

  // 肩膀与手臂
  float armSwing = isMoving ? stride : 0.0f;
  P2 lShoulder = project3D(centerX - 0.28f, 1.98f + bounce, centerZ);
  P2 rShoulder = project3D(centerX + 0.28f, 1.98f + bounce, centerZ);
  P2 lElbow    = project3D(centerX - 0.48f, 1.65f + bounce, centerZ - 0.25f + armSwing);
  P2 rElbow    = project3D(centerX + 0.48f, 1.65f + bounce, centerZ - 0.25f - armSwing);
  P2 lHand     = project3D(centerX - 0.55f, 1.35f + bounce, centerZ - 0.50f + armSwing * 1.5f);
  P2 rHand     = project3D(centerX + 0.55f, 1.35f + bounce, centerZ - 0.50f - armSwing * 1.5f);

  tft.drawLine(neck.x, neck.y, lShoulder.x, lShoulder.y, bodyCol);
  tft.drawLine(neck.x, neck.y, rShoulder.x, rShoulder.y, bodyCol);
  tft.drawLine(lShoulder.x, lShoulder.y, lElbow.x, lElbow.y, bodyCol);
  tft.drawLine(lElbow.x, lElbow.y, lHand.x, lHand.y, bodyCol);
  tft.drawLine(rShoulder.x, rShoulder.y, rElbow.x, rElbow.y, bodyCol);
  tft.drawLine(rElbow.x, rElbow.y, rHand.x, rHand.y, bodyCol);

  // 髋部与双腿
  P2 lHip  = project3D(centerX - 0.18f, 1.25f + bounce, centerZ);
  P2 rHip  = project3D(centerX + 0.18f, 1.25f + bounce, centerZ);
  P2 lKnee = project3D(centerX - 0.20f, 0.75f + bounce, centerZ + stride);
  P2 rKnee = project3D(centerX + 0.20f, 0.75f + bounce, centerZ - stride);
  P2 lFoot = project3D(centerX - 0.22f, 0.08f,            centerZ + stride * 1.6f);
  P2 rFoot = project3D(centerX + 0.22f, 0.08f,            centerZ - stride * 1.6f);

  tft.drawLine(pelvis.x, pelvis.y, lHip.x, lHip.y, bodyCol);
  tft.drawLine(pelvis.x, pelvis.y, rHip.x, rHip.y, bodyCol);
  tft.drawLine(lHip.x, lHip.y, lKnee.x, lKnee.y, bodyCol);
  tft.drawLine(lKnee.x, lKnee.y, lFoot.x, lFoot.y, bodyCol);
  tft.drawLine(rHip.x, rHip.y, rKnee.x, rKnee.y, bodyCol);
  tft.drawLine(rKnee.x, rKnee.y, rFoot.x, rFoot.y, bodyCol);

  // 底部扫描弧
  int baseY = 228;
  for (int r = 22; r <= 86; r += 16) {
    int x = 120 + (int)(cosf(radarAngle) * r);
    int y = baseY - (int)(sinf(radarAngle) * r * 0.22f);
    tft.drawCircle(120, baseY, r, COL_GRID);
    tft.drawLine(120, baseY, x, y, hiCol);
  }
}

// ================ 12. HUD 顶部状态栏 ================
static void drawHud() {
  tft.fillRect(0, 0, SCR_W, 32, COL_BG);
  tft.setTextSize(2);

  if (calibrateRemain > 0) {
    tft.setTextColor(COL_YEL, COL_BG);
    tft.setCursor(8, 4);
    tft.print("CALIBRATING ");
    tft.print(calibrateRemain);
    tft.print("s");
    return;
  }

  tft.setTextColor(isMoving ? COL_RED : COL_CYAN, COL_BG);
  tft.setCursor(8, 2);
  tft.print(isMoving ? "TRACK LOCK" : "SEARCH MODE");

  tft.setTextColor(COL_WHITE, COL_BG);
  tft.setCursor(160, 2);
  int val = (int)motionScore;
  if (val < 10) tft.print("  ");
  else if (val < 100) tft.print(" ");
  tft.print(val);
  tft.print("%");

  // 运动分数条
  int barW = (int)(motionScore * 2.2f);
  barW = constrain(barW, 0, SCR_W - 16);
  tft.fillRect(8, 24, SCR_W - 16, 5, COL_GRAY);
  uint16_t barCol = motionScore > 32 ? COL_RED : COL_GRN;
  tft.fillRect(8, 24, barW, 5, barCol);
}

// ================ 13. setup ================
void setup() {
  Serial.begin(115200);

  // 背光
  pinMode(PIN_BLK, OUTPUT);
  digitalWrite(PIN_BLK, HIGH);

  // 初始化屏幕
  tft.init(240, 240, SPI_MODE0);
  tft.setRotation(0);
  tft.fillScreen(COL_BG);

  // 启动画面
  tft.setTextColor(COL_CYAN, COL_BG);
  tft.setTextSize(2);
  tft.setCursor(24, 92);
  tft.println("WiFi HOLO RADAR");
  tft.setTextSize(1);
  tft.setTextColor(COL_WHITE, COL_BG);
  tft.setCursor(36, 124);
  tft.println("ESP32-C3 + CSI + ST7789");

  // 连接 Wi-Fi（CSI 必须工作在 STA 关联状态）
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  tft.setCursor(36, 144);
  tft.print("Connecting WiFi...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
  }
  tft.setCursor(36, 160);
  tft.print("CSI Starting...");
  delay(600);

  // 初始化基线数组
  for (int i = 0; i < N_SC; i++) {
    baseAmp[i] = 1.0f;
    emaAmp[i] = 1.0f;
    scActivity[i] = 0.0f;
  }

  startCsi();
  tft.fillScreen(COL_BG);
}

// ================ 14. loop ================
void loop() {
  uint32_t now = millis();

  // 处理新 CSI
  if (gNewCsi) {
    CsiFrame f;
    portENTER_CRITICAL(&mux);
    f = (CsiFrame)gRaw;
    gNewCsi = false;
    portEXIT_CRITICAL(&mux);

    bool calibrating = (calibrateRemain > 0);
    processCsi(f, calibrating);
  }

  // 校准倒计时（10 秒）
  static uint32_t lastSec = 0;
  if (calibrateRemain > 0 && now - lastSec >= 1000) {
    lastSec = now;
    calibrateRemain--;
    drawHud();
  }

  // 动效更新
  float speed = isMoving ? 0.16f : 0.03f;
  animPhase += speed;
  radarAngle += 0.07f;
  if (radarAngle > TWO_PI) radarAngle -= TWO_PI;

  // 逐帧刷新
  tft.fillRect(0, 32, SCR_W, SCR_H - 32, COL_BG);

  if (calibrateRemain > 0) {
    // 校准中显示等待环
    tft.drawCircle(120, 128, 46, COL_DCYAN);
    tft.drawCircle(120, 128, 30 + (int)(sinf(animPhase) * 4), COL_CYAN);
    tft.setTextColor(COL_YEL, COL_BG);
    tft.setTextSize(2);
    tft.setCursor(48, 120);
    tft.print("KEEP STILL");
  } else {
    drawHoloFloor();
    drawSkeletonAndRadar();
  }

  drawHud();

  // 控制刷新率约 18~20 FPS，避免 C3 内存/SPI 过载
  delay(45);
}
