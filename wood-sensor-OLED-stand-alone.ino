#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>
#include <string.h>

// ===================== Pins / wiring =====================
#define I2C_SDA 33
#define I2C_SCL 32
const int SENSOR_PWR_PIN = 2;   // probe power (HIGH during read if pulsed)

// OLED (SPI SSD1306 128x64) on: SCLK=18, MOSI=23, CS=5, DC=15, RST=17
U8G2_SSD1306_128X64_NONAME_F_4W_HW_SPI u8g2(
  U8G2_R0, /*cs=*/5, /*dc=*/15, /*reset=*/17
);

// ===================== ADS1115 =====================
Adafruit_ADS1115 ads;              // I2C addr 0x48 (ADDR→GND)
#define DIFF_SWAP 1                // 0: DIFF(0-1), 1: DIFF(1-0) by negating 0-1
#define ADS_GAIN  GAIN_ONE         // ±4.096 V FS (diff)
static inline float adsFSR_V() {
  switch (ADS_GAIN) {
    case GAIN_TWOTHIRDS: return 6.144f;
    case GAIN_ONE:       return 4.096f;
    case GAIN_TWO:       return 2.048f;
    case GAIN_FOUR:      return 1.024f;
    case GAIN_EIGHT:     return 0.512f;
    case GAIN_SIXTEEN:   return 0.256f;
    default:             return 4.096f;
  }
}
static inline float adsLSB_V() { return adsFSR_V() / 32768.0f; }

// ===================== Behavior / debug =====================
#define DEBUG_ADS        1
#define PROBE_PULSE      1
const unsigned long PULSE_SETTLE_MS = 900;
const unsigned long MOIST_SAMPLE_INTERVAL_MS = 1200;

// ===================== Your base curve (8 points) =====================
const int NPTS = 8;

const int16_t PT_COUNTS[NPTS] = {
  -25503,  // 0.0%
  -25500,  // 2.5%
  -25497,  // 5.0%
  -25493,  // 8.0%
  -25489,  // 9.0%
  -25478,  // 12.5%
  -25429,  // 14.5%
  -24815   // 17.0%
};

const float PT_PCT[NPTS] = {
   0.0f,  2.5f,  5.0f,  8.0f,  9.0f, 12.5f, 14.5f, 17.0f
};

static_assert(sizeof(PT_COUNTS)/sizeof(PT_COUNTS[0]) == NPTS, "PT_COUNTS size mismatch");
static_assert(sizeof(PT_PCT)/sizeof(PT_PCT[0]) == NPTS, "PT_PCT size mismatch");

// ===================== Static 2.5% anchor (edit here) =====================
// Set this to your *smoothed* counts when the MD912 says 2.5%.
// Example: -25300. Set to -25500 to keep base (Δ=0).
#define USE_STATIC_ANCHOR 1
const int16_t USER_C2P5 = -25500;   // <-- CHANGE THIS ONE LINE

// ===================== Anchor state =====================
int16_t  g_anchorOffset = 0;   // Δ counts added to every table entry
bool     g_anchorOn     = false;

int findPctIndex(float pct) {
  for (int i = 0; i < NPTS; ++i) if (fabsf(PT_PCT[i] - pct) < 1e-3f) return i;
  return -1;
}

void applyStaticAnchor() {
  #if USE_STATIC_ANCHOR
    int i2 = findPctIndex(2.5f);
    if (i2 >= 0) {
      int16_t baseC2p5 = PT_COUNTS[i2];
      g_anchorOffset = (int16_t)(USER_C2P5 - baseC2p5);
      g_anchorOn = true;

      Serial.println("[ANCH] Static anchor enabled");
      Serial.print("[ANCH] base @2.5% = "); Serial.println(baseC2p5);
      Serial.print("[ANCH] user @2.5% = "); Serial.println(USER_C2P5);
      Serial.print("[ANCH] Δ (counts) = "); Serial.println(g_anchorOffset);

      Serial.println("[ANCH] shifted table (counts):");
      for (int i = 0; i < NPTS; ++i) {
        int32_t c = (int32_t)PT_COUNTS[i] + (int32_t)g_anchorOffset;
        if (c >  32767) c =  32767;
        if (c < -32768) c = -32768;
        Serial.print("  "); Serial.print(PT_PCT[i], 1); Serial.print("% -> ");
        Serial.println((int16_t)c);
      }
    } else {
      Serial.println("[ANCH] ERROR: 2.5% not found in PT_PCT");
    }
  #else
    g_anchorOn = false;
    g_anchorOffset = 0;
    Serial.println("[ANCH] Static anchor disabled (Δ=0).");
  #endif
}

inline int16_t cntAtIdxAnchored(int idx) {
  return (int16_t)(PT_COUNTS[idx] + (g_anchorOn ? g_anchorOffset : 0));
}

// ===================== Mapping (piecewise-linear) =====================
int16_t countsForPercent_ANCHORED(float pct) {
  if (pct <= PT_PCT[0])      return cntAtIdxAnchored(0);
  if (pct >= PT_PCT[NPTS-1]) return cntAtIdxAnchored(NPTS-1);
  for (int i = 0; i < NPTS - 1; ++i) {
    if (pct >= PT_PCT[i] && pct <= PT_PCT[i+1]) {
      float t = (pct - PT_PCT[i]) / (PT_PCT[i+1] - PT_PCT[i]);
      float c0 = (float)cntAtIdxAnchored(i);
      float c1 = (float)cntAtIdxAnchored(i+1);
      int32_t c = (int32_t)lrintf((1.0f - t) * c0 + t * c1);
      if (c >  32767) c =  32767;
      if (c < -32768) c = -32768;
      return (int16_t)c;
    }
  }
  return cntAtIdxAnchored(0);
}

float percentForCounts_ANCHORED(int16_t cnt) {
  int16_t c0 = cntAtIdxAnchored(0);
  int16_t cN = cntAtIdxAnchored(NPTS-1);

  if (cnt <= c0) {
    float x0 = c0, y0 = PT_PCT[0];
    float x1 = cntAtIdxAnchored(1), y1 = PT_PCT[1];
    float m  = (y1 - y0) / (x1 - x0);
    return y0 + m * (cnt - x0);
  }
  if (cnt >= cN) {
    float x0 = cntAtIdxAnchored(NPTS-2), y0 = PT_PCT[NPTS-2];
    float x1 = cN,                        y1 = PT_PCT[NPTS-1];
    float m  = (y1 - y0) / (x1 - x0);
    return y1 + m * (cnt - x1);
  }
  for (int i = 0; i < NPTS - 1; ++i) {
    int16_t a = cntAtIdxAnchored(i);
    int16_t b = cntAtIdxAnchored(i+1);
    if (cnt >= a && cnt <= b) {
      float t = float(cnt - a) / float(b - a);
      return (1.0f - t) * PT_PCT[i] + t * PT_PCT[i+1];
    }
  }
  return PT_PCT[0];
}

// ===================== Smoothing: median + EMA =====================
#define MEDIAN_WIN 11
#define EMA_ALPHA  0.15f

int16_t medBuf[MEDIAN_WIN] = {0};
uint8_t medIdx = 0;
bool    medFilled = false;
float   emaCounts = NAN;

int16_t medianN() {
  int16_t tmp[MEDIAN_WIN];
  memcpy(tmp, medBuf, sizeof(tmp));
  for (int i = 1; i < MEDIAN_WIN; ++i) {
    int16_t v = tmp[i]; int j = i - 1;
    while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; --j; }
    tmp[j + 1] = v;
  }
  return tmp[MEDIAN_WIN / 2];
}

#define OVERSAMPLE_N 3
int16_t readDiffAvgSwap(uint8_t n, bool swap) {
  long sum = 0;
  for (uint8_t i = 0; i < n; ++i) {
    int16_t v = ads.readADC_Differential_0_1();  // library supports 0-1 and 2-3
    if (swap) v = -v; // emulate 1-0
    sum += v;
  }
  return (int16_t)((sum + (n/2)) / n);
}

const float CLAMP_DELTA_PCT = 0.20f;
float clampMoisture(float v, float prev, float maxDelta) {
  if (isnan(prev)) return v;
  float d = v - prev;
  if (d >  maxDelta) return prev + maxDelta;
  if (d < -maxDelta) return prev - maxDelta;
  return v;
}

// ===================== State =====================
float         lastMoisture   = NAN;
int16_t       lastSmoothed   = 0;
unsigned long lastMoistReadMs = 0;

const uint16_t OLED_REFRESH_MS = 500;
unsigned long lastOledMs = 0;

// ===================== OLED UI =====================
static inline void drawMoistureUI(float moistPct, int16_t smoothed) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(0, 8, "WOOD MOISTURE");

  char l1[28];
  if (!isnan(moistPct)) snprintf(l1, sizeof(l1), "Moisture: %5.2f%%", moistPct);
  else                  snprintf(l1, sizeof(l1), "Moisture:  --.--%%");
  u8g2.drawStr(0, 20, l1);

  float barTop = PT_PCT[NPTS-1];
  const int barX=0, barY=34, barW=128, barH=8;
  u8g2.drawFrame(barX, barY, barW, barH);
  if (!isnan(moistPct)) {
    float mc = moistPct; if (mc < 0) mc = 0;
    int fill = (int)(barW * (min(mc, barTop) / barTop) + 0.5f);
    if (fill > 0) u8g2.drawBox(barX+1, barY+1, max(0, fill-2), barH-2);
  }

  char l2[64];
  snprintf(l2, sizeof(l2), "SM:%d  Top:%4.1f%%  d:%d",
           smoothed, barTop, g_anchorOn ? g_anchorOffset : 0);
  u8g2.drawStr(0, 50, l2);

  u8g2.sendBuffer();
}

// ===================== Read & map one sample =====================
float readMoisturePctADS(int16_t &smoothedOut) {
  unsigned long now = millis();
  if (now - lastMoistReadMs < MOIST_SAMPLE_INTERVAL_MS) {
    smoothedOut = lastSmoothed;
    return lastMoisture;
  }
  lastMoistReadMs = now;

  if (PROBE_PULSE) {
    pinMode(SENSOR_PWR_PIN, OUTPUT);
    digitalWrite(SENSOR_PWR_PIN, HIGH);
    delay(PULSE_SETTLE_MS);
  }

  int16_t d01 = readDiffAvgSwap(OVERSAMPLE_N, DIFF_SWAP);

  if (PROBE_PULSE) {
    digitalWrite(SENSOR_PWR_PIN, LOW);
  }

  medBuf[medIdx++] = d01;
  if (medIdx >= MEDIAN_WIN) { medIdx = 0; medFilled = true; }
  int16_t med = medFilled ? medianN() : d01;

  if (isnan(emaCounts)) emaCounts = med;
  else                  emaCounts = EMA_ALPHA * med + (1.0f - EMA_ALPHA) * emaCounts;

  int smoothed = (int)lrintf(emaCounts);
  smoothedOut  = smoothed;
  lastSmoothed = smoothed;

  float pct = percentForCounts_ANCHORED(smoothed);
  pct = clampMoisture(pct, lastMoisture, CLAMP_DELTA_PCT);
  lastMoisture = pct;

#if DEBUG_ADS
  int16_t a0 = ads.readADC_SingleEnded(0);
  int16_t a1 = ads.readADC_SingleEnded(1);
  const float LSB = adsLSB_V();
  float v0 = a0 * LSB, v1 = a1 * LSB, vd = d01 * LSB;

  Serial.print("[ADS] A0:"); Serial.print(a0);  Serial.print(" ("); Serial.print(v0, 5); Serial.print(" V)  ");
  Serial.print("A1:");       Serial.print(a1);  Serial.print(" ("); Serial.print(v1, 5); Serial.print(" V)  ");
  Serial.print(DIFF_SWAP ? "DIFF(1-0):" : "DIFF(0-1):");
  Serial.print(d01); Serial.print(" ("); Serial.print(vd, 5); Serial.print(" V)  ");
  Serial.print("med:");      Serial.print(med);
  Serial.print("  smooth:"); Serial.print(smoothed);
  Serial.print("  Moisture: "); Serial.print(pct, 2); Serial.print("%");
  Serial.print("  [anchor "); Serial.print(g_anchorOn ? "ON, d=" : "OFF, d=");
  Serial.print(g_anchorOffset); Serial.println("]");
#endif

  return pct;
}

// ===================== Setup / Loop =====================
void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println();
  Serial.println("=== Wood Moisture: 8-point curve + static 2.5% anchor ===");

  pinMode(SENSOR_PWR_PIN, OUTPUT);
  digitalWrite(SENSOR_PWR_PIN, PROBE_PULSE ? LOW : HIGH);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  if (!ads.begin(0x48)) {
    Serial.println("[ERR] ADS1115 not found at 0x48. Check wiring.");
  } else {
    ads.setGain(ADS_GAIN);
    ads.setDataRate(RATE_ADS1115_16SPS);
    Serial.print("[OK] ADS1115 @ ±"); Serial.print(adsFSR_V(), 3);
    Serial.println(" V FS (diff), 16 SPS");
  }

  SPI.begin(/*SCLK=*/18, /*MISO=*/-1, /*MOSI=*/23, /*SS=*/-1);
  u8g2.begin();
  u8g2.setContrast(255);

  applyStaticAnchor();     // <-- compute Δ from USER_C2P5
  lastOledMs = 0;
}

void loop() {
  int16_t smoothedNow = 0;
  float moist = readMoisturePctADS(smoothedNow);

  unsigned long now = millis();
  if (now - lastOledMs >= OLED_REFRESH_MS) {
    lastOledMs = now;
    drawMoistureUI(moist, smoothedNow);
  }

  delay(1);
}
