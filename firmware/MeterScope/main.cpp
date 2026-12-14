// MeterScope - 900 MHz field instrument for smart meter field techs and engineers
// Heltec V4 / Seeed XIAO ESP32S3 + Wio-SX1262. Inspired by The Shelf and TidyOS Pro.
#include "board.h"
#include "rf.h"
#include "gnss.h"
#include "store.h"
#include "ui_oled.h"
#include "web.h"
#include "sys.h"
#include "update.h"
#include <WiFi.h>
#include <esp_wifi.h>

volatile uint32_t gWebHits = 0;
volatile uint32_t gUsbLastMs = 0;
volatile float gLastSweepPeakMHz = 0;
volatile int gUiPageReq = -1;

// ---- battery: VBAT on GPIO 1 through a 390k / 100k divider, switched by ADC_CTRL (as TidyOS Pro / The Shelf)
static volatile int s_bat = -1; static float s_batV = -1;
int batteryPct() { return s_bat; }
float batteryV() { return s_batV; }
void batteryRead()
{
#ifdef PIN_VBAT
  uint32_t mv = 0;
  pinMode(PIN_ADC_CTRL, OUTPUT); digitalWrite(PIN_ADC_CTRL, HIGH); delay(5);
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(PIN_VBAT);
  digitalWrite(PIN_ADC_CTRL, LOW);
  float v = (mv / 8.0f) * 4.9f * 1.045f / 1000.0f;
  s_batV = (s_batV < 0 || fabsf(v - s_batV) > 0.5f) ? v : s_batV * 0.7f + v * 0.3f;
  int pct = -1;
  if (s_batV >= 2.8f && s_batV <= 4.45f) {
    static const float V[] = { 4.20f, 4.10f, 4.00f, 3.90f, 3.80f, 3.70f, 3.60f, 3.50f, 3.40f, 3.30f };
    static const int P[] = { 100, 90, 80, 65, 50, 35, 20, 10, 5, 0 };
    pct = 0;
    for (int i = 0; i < 10; ++i) if (s_batV >= V[i]) { pct = i == 0 ? 100 : P[i] + (int)((s_batV - V[i]) / (V[i - 1] - V[i]) * (P[i - 1] - P[i])); break; }
  }
  s_bat = pct;
#endif
}

String apName()
{
  if (gDev.apSsid.length()) return gDev.apSsid;
  char b[24]; snprintf(b, sizeof(b), "MeterScope-%04X", rf::myId()); return b;
}
String ipText() { return WiFi.softAPIP().toString(); }
int wifiClients() { return WiFi.softAPgetStationNum(); }

void setup()
{
  Serial.begin(115200);
  delay(200);
  Serial.println("\n[MeterScope] " MS_VERSION " on " MS_BOARD);
  devLoad();
  uiBegin();
  storageBegin();
  if (!rf::begin()) Serial.printf("[MeterScope] radio: %s\n", rf::lastError());
  webBegin();
  Serial.printf("[MeterScope] Wi-Fi \"%s\"  http://%s\n", apName().c_str(), ipText().c_str());
  if (gnssBegin()) Serial.println("[MeterScope] GPS found");
  batteryRead();
  rf::setMode(rf::Mode::Sweep);           // start on the spectrum
}

void loop()
{
  webLoop();
  uiLoop();
  updLoop();
  static uint32_t tBat = 0, tLog = 0, tLed = 0;
  uint32_t now = millis();
  if (now - tBat > 10000) { tBat = now; batteryRead(); }
  // remember the strongest signal of the full-band sweep (Listen's "go to the strongest")
  if (rf::mode() == rf::Mode::Sweep) {
    std::lock_guard<std::mutex> lk(rf::gMx);
    if (rf::gSpec->sweeps > 2) gLastSweepPeakMHz = rf::gSpec->f0 + rf::gSpec->step * rf::gSpec->bandPeakIdx;
  }
  if (gDev.autoLogSec > 0 && now - tLog >= (uint32_t)gDev.autoLogSec * 1000) { tLog = now; surveyMark("auto", ""); }
#if PIN_LED >= 0
  // status light: slow blink sweeping, fast blink transmitting, solid with a link reply
  if (gDev.ledOn && now - tLed > 50) {
    tLed = now; pinMode(PIN_LED, OUTPUT);
    rf::Mode m = rf::mode(); bool on = false;
    if (m == rf::Mode::Link || m == rf::Mode::Beacon) on = (now / 150) % 4 == 0;
    else if (m == rf::Mode::Off) on = false;
    else on = (now / 1000) % 3 == 0 && (now % 1000) < 60;
    digitalWrite(PIN_LED, on);
  }
#endif
  delay(2);
}
