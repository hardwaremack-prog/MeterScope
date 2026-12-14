// MeterScope - OLED pages and button menu (see ui_oled.h)
#include "board.h"
#include "ui_oled.h"
#include "rf.h"
#include "gnss.h"
#include "store.h"
#include "sys.h"
#include "update.h"
#include <U8g2lib.h>
#include <Wire.h>
#include <math.h>

static U8G2_SSD1306_128X64_NONAME_F_HW_I2C s_o(U8G2_R0, OLED_RST, OLED_SCL, OLED_SDA);
static bool s_present = false;

enum Page { P_SPECTRUM, P_WATERFALL, P_ZOOM, P_LISTEN, P_LINK, P_REPLY, P_BEACON, P_COUNT, P_SURVEY, P_GPS, P_STATUS, P_OFF, P_N };
static const char * const NAMES[P_N] = { "Spectrum", "Waterfall", "Zoom", "Listen", "Link Test", "Link Reply",
                                         "Beacon TX", "Packet Count", "Survey Mark", "GPS", "Status", "Radio Off" };
static const char * const HINTS[P_N] = { "902-928 MHz live", "band history", "fine span, narrow RBW", "one channel, bursts",
                                         "2-way RSSI / SNR / loss", "answer a Link Test", "test packets out",
                                         "hear test packets", "GPS-tag a reading", "position / sats", "Wi-Fi, battery, storage",
                                         "stop the radio" };
static int  s_page = P_SPECTRUM, s_sel = 0;
static bool s_inMenu = true;
static uint32_t s_toastUntil = 0; static char s_toast[32] = "";

static rf::Mode modeFor(int p)
{
  switch (p) {
    case P_SPECTRUM: case P_WATERFALL: return rf::Mode::Sweep;
    case P_ZOOM: return rf::Mode::Zoom;   case P_LISTEN: return rf::Mode::Listen;
    case P_LINK: return rf::Mode::Link;   case P_REPLY: return rf::Mode::Reply;
    case P_BEACON: return rf::Mode::Beacon; case P_COUNT: return rf::Mode::Count;
    case P_OFF: return rf::Mode::Off;
    default: return (rf::Mode)255;        // pages that don't change the radio
  }
}
static int pageFor(rf::Mode m)
{
  switch (m) {
    case rf::Mode::Sweep: return P_SPECTRUM; case rf::Mode::Zoom: return P_ZOOM; case rf::Mode::Listen: return P_LISTEN;
    case rf::Mode::Link: return P_LINK; case rf::Mode::Reply: return P_REPLY; case rf::Mode::Beacon: return P_BEACON;
    case rf::Mode::Count: return P_COUNT; default: return -1;
  }
}
static void toast(const char * s) { strlcpy(s_toast, s, sizeof(s_toast)); s_toastUntil = millis() + 1400; }

// ------------------------------------------------------------------ buttons
struct Btn { int pin; bool down = false; uint32_t at = 0; bool longDone = false; };
static Btn s_a, s_b;
enum Ev { E_NONE, E_SHORT, E_LONG };
static Ev poll(Btn & b)
{
  if (b.pin < 0) return E_NONE;
  bool d = digitalRead(b.pin) == LOW;
  uint32_t now = millis();
  if (d && !b.down) { b.down = true; b.at = now; b.longDone = false; }
  else if (d && b.down && !b.longDone && now - b.at >= 600) { b.longDone = true; return E_LONG; }
  else if (!d && b.down) { b.down = false; if (!b.longDone && now - b.at >= 30) return E_SHORT; }
  return E_NONE;
}

// ------------------------------------------------------------------ drawing helpers
static void header(const char * title)
{
  s_o.setFont(u8g2_font_5x8_tr);
  s_o.drawStr(0, 7, title);
  char r[24]; int x = 128;
  int b = batteryPct();
  if (b >= 0) { snprintf(r, sizeof(r), "%d%%", b); x -= s_o.getStrWidth(r); s_o.drawStr(x, 7, r); x -= 3; }
  GnssFix g = gnssGet();
  if (g.present) { x -= 7; if (g.fix) s_o.drawDisc(x + 3, 3, 3); else s_o.drawCircle(x + 3, 3, 3); x -= 3; }
  if (usbActive()) { x -= s_o.getStrWidth("USB") + 3; s_o.drawStr(x, 7, "USB"); }
  int c = wifiClients(); if (c > 0) { snprintf(r, sizeof(r), "W%d", c); x -= s_o.getStrWidth(r); s_o.drawStr(x, 7, r); }
  s_o.drawHLine(0, 9, 128);
}
static void footer(const char * s) { s_o.setFont(u8g2_font_4x6_tr); s_o.drawStr(0, 63, s); }

// spectrum-like plot of n values into the box (x0,y0,w,h), dB range lo..hi; holdv optional
static void plot(const float * v, const float * holdv, int n, int y0, int h, float lo, float hi)
{
  for (int x = 0; x < 128; ++x) {
    int a = x * n / 128, b = max(a + 1, (x + 1) * n / 128);
    float m = -200, mh = -200;
    for (int i = a; i < b && i < n; ++i) { m = fmaxf(m, v[i]); if (holdv) mh = fmaxf(mh, holdv[i]); }
    int y = y0 + h - 1 - (int)((m - lo) / (hi - lo) * (h - 1));
    y = constrain(y, y0, y0 + h - 1);
    s_o.drawVLine(x, y, y0 + h - y);
    if (holdv) { int yh = y0 + h - 1 - (int)((mh - lo) / (hi - lo) * (h - 1)); if (yh >= y0 && yh < y) s_o.drawPixel(x, yh); }
  }
}

static const uint8_t BAYER[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };

// ------------------------------------------------------------------ pages
static void drawSpectrum(bool zoom)
{
  static float v[rf::MAXPTS], hold[rf::MAXPTS]; int n; float nf, bp, f0, step, occ; int bpi; uint32_t sw;
  {
    std::lock_guard<std::mutex> lk(rf::gMx);
    n = rf::gSpec->n; memcpy(v, rf::gSpec->vavg, n * sizeof(float)); memcpy(hold, rf::gSpec->maxHold, n * sizeof(float));
    nf = rf::gSpec->noiseFloor; bp = rf::gSpec->bandPeak; bpi = rf::gSpec->bandPeakIdx; f0 = rf::gSpec->f0; step = rf::gSpec->step;
    occ = rf::gSpec->occupancy; sw = rf::gSpec->sweeps;
  }
  char t[40];
  if (zoom) snprintf(t, sizeof(t), "ZOOM %.2f+-%.1f", f0 + step * (n - 1) / 2, step * (n - 1) / 2);
  else snprintf(t, sizeof(t), "SPECTRUM");
  header(t);
  if (sw == 0) { s_o.drawStr(30, 36, "sweeping..."); return; }
  float lo = floorf((nf - 8) / 5) * 5, hi = fmaxf(lo + 40, ceilf((bp + 4) / 5) * 5);
  plot(v, hold, n, 11, 44, lo, hi);
  // band edge ticks: 905 / 915 / 925 on the full band
  if (!zoom) for (float f : { 905.0f, 915.0f, 925.0f }) { int x = (int)((f - f0) / (step * (n - 1)) * 127); s_o.drawPixel(x, 55); s_o.drawPixel(x, 56); }
  snprintf(t, sizeof(t), "NF%4.0f PK%4.0f@%.2f OC%2.0f%%", nf, bp, f0 + step * bpi, occ * 100);
  footer(t);
}

static void drawWaterfall()
{
  float nf; int n, head;
  static int8_t rows[44][rf::MAXPTS];
  {
    std::lock_guard<std::mutex> lk(rf::gMx);
    nf = rf::gSpec->noiseFloor; n = rf::gSpec->n; head = rf::gSpec->wfHead;
    for (int r = 0; r < 44; ++r) memcpy(rows[r], rf::gSpec->wf[(head - 1 - r + rf::WF_ROWS * 2) % rf::WF_ROWS], n);
  }
  header("WATERFALL");
  for (int r = 0; r < 44; ++r)
    for (int x = 0; x < 128; ++x) {
      int a = x * n / 128, b = max(a + 1, (x + 1) * n / 128); int m = -128;
      for (int i = a; i < b && i < n; ++i) m = max(m, (int)rows[r][i]);
      float lvl = (m - (nf + 2)) / 30.0f * 16;               // 0..16 over 30 dB above the floor
      if (lvl > BAYER[r & 3][x & 3]) s_o.drawPixel(x, 11 + r);
    }
  char t[40]; snprintf(t, sizeof(t), "newest at top   floor %.0f dBm", nf); footer(t);
}

static void drawListen()
{
  float tr[128]; float now, noise, mhz; uint32_t bursts, busy, start, gapN; double gapSum;
  {
    std::lock_guard<std::mutex> lk(rf::gMx);
    auto * L = rf::gListen;
    for (int i = 0; i < 128; ++i) tr[i] = L->trace[(L->traceHead - 128 + i + 400) % 400];
    now = L->now; noise = L->noise; mhz = L->mhz; bursts = L->bursts; busy = L->busyMs; start = L->startedAt; gapSum = L->gapSum; gapN = L->gapN;
  }
  char t[40]; snprintf(t, sizeof(t), "LISTEN %.3f", mhz); header(t);
  s_o.setFont(u8g2_font_logisoso16_tn);
  snprintf(t, sizeof(t), "%.0f", now); s_o.drawStr(0, 29, t);
  s_o.setFont(u8g2_font_5x8_tr); s_o.drawStr(s_o.getStrWidth(t) * 0 + 40, 29, "dBm");
  float mins = (millis() - start) / 60000.0f;
  snprintf(t, sizeof(t), "%.1f/min", mins > 0.01f ? bursts / mins : 0); s_o.drawStr(70, 18, t);
  snprintf(t, sizeof(t), "duty %.2f%%", millis() > start ? 100.0f * busy / (millis() - start) : 0); s_o.drawStr(70, 28, t);
  float lo = noise - 6, hi = fmaxf(noise + 40, lo + 30);
  for (int x = 0; x < 128; ++x) { int y = 54 - (int)((tr[x] - lo) / (hi - lo) * 22); y = constrain(y, 33, 54); s_o.drawVLine(x, y, 55 - y); }
  int ny = 54 - (int)((noise + rf::gSet.threshDb - lo) / (hi - lo) * 22);
  if (ny > 33 && ny < 54) for (int x = 0; x < 128; x += 3) s_o.drawPixel(x, ny);
  snprintf(t, sizeof(t), "floor %.0f  bursts %lu  gap %.1fs", noise, (unsigned long)bursts, gapN ? gapSum / gapN / 1000 : 0);
  footer(t);
}

static void bar(int y, float v, float lo, float hi)
{
  s_o.drawFrame(46, y - 6, 82, 7);
  int w = (int)((v - lo) / (hi - lo) * 78); w = constrain(w, 0, 78);
  s_o.drawBox(48, y - 4, w, 3);
}

static void drawLink(bool reply)
{
  rf::LinkStats L; { std::lock_guard<std::mutex> lk(rf::gMx); L = rf::gLink; }
  char t[48];
  float sens = rf::loraSensitivity(rf::gSet.loraSf, rf::gSet.loraBwKHz);
  if (reply) {
    snprintf(t, sizeof(t), "LINK REPLY %.1f SF%d", rf::gSet.loraMHz, rf::gSet.loraSf); header(t);
    s_o.setFont(u8g2_font_5x8_tr);
    if (!L.answered) { s_o.drawStr(0, 26, "waiting for a Link Test..."); snprintf(t, sizeof(t), "my id %04X", rf::myId()); s_o.drawStr(0, 40, t); return; }
    snprintf(t, sizeof(t), "answered %lu  from %04X", (unsigned long)L.answered, L.peerId); s_o.drawStr(0, 20, t);
    snprintf(t, sizeof(t), "heard %.0f dBm  SNR %.1f", L.lastPingRssi, L.lastPingSnr); s_o.drawStr(0, 32, t);
    snprintf(t, sizeof(t), "margin %.0f dB", L.lastPingRssi - sens); s_o.drawStr(0, 44, t);
    snprintf(t, sizeof(t), "last %lus ago", (unsigned long)((millis() - L.lastPingMs) / 1000)); footer(t);
    return;
  }
  snprintf(t, sizeof(t), "LINK %.1f SF%d %ddBm", rf::gSet.loraMHz, rf::gSet.loraSf, rf::gSet.txDbm); header(t);
  s_o.setFont(u8g2_font_5x8_tr);
  if (!L.sent) { s_o.drawStr(0, 30, "starting..."); return; }
  if (!L.replies) { snprintf(t, sizeof(t), "no reply yet (%lu sent)", (unsigned long)L.sent); s_o.drawStr(0, 26, t); s_o.drawStr(0, 40, "set the far unit to"); s_o.drawStr(0, 50, "Link Reply, same settings"); return; }
  snprintf(t, sizeof(t), "UP%4.0f", L.upRssi); s_o.drawStr(0, 19, t); bar(19, L.upRssi - sens, 0, 40);
  snprintf(t, sizeof(t), "DN%4.0f", L.dnRssi); s_o.drawStr(0, 29, t); bar(29, L.dnRssi - sens, 0, 40);
  snprintf(t, sizeof(t), "SNR up %.1f  dn %.1f dB", L.upSnr, L.dnSnr); s_o.drawStr(0, 40, t);
  float loss = 100.0f * (L.sent - L.replies) / L.sent;
  snprintf(t, sizeof(t), "loss %.1f%%  rtt %u ms", loss, L.rtt); s_o.drawStr(0, 50, t);
  snprintf(t, sizeof(t), "margin up %.0f dn %.0f dB  peer %04X", L.upRssi - sens, L.dnRssi - sens, L.peerId); footer(t);
}

static void drawCount(bool beacon)
{
  rf::CountStats C; { std::lock_guard<std::mutex> lk(rf::gMx); C = rf::gCount; }
  char t[48];
  if (beacon) {
    snprintf(t, sizeof(t), "BEACON %ddBm SF%d", rf::gSet.txDbm, rf::gSet.loraSf); header(t);
    s_o.setFont(u8g2_font_logisoso16_tn); snprintf(t, sizeof(t), "%lu", (unsigned long)C.sent); s_o.drawStr(0, 34, t);
    s_o.setFont(u8g2_font_5x8_tr); s_o.drawStr(70, 26, "packets out");
    snprintf(t, sizeof(t), "on %.3f MHz", C.txMHz); s_o.drawStr(0, 48, t);
    static const char * const pat[] = { "fixed", "hop", "step up", "up+down" };
    snprintf(t, sizeof(t), "pattern %s  id %04X", pat[constrain(rf::gSet.beaconPattern, 0, 3)], rf::myId()); footer(t);
    return;
  }
  snprintf(t, sizeof(t), "COUNT %.1f SF%d", rf::gSet.loraMHz, rf::gSet.loraSf); header(t);
  s_o.setFont(u8g2_font_5x8_tr);
  if (!C.heard) { s_o.drawStr(0, 30, "listening for test"); s_o.drawStr(0, 40, "packets (Beacon TX /"); s_o.drawStr(0, 50, "TidyOS Test Signal)"); return; }
  uint32_t tot = C.heard + C.lost;
  snprintf(t, sizeof(t), "heard %lu  lost %lu", (unsigned long)C.heard, (unsigned long)C.lost); s_o.drawStr(0, 20, t);
  snprintf(t, sizeof(t), "loss %.1f%%  from %04X", tot ? 100.0f * C.lost / tot : 0, C.from); s_o.drawStr(0, 30, t);
  snprintf(t, sizeof(t), "RSSI %.0f (%.0f..%.0f)", C.rssi, C.rssiMin, C.rssiMax); s_o.drawStr(0, 40, t);
  snprintf(t, sizeof(t), "SNR %.1f dB", C.snr); s_o.drawStr(0, 50, t);
  snprintf(t, sizeof(t), "last %lus ago", (unsigned long)((millis() - C.lastHeardMs) / 1000)); footer(t);
}

static void drawSurvey()
{
  header("SURVEY");
  s_o.setFont(u8g2_font_5x8_tr);
  char t[48]; const auto & P = surveyPoints();
  snprintf(t, sizeof(t), "%u points logged", (unsigned)P.size()); s_o.drawStr(0, 20, t);
  GnssFix g = gnssGet();
  if (g.fix) snprintf(t, sizeof(t), "GPS %.5f %.5f", g.lat, g.lon); else snprintf(t, sizeof(t), g.present ? "GPS: no fix yet" : "no GPS fitted");
  s_o.drawStr(0, 30, t);
  if (!P.empty()) {
    const auto & p = P.back();
    snprintf(t, sizeof(t), "#%lu %s", (unsigned long)p.n, p.mode); s_o.drawStr(0, 42, t);
    if (!isnan(p.noise)) { snprintf(t, sizeof(t), "NF %.0f  PK %.0f", p.noise, p.peak); s_o.drawStr(0, 52, t); }
  }
  footer(gDev.autoLogSec ? "press: mark   (auto-log on)" : "press: mark a reading here");
}

static void drawGps()
{
  header("GPS");
  s_o.setFont(u8g2_font_5x8_tr);
  GnssFix g = gnssGet(); char t[48];
  if (!g.present) { s_o.drawStr(0, 30, "no GPS module found"); return; }
  snprintf(t, sizeof(t), "%s  sats %d/%d", g.fix ? "FIX" : "searching", g.sats, g.satsInView); s_o.drawStr(0, 20, t);
  snprintf(t, sizeof(t), "lat %.6f", g.lat); s_o.drawStr(0, 31, t);
  snprintf(t, sizeof(t), "lon %.6f", g.lon); s_o.drawStr(0, 41, t);
  snprintf(t, sizeof(t), "hdop %.1f  alt %.0f m", g.hdop, g.altM); s_o.drawStr(0, 51, t);
  snprintf(t, sizeof(t), "%.0f km/h", g.speedKmh); footer(t);
}

static void drawStatus()
{
  header("STATUS");
  s_o.setFont(u8g2_font_5x8_tr); char t[48];
  snprintf(t, sizeof(t), "%s", apName().c_str()); s_o.drawStr(0, 19, t);
  snprintf(t, sizeof(t), "pass %s", gDev.apPass.c_str()); s_o.drawStr(0, 28, t);
  snprintf(t, sizeof(t), "http://%s", ipText().c_str()); s_o.drawStr(0, 37, t);
  int b = batteryPct();
  if (b >= 0) snprintf(t, sizeof(t), "batt %d%% %.2fV  %s", b, batteryV(), sdMounted() ? "SD" : "");
  else snprintf(t, sizeof(t), "USB power  %s", sdMounted() ? "SD card" : "");
  s_o.drawStr(0, 46, t);
  snprintf(t, sizeof(t), "flash %lluk free", flashFree() / 1024); s_o.drawStr(0, 55, t);
  footer(MS_NAME " " MS_VERSION " " MS_BOARD);
}

static void drawMenu()
{
  s_o.setFont(u8g2_font_5x8_tr);
  s_o.drawStr(0, 7, MS_NAME);
  char r[24]; snprintf(r, sizeof(r), "radio:%s", rf::modeName(rf::mode())); s_o.drawStr(128 - s_o.getStrWidth(r), 7, r);
  s_o.drawHLine(0, 9, 128);
  int top = constrain(s_sel - 2, 0, P_N - 4);
  for (int i = 0; i < 4; ++i) {
    int it = top + i, y = 20 + i * 11;
    if (it == s_sel) { s_o.drawBox(0, y - 9, 128, 11); s_o.setDrawColor(0); }
    s_o.setFont(u8g2_font_6x10_tr); s_o.drawStr(3, y, NAMES[it]);
    s_o.setDrawColor(1);
  }
  s_o.setFont(u8g2_font_4x6_tr); s_o.drawStr(0, 63, HINTS[s_sel]);
  // scroll bar
  int h = 44 * 4 / P_N; s_o.drawBox(126, 11 + (44 - h) * s_sel / (P_N - 1), 2, h);
}

// ------------------------------------------------------------------ actions
static void openPage(int p)
{
  s_page = p; s_inMenu = false;
  rf::Mode m = modeFor(p);
  if ((int)m != 255 && rf::mode() != m) rf::setMode(m);
}
static void action()
{
  switch (s_page) {
    case P_SPECTRUM: case P_WATERFALL: rf::resetStats(); toast("holds reset"); break;
    case P_ZOOM: {
      float f; { std::lock_guard<std::mutex> lk(rf::gMx); int b = 0; for (int i = 1; i < rf::gSpec->n; ++i) if (rf::gSpec->vavg[i] > rf::gSpec->vavg[b]) b = i; f = rf::gSpec->f0 + rf::gSpec->step * b; }
      rf::gSet.zoomCenter = f; rf::saveSettings(); rf::restart(); toast("centered on peak"); break;
    }
    case P_LISTEN:
      if (gLastSweepPeakMHz > 900) { rf::gSet.listenMHz = gLastSweepPeakMHz; rf::saveSettings(); rf::restart(); toast("on strongest signal"); }
      else { rf::resetStats(); toast("counts reset"); }
      break;
    case P_LINK: case P_COUNT: rf::resetStats(); toast("counts reset"); break;
    case P_SURVEY: { char t[32]; snprintf(t, sizeof(t), "point #%lu logged", (unsigned long)surveyMark("button", "")); toast(t); break; }
    default: break;
  }
}

void uiBegin()
{
#ifdef PIN_VEXT
  pinMode(PIN_VEXT, OUTPUT); digitalWrite(PIN_VEXT, LOW); delay(50);
#endif
  s_a.pin = PIN_BTN_A; s_b.pin = PIN_BTN_B;
  if (s_a.pin >= 0) pinMode(s_a.pin, INPUT_PULLUP);
  if (s_b.pin >= 0) pinMode(s_b.pin, INPUT_PULLUP);
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.beginTransmission(0x3C); s_present = Wire.endTransmission() == 0;
  if (!s_present) return;
  s_o.begin(); s_o.setContrast(gDev.oledContrast);
  s_o.clearBuffer();
  // the logo: a meter dial with a spectrum peak inside
  s_o.drawCircle(19, 33, 17); s_o.drawCircle(19, 33, 16);
  static const uint8_t px[] = { 6, 11, 13, 15, 18, 21, 24, 27, 29, 32 }, py[] = { 39, 39, 36, 39, 39, 21, 39, 39, 34, 39 };
  for (int i = 0; i < 9; ++i) { s_o.drawLine(px[i], py[i], px[i + 1], py[i + 1]); s_o.drawLine(px[i], py[i] - 1, px[i + 1], py[i + 1] - 1); }
  s_o.drawDisc(19, 19, 2); s_o.drawLine(15, 6, 19, 3); s_o.drawLine(19, 3, 23, 6);
  s_o.setFont(u8g2_font_helvB12_tr); s_o.drawStr(42, 30, "Meter");
  s_o.drawStr(42, 46, "Scope");
  s_o.setFont(u8g2_font_5x8_tr); s_o.drawStr(42, 60, "v" MS_VERSION);
  s_o.sendBuffer();
}

void uiLoop()
{
  Ev a = poll(s_a), b = poll(s_b);
  if (gUiPageReq >= 0) { int p = gUiPageReq; gUiPageReq = -1; if (p < P_N) { s_page = p; s_inMenu = false; } }
  // the web changed the radio's job: follow it
  if (!s_inMenu) {
    int want = pageFor(rf::mode());
    int cur = pageFor(modeFor(s_page));
    if (want >= 0 && (cur >= 0 || s_page == P_OFF) && cur != want && !(s_page == P_WATERFALL && want == P_SPECTRUM)) s_page = want;
  }
  if (s_inMenu) {
    if (a == E_SHORT) s_sel = (s_sel + 1) % P_N;
    if (a == E_LONG || b == E_SHORT) openPage(s_sel);
    if (b == E_LONG) s_sel = (s_sel + P_N - 1) % P_N;
  } else {
    if (a == E_SHORT || b == E_SHORT) action();
    if (a == E_LONG || b == E_LONG) { s_inMenu = true; s_sel = s_page; }
  }
  if (!s_present) return;
  static uint32_t last = 0; if (millis() - last < 66) return; last = millis();
  s_o.clearBuffer();
  if (gUpd.busy || gUpd.done || gUpd.failed) {
    header("FIRMWARE UPDATE"); s_o.setFont(u8g2_font_5x8_tr); s_o.drawStr(0, 26, gUpd.msg);
    s_o.drawFrame(0, 36, 128, 10); if (gUpd.pct > 0) s_o.drawBox(2, 38, gUpd.pct * 124 / 100, 6);
    char t[16]; snprintf(t, sizeof(t), "%d%%", gUpd.pct < 0 ? 0 : gUpd.pct); s_o.drawStr(56, 58, t);
    s_o.sendBuffer(); return;
  }
  if (s_inMenu) drawMenu();
  else switch (s_page) {
    case P_SPECTRUM: drawSpectrum(false); break;  case P_WATERFALL: drawWaterfall(); break;
    case P_ZOOM: drawSpectrum(true); break;       case P_LISTEN: drawListen(); break;
    case P_LINK: drawLink(false); break;          case P_REPLY: drawLink(true); break;
    case P_BEACON: drawCount(true); break;        case P_COUNT: drawCount(false); break;
    case P_SURVEY: drawSurvey(); break;           case P_GPS: drawGps(); break;
    case P_STATUS: drawStatus(); break;
    default: header("RADIO OFF"); s_o.drawStr(0, 34, "the radio is idle"); footer("long press: menu"); break;
  }
  if (millis() < s_toastUntil) {
    s_o.setFont(u8g2_font_5x8_tr); int w = s_o.getStrWidth(s_toast) + 8;
    s_o.setDrawColor(0); s_o.drawBox((128 - w) / 2, 26, w, 13); s_o.setDrawColor(1);
    s_o.drawFrame((128 - w) / 2, 26, w, 13); s_o.drawStr((128 - w) / 2 + 4, 35, s_toast);
  }
  s_o.sendBuffer();
}
