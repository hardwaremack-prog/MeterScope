// MeterScope - 900 MHz engine (see rf.h)
#include "board.h"
#include "rf.h"
#include <SPI.h>
#include <RadioLib.h>
#include <Preferences.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <math.h>
#include <algorithm>
#include <new>

namespace rf {

Settings   gSet;
Spectrum * gSpec = nullptr;
Listen   * gListen = nullptr;
LinkStats  gLink;
CountStats gCount;
std::mutex gMx;

static SPIClass s_spi(HSPI);
static SX1262 * s_radio = nullptr;
static volatile Mode s_mode = Mode::Off, s_want = Mode::Off;
static volatile uint32_t s_gen = 1;        // bumps on restart(): the running job ends and starts again
static volatile bool s_reset = false;
static bool s_ok = false;
static bool s_lora = false;
static char s_err[80] = "";

const char * lastError() { return s_err; }
bool ok() { return s_ok; }
Mode mode() { return s_mode; }
uint16_t myId() { return (uint16_t)(ESP.getEfuseMac() >> 32) ^ (uint16_t)(ESP.getEfuseMac() >> 16); }

const char * modeName(Mode m)
{
  switch (m) {
    case Mode::Sweep: return "sweep"; case Mode::Zoom: return "zoom"; case Mode::Listen: return "listen";
    case Mode::Link: return "link";   case Mode::Reply: return "reply"; case Mode::Beacon: return "beacon";
    case Mode::Count: return "count"; default: return "off";
  }
}

// ------------------------------------------------------------------ maths
float loraSnrLimit(int sf) { static const float t[] = { -7.5f, -10, -12.5f, -15, -17.5f, -20 }; return t[constrain(sf, 7, 12) - 7]; }
float loraSensitivity(int sf, int bwKHz) { return -174.0f + 10.0f * log10f(bwKHz * 1000.0f) + 6.0f + loraSnrLimit(sf); }
uint32_t loraAirtimeMs(int sf, int bwKHz, int bytes)
{
  double ts = pow(2.0, sf) / (bwKHz * 1000.0);
  int de = (sf >= 11 && bwKHz == 125) ? 1 : 0;
  double n = 8 + fmax(ceil((8.0 * bytes - 4.0 * sf + 28 + 16) / (4.0 * (sf - 2 * de))) * 5, 0);
  return (uint32_t)(((8 + 4.25) + n) * ts * 1000.0 + 0.5);
}
float powerDensity(float dbm, float gDbi, float fMHz)
{
  double lambdaCm = 29979.2458 / fMHz;
  double ae = pow(10.0, gDbi / 10.0) * lambdaCm * lambdaCm / (4.0 * M_PI);
  return (float)(pow(10.0, dbm / 10.0) / ae);
}

// ------------------------------------------------------------------ settings
void loadSettings()
{
  Preferences p; if (!p.begin("ms-rf", true)) return;
  gSet.calOffsetDb = p.getFloat("cal", gSet.calOffsetDb);
  gSet.attenDb     = p.getFloat("att", gSet.attenDb);
  gSet.cableLossDb = p.getFloat("cab", gSet.cableLossDb);
  gSet.antGainDbi  = p.getFloat("ant", gSet.antGainDbi);
  gSet.threshDb    = p.getFloat("thr", gSet.threshDb);
  gSet.dwellUs     = p.getInt("dwell", gSet.dwellUs);
  gSet.avgSweeps   = p.getInt("avg", gSet.avgSweeps);
  gSet.zoomCenter  = p.getFloat("zc", gSet.zoomCenter);
  gSet.zoomSpan    = p.getFloat("zs", gSet.zoomSpan);
  gSet.zoomStepKHz = p.getInt("zst", gSet.zoomStepKHz);
  gSet.listenMHz   = p.getFloat("lf", gSet.listenMHz);
  gSet.listenBwKHz = p.getInt("lbw", gSet.listenBwKHz);
  gSet.loraMHz     = p.getFloat("rf", gSet.loraMHz);
  gSet.loraBwKHz   = p.getInt("rbw", gSet.loraBwKHz);
  gSet.loraSf      = p.getInt("sf", gSet.loraSf);
  gSet.txDbm       = p.getInt("tx", gSet.txDbm);
  gSet.pingMs      = p.getInt("ping", gSet.pingMs);
  gSet.beaconPattern = p.getInt("pat", gSet.beaconPattern);
  p.end();
}
void saveSettings()
{
  Preferences p; if (!p.begin("ms-rf", false)) return;
  p.putFloat("cal", gSet.calOffsetDb); p.putFloat("att", gSet.attenDb); p.putFloat("cab", gSet.cableLossDb);
  p.putFloat("ant", gSet.antGainDbi);  p.putFloat("thr", gSet.threshDb); p.putInt("dwell", gSet.dwellUs);
  p.putInt("avg", gSet.avgSweeps);     p.putFloat("zc", gSet.zoomCenter); p.putFloat("zs", gSet.zoomSpan);
  p.putInt("zst", gSet.zoomStepKHz);   p.putFloat("lf", gSet.listenMHz); p.putInt("lbw", gSet.listenBwKHz);
  p.putFloat("rf", gSet.loraMHz);      p.putInt("rbw", gSet.loraBwKHz);  p.putInt("sf", gSet.loraSf);
  p.putInt("tx", gSet.txDbm);          p.putInt("ping", gSet.pingMs);    p.putInt("pat", gSet.beaconPattern);
  p.end();
}

// ------------------------------------------------------------------ front end
static void femRx(bool on)
{
#ifdef HAS_FEM
  pinMode(FEM_POWER, OUTPUT); pinMode(FEM_EN, OUTPUT); pinMode(FEM_CPS, OUTPUT); pinMode(FEM_CTX, OUTPUT);
  digitalWrite(FEM_POWER, on ? HIGH : LOW); digitalWrite(FEM_EN, on ? HIGH : LOW);
  digitalWrite(FEM_CPS, LOW); digitalWrite(FEM_CTX, LOW);
#else
  (void)on;
#endif
}
static inline void femTx(bool tx)
{
#ifdef HAS_FEM
  digitalWrite(FEM_CPS, tx ? HIGH : LOW); digitalWrite(FEM_CTX, tx ? HIGH : LOW);
#else
  (void)tx;
#endif
}
static int chipDbm(int outDbm) { int c = outDbm - FEM_GAIN_DB; return c < -9 ? -9 : c > 22 ? 22 : c; }

// the SX126x's FSK receiver bandwidths (double-sided), kHz
static const float RXBW[] = { 4.8f, 5.8f, 7.3f, 9.7f, 11.7f, 14.6f, 19.5f, 23.4f, 29.3f, 39.0f, 46.9f, 58.6f, 78.2f,
                              93.8f, 117.3f, 156.2f, 187.2f, 234.3f, 312.0f, 373.6f, 467.0f };
static float nearestRxBw(float want) { float b = RXBW[0]; for (float x : RXBW) if (x <= want * 1.05f) b = x; return b; }

static bool toFSK(float rxBw)
{
  s_radio->standby();
  int st = s_radio->beginFSK(915.0, 50.0, 25.0, rxBw, 0, 16, 1.8);
  if (st != RADIOLIB_ERR_NONE) { snprintf(s_err, sizeof(s_err), "FSK receiver didn't start (RadioLib %d)", st); return false; }
  s_radio->setDio2AsRfSwitch(true);
  s_radio->setRxBoostedGainMode(true);
  s_radio->calibrateImage(915.0);          // covers the whole 902-928 MHz band
  s_lora = false;
  return true;
}
static bool toLoRa(float mhz, int bw, int sf, int dbm)
{
  s_radio->standby();
  int st = s_radio->begin(mhz, (float)bw, sf, 5, 0x2B, chipDbm(dbm), 8, 1.8);   // sync 0x2B, preamble 8: TidyOS Pro Test Signal compatible
  if (st != RADIOLIB_ERR_NONE) { snprintf(s_err, sizeof(s_err), "LoRa didn't start (RadioLib %d)", st); return false; }
  s_radio->setDio2AsRfSwitch(true);
  s_radio->setCRC(2);
  s_radio->setCurrentLimit(140);
  s_radio->setRxBoostedGainMode(true);
  s_lora = true;
  return true;
}
static inline bool tune(float mhz)
{
  s_radio->standby();
  if (s_radio->setFrequency(mhz, true) != RADIOLIB_ERR_NONE) return false;   // image calibrated once for 902-928 in toFSK()
  return s_radio->startReceive() == RADIOLIB_ERR_NONE;
}
static inline float rssiNow() { return s_radio->getRSSI(false); }

// ------------------------------------------------------------------ stats
static void clearSpectrum(int n, float f0, float step, float rbw)
{
  gSpec->n = n; gSpec->f0 = f0; gSpec->step = step; gSpec->rbwKHz = rbw;
  for (int i = 0; i < MAXPTS; ++i) {
    gSpec->cur[i] = gSpec->vavg[i] = gSpec->peak[i] = gSpec->maxHold[i] = -140;
    gSpec->minHold[i] = 0; gSpec->busy[i] = gSpec->samples[i] = 0;
  }
  memset(gSpec->wf, -128, sizeof(gSpec->wf));
  gSpec->wfHead = 0; gSpec->sweeps = 0; gSpec->resetAt = millis(); gSpec->seq++;
}
static void clearListen()
{
  float f = gListen->mhz;
  *gListen = Listen(); gListen->mhz = f; gListen->startedAt = millis();
  for (auto & t : gListen->trace) t = -140;
}
void resetStats() { s_reset = true; }
void restart() { s_gen++; }

// ------------------------------------------------------------------ Sweep / Zoom
// One pass over n points. Returns false if the job changed part way.
static bool sweepOnce(uint32_t gen, int n, float f0, float step)
{
  static float cur[MAXPTS], pk[MAXPTS]; static uint16_t busyN[MAXPTS], nS[MAXPTS];
  uint32_t t0 = millis();
  float thr = gSpec->noiseFloor + gSet.threshDb;
  bool over = false;
  int each = max(2, gSet.dwellUs / 250);
  int settle = max(250, (int)(4000.0f / gSpec->rbwKHz));     // narrower filters settle slower
  for (int i = 0; i < n; ++i) {
    if (s_gen != gen) return false;
    tune(f0 + step * i);
    delayMicroseconds(settle);
    double lin = 0; float m = -200; int b = 0;
    for (int k = 0; k < each; ++k) {
      float raw = rssiNow();
      if (raw > -30) over = true;
      float v = corrected(raw);
      lin += pow(10.0, v / 10.0);
      if (v > m) m = v;
      if (v > thr) ++b;
      delayMicroseconds(200);
    }
    cur[i] = 10.0f * log10f((float)(lin / each)); pk[i] = m; busyN[i] = b; nS[i] = each;
    if ((i & 15) == 15) vTaskDelay(1);
  }
  float srt[MAXPTS]; memcpy(srt, cur, sizeof(float) * n); std::sort(srt, srt + n);
  int q = max(1, n / 4); double nf = 0; for (int i = 0; i < q; ++i) nf += srt[i]; nf /= q;

  std::lock_guard<std::mutex> lk(gMx);
  float a = 1.0f / max(1, gSet.avgSweeps);
  uint32_t busyAll = 0, allN = 0; float bp = -200; int bpi = 0;
  for (int i = 0; i < n; ++i) {
    gSpec->cur[i] = cur[i];
    gSpec->vavg[i] = gSpec->sweeps == 0 ? cur[i] : gSpec->vavg[i] * (1 - a) + cur[i] * a;
    gSpec->peak[i] = pk[i];
    if (pk[i] > gSpec->maxHold[i]) gSpec->maxHold[i] = pk[i];
    if (gSpec->sweeps == 0 || cur[i] < gSpec->minHold[i]) gSpec->minHold[i] = cur[i];
    gSpec->busy[i] += busyN[i]; gSpec->samples[i] += nS[i];
    busyAll += busyN[i]; allN += nS[i];
    if (pk[i] > bp) { bp = pk[i]; bpi = i; }
    gSpec->wf[gSpec->wfHead][i] = (int8_t)fmaxf(-127, fminf(0, cur[i]));
  }
  gSpec->wfHead = (gSpec->wfHead + 1) % WF_ROWS; gSpec->wfSeq++;
  if (gSpec->sweeps >= 2) {                     // signals heard: runs of neighbouring points over the threshold
    time_t et = time(nullptr); uint32_t ep = et > 1600000000 ? (uint32_t)et : 0;
    for (int i = 0; i < n; ) {
      if (pk[i] <= thr) { ++i; continue; }
      int best = i, s = i;
      while (i < n && pk[i] > thr) { if (pk[i] > pk[best]) best = i; ++i; }
      Hit & h = gSpec->hits[gSpec->hitSeq % HIT_RING];
      h.atMs = millis(); h.epoch = ep; h.mhz = f0 + step * best; h.width = (uint8_t)min(255, i - s);
      h.peakDbm = (int8_t)fmaxf(-127, fminf(127, pk[best])); h.noiseDbm = (int8_t)fmaxf(-127, fminf(127, gSpec->noiseFloor));
      gSpec->hitSeq++;
    }
  }
  gSpec->noiseFloor = (float)nf; gSpec->bandPeak = bp; gSpec->bandPeakIdx = bpi;
  gSpec->occupancy = allN ? (float)busyAll / allN : 0;
  gSpec->overload = over; gSpec->sweeps++; gSpec->sweepMs = millis() - t0; gSpec->seq++;
  return true;
}

static void runSweep(bool zoom)
{
  uint32_t gen = s_gen;
  int n; float f0, step, rbw;
  if (!zoom) { n = NCH; f0 = F0; step = STEP; rbw = 234.3f; }
  else {
    step = constrain(gSet.zoomStepKHz, 10, 200) / 1000.0f;
    float span = constrain(gSet.zoomSpan, 0.2f, 6.0f);
    n = min(MAXPTS, (int)(span / step) + 1);
    f0 = constrain(gSet.zoomCenter - step * (n - 1) / 2, 900.0f, 930.0f - step * (n - 1));
    rbw = nearestRxBw(step * 1000.0f * 1.17f);
  }
  if (!toFSK(rbw)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); clearSpectrum(n, f0, step, rbw); gSpec->noiseFloor = -110; }
  while (s_gen == gen && (s_want == Mode::Sweep || s_want == Mode::Zoom)) {
    if (s_reset) { std::lock_guard<std::mutex> lk(gMx); clearSpectrum(n, f0, step, rbw); s_reset = false; }
    if (!sweepOnce(gen, n, f0, step)) break;
  }
}

// ------------------------------------------------------------------ Listen
static void runListen()
{
  uint32_t gen = s_gen;
  float rbw = nearestRxBw((float)gSet.listenBwKHz);
  if (!toFSK(rbw)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); gListen->mhz = gSet.listenMHz; clearListen(); }
  tune(gSet.listenMHz);
  delayMicroseconds(400);
  float noise = -115;
  for (int i = 0; i < 40; ++i) { noise = fminf(noise, corrected(rssiNow())); delayMicroseconds(500); }
  bool in = false; uint32_t bStart = 0, lastHigh = 0; float bPeak = -200;
  uint32_t winStart = millis(), yieldAt = millis(); float winMax = -200;
  while (s_gen == gen && s_want == Mode::Listen) {
    if (s_reset) { std::lock_guard<std::mutex> lk(gMx); clearListen(); s_reset = false; }
    float v = corrected(rssiNow());
    uint32_t now = millis();
    float thr = noise + gSet.threshDb;
    if (v > thr) {
      if (!in) { in = true; bStart = now; bPeak = v; }
      lastHigh = now; if (v > bPeak) bPeak = v;
    } else {
      noise = noise * 0.995f + v * 0.005f;
      if (in && now - lastHigh > 3) {
        in = false;
        uint32_t len = lastHigh - bStart + 1;
        std::lock_guard<std::mutex> lk(gMx);
        if (gListen->bursts) {
          uint32_t gap = bStart - gListen->lastBurstAt;
          gListen->gapSum += gap; gListen->gapN++;
          if (gap < gListen->gapMin) gListen->gapMin = gap;
          if (gap > gListen->gapMax) gListen->gapMax = gap;
        }
        gListen->lastBurstAt = bStart;
        gListen->bursts++; gListen->busyMs += len;
        static const uint16_t edges[7] = { 2, 5, 10, 20, 50, 100, 250 };
        int h = 7; for (int i = 0; i < 7; ++i) if (len < edges[i]) { h = i; break; }
        gListen->hist[h]++;
        if (bPeak > gListen->peak) gListen->peak = bPeak;
        Burst & b = gListen->recent[gListen->recentHead];
        b.atMs = bStart; b.lenMs = (uint16_t)min(65535, (int)len); b.peakDbm = (int8_t)fmaxf(-127, fminf(127, bPeak));
        gListen->recentHead = (gListen->recentHead + 1) % 48; if (gListen->recentN < 48) gListen->recentN++;
      }
    }
    if (v > winMax) winMax = v;
    if (now - winStart >= 5) {
      std::lock_guard<std::mutex> lk(gMx);
      gListen->trace[gListen->traceHead] = winMax; gListen->traceHead = (gListen->traceHead + 1) % 400; gListen->traceSeq++;
      gListen->noise = noise; gListen->now = v;
      winStart = now; winMax = -200;
    }
    if (now - yieldAt >= 8) { vTaskDelay(1); yieldAt = millis(); } else delayMicroseconds(150);
  }
}

// ------------------------------------------------------------------ LoRa helpers
static bool sendPacket(const uint8_t * b, size_t n)
{
  femTx(true);
  int st = s_radio->transmit(b, n);
  femTx(false);
  return st == RADIOLIB_ERR_NONE;
}
// waits for a packet up to ms; true with it in b / n
static bool waitPacket(uint32_t gen, uint32_t ms, uint8_t * b, size_t & n, float & rssi, float & snr)
{
  s_radio->startReceive();
  uint32_t t0 = millis();
  while (millis() - t0 < ms && s_gen == gen) {
    if (digitalRead(LORA_DIO1) == HIGH) {
      n = s_radio->getPacketLength();
      int st = (n > 0 && n <= 64) ? s_radio->readData(b, n) : RADIOLIB_ERR_PACKET_TOO_LONG;
      rssi = corrected(s_radio->getRSSI()); snr = s_radio->getSNR();
      if (st == RADIOLIB_ERR_NONE) return true;
      s_radio->startReceive();
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  return false;
}

// ------------------------------------------------------------------ Link (initiator)
static void runLink()
{
  uint32_t gen = s_gen;
  if (!toLoRa(gSet.loraMHz, gSet.loraBwKHz, gSet.loraSf, gSet.txDbm)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); gLink = LinkStats(); }
  uint16_t id = myId();
  uint32_t air = loraAirtimeMs(gSet.loraSf, gSet.loraBwKHz, 16);
  uint32_t timeout = air * 2 + 250;
  uint32_t period = max<uint32_t>(gSet.pingMs, air * 3 + 300);   // stays well under the band's duty limits
  uint32_t next = millis();
  while (s_gen == gen && s_want == Mode::Link) {
    if (s_reset) { std::lock_guard<std::mutex> lk(gMx); gLink = LinkStats(); s_reset = false; }
    if ((int32_t)(millis() - next) < 0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    next = millis() + period;
    uint32_t seq; { std::lock_guard<std::mutex> lk(gMx); seq = ++gLink.lastSeq; gLink.sent++; }
    uint8_t p[12] = { 'M', 'S', 'P' }; memcpy(p + 3, &seq, 4); p[7] = (uint8_t)(int8_t)gSet.txDbm; memcpy(p + 8, &id, 2);
    uint32_t t0 = millis();
    if (!sendPacket(p, 10)) continue;
    uint8_t b[64]; size_t n = 0; float rssi = 0, snr = 0; bool got = false;
    uint32_t left = timeout;
    while (!got && left > 0 && s_gen == gen) {
      uint32_t w0 = millis();
      if (!waitPacket(gen, left, b, n, rssi, snr)) break;
      uint32_t rs; if (n >= 16 && b[0] == 'M' && b[1] == 'S' && b[2] == 'R' && (memcpy(&rs, b + 3, 4), rs == seq)) got = true;
      uint32_t used = millis() - w0; left = used >= left ? 0 : left - used;
    }
    std::lock_guard<std::mutex> lk(gMx);
    LinkSample & s = gLink.ring[gLink.ringHead];
    s.seq = seq; s.atMs = millis(); s.ok = got;
    if (got) {
      int16_t up10; int8_t upS4; uint16_t pid;
      memcpy(&up10, b + 7, 2); upS4 = (int8_t)b[9]; memcpy(&pid, b + 11, 2);
      gLink.replies++; gLink.peerId = pid; gLink.peerTx = (int8_t)b[10];
      gLink.upRssi = up10 / 10.0f; gLink.upSnr = upS4 / 4.0f; gLink.dnRssi = rssi; gLink.dnSnr = snr;
      gLink.rtt = (uint16_t)min<uint32_t>(65535, millis() - t0);
      if (gLink.replies == 1) { gLink.upMin = gLink.upRssi; gLink.dnMin = rssi; }
      gLink.upMin = fminf(gLink.upMin, gLink.upRssi); gLink.upMax = fmaxf(gLink.upMax, gLink.upRssi);
      gLink.dnMin = fminf(gLink.dnMin, rssi);         gLink.dnMax = fmaxf(gLink.dnMax, rssi);
      gLink.upSum += gLink.upRssi; gLink.dnSum += rssi;
      s.upRssi10 = up10; s.upSnr4 = upS4; s.dnRssi10 = (int16_t)(rssi * 10); s.dnSnr4 = (int8_t)constrain(snr * 4, -127, 127); s.rttMs = gLink.rtt;
    } else {
      gLink.timeouts++; s.upRssi10 = s.dnRssi10 = 0; s.upSnr4 = s.dnSnr4 = 0; s.rttMs = 0;
    }
    gLink.ringHead = (gLink.ringHead + 1) % 120; if (gLink.ringN < 120) gLink.ringN++;
  }
}

// ------------------------------------------------------------------ Reply (responder)
static void runReply()
{
  uint32_t gen = s_gen;
  if (!toLoRa(gSet.loraMHz, gSet.loraBwKHz, gSet.loraSf, gSet.txDbm)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); gLink = LinkStats(); }
  uint16_t id = myId();
  while (s_gen == gen && s_want == Mode::Reply) {
    uint8_t b[64]; size_t n = 0; float rssi, snr;
    if (!waitPacket(gen, 500, b, n, rssi, snr)) continue;
    if (n < 10 || b[0] != 'M' || b[1] != 'S' || b[2] != 'P') continue;
    int16_t r10 = (int16_t)constrain(rssi * 10, -1500, 300); int8_t s4 = (int8_t)constrain(snr * 4, -127, 127);
    uint8_t r[16] = { 'M', 'S', 'R' };
    memcpy(r + 3, b + 3, 4); memcpy(r + 7, &r10, 2); r[9] = (uint8_t)s4; r[10] = (uint8_t)(int8_t)gSet.txDbm; memcpy(r + 11, &id, 2);
    r[13] = r[14] = r[15] = 0;
    delay(8);
    sendPacket(r, 16);
    std::lock_guard<std::mutex> lk(gMx);
    gLink.answered++; gLink.lastPingRssi = rssi; gLink.lastPingSnr = snr; gLink.lastPingMs = millis();
    memcpy(&gLink.peerId, b + 8, 2); gLink.peerTx = (int8_t)b[7];
    LinkSample & s = gLink.ring[gLink.ringHead];
    memcpy(&s.seq, b + 3, 4); s.atMs = millis(); s.ok = true; s.upRssi10 = r10; s.upSnr4 = s4; s.dnRssi10 = 0; s.dnSnr4 = 0; s.rttMs = 0;
    gLink.ringHead = (gLink.ringHead + 1) % 120; if (gLink.ringN < 120) gLink.ringN++;
  }
}

// ------------------------------------------------------------------ Beacon / Count (TidyOS Pro Test Signal packets)
static void runBeacon()
{
  uint32_t gen = s_gen;
  if (!toLoRa(gSet.loraMHz, gSet.loraBwKHz, gSet.loraSf, gSet.txDbm)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); gCount = CountStats(); }
  uint16_t id = myId(); int step = 0, dir = 1;
  uint32_t air = loraAirtimeMs(gSet.loraSf, gSet.loraBwKHz, 21);
  uint32_t period = max<uint32_t>(gSet.pingMs, air * 2 + 100);
  uint32_t next = millis();
  while (s_gen == gen && s_want == Mode::Beacon) {
    if ((int32_t)(millis() - next) < 0) { vTaskDelay(pdMS_TO_TICKS(5)); continue; }
    next = millis() + period;
    float mhz = gSet.loraMHz; int ch = (int)roundf((mhz - F0) / STEP);
    if (gSet.beaconPattern == 1) ch = esp_random() % NCH;
    else if (gSet.beaconPattern == 2) { ch = step; step = (step + 4) % NCH; }
    else if (gSet.beaconPattern == 3) { ch = step; if (step + dir * 4 >= NCH || step + dir * 4 < 0) dir = -dir; step += dir * 4; }
    if (gSet.beaconPattern) { mhz = chFreq(ch); s_radio->setFrequency(mhz); }
    uint32_t seq; { std::lock_guard<std::mutex> lk(gMx); seq = gCount.sent + 1; }
    uint8_t b[24] = { 'T', 'T' };
    memcpy(b + 2, &seq, 4); b[6] = (uint8_t)constrain(ch, 0, 255); b[7] = (uint8_t)(int8_t)gSet.txDbm; memcpy(b + 8, &id, 2);
    memcpy(b + 10, "METERSCOPE ", 11);
    bool okTx = sendPacket(b, 21);
    std::lock_guard<std::mutex> lk(gMx);
    if (okTx) gCount.sent++; else gCount.txFail++;
    gCount.txMHz = mhz;
  }
}

static void runCount()
{
  uint32_t gen = s_gen;
  if (!toLoRa(gSet.loraMHz, gSet.loraBwKHz, gSet.loraSf, gSet.txDbm)) { s_want = Mode::Off; return; }
  { std::lock_guard<std::mutex> lk(gMx); gCount = CountStats(); }
  while (s_gen == gen && s_want == Mode::Count) {
    if (s_reset) { std::lock_guard<std::mutex> lk(gMx); gCount = CountStats(); s_reset = false; }
    uint8_t b[64]; size_t n = 0; float rssi, snr;
    if (!waitPacket(gen, 500, b, n, rssi, snr)) continue;
    std::lock_guard<std::mutex> lk(gMx);
    if (n < 10 || b[0] != 'T' || b[1] != 'T') { gCount.bad++; continue; }
    uint32_t seq; memcpy(&seq, b + 2, 4); uint16_t from; memcpy(&from, b + 8, 2);
    if (gCount.any && from == gCount.from && seq > gCount.lastSeq) gCount.lost += seq - gCount.lastSeq - 1;
    else if (gCount.any) { CountStats keep = gCount; gCount = CountStats(); gCount.bad = keep.bad; }
    gCount.any = true; gCount.from = from; gCount.fromDbm = (int8_t)b[7]; gCount.lastSeq = seq;
    gCount.heard++; gCount.lastHeardMs = millis(); gCount.rssi = rssi; gCount.snr = snr; gCount.rssiSum += rssi;
    if (gCount.heard == 1 || rssi < gCount.rssiMin) gCount.rssiMin = rssi;
    if (rssi > gCount.rssiMax) gCount.rssiMax = rssi;
    CountPkt & p = gCount.recent[gCount.recentHead];
    p.seq = seq; p.atMs = millis(); p.rssi = (int8_t)constrain(rssi, -127, 127); p.snr = (int8_t)constrain(snr, -127, 127); p.mhz = chFreq(b[6]);
    gCount.recentHead = (gCount.recentHead + 1) % 60; if (gCount.recentN < 60) gCount.recentN++;
  }
}

// ------------------------------------------------------------------ the radio's task
static void radioTask(void *)
{
  for (;;) {
    Mode w = s_want;
    if (w != s_mode) {
      if (w == Mode::Off) { s_radio->standby(); s_radio->sleep(); femRx(false); }
      else if (s_mode == Mode::Off) { femRx(true); s_radio->standby(); }
      s_mode = w;
    }
    switch (s_mode) {
      case Mode::Sweep:  runSweep(false); break;
      case Mode::Zoom:   runSweep(true); break;
      case Mode::Listen: runListen(); break;
      case Mode::Link:   runLink(); break;
      case Mode::Reply:  runReply(); break;
      case Mode::Beacon: runBeacon(); break;
      case Mode::Count:  runCount(); break;
      default: vTaskDelay(pdMS_TO_TICKS(50)); break;
    }
    if (s_reset && s_mode == Mode::Off) s_reset = false;
  }
}

void setMode(Mode m) { if (!s_ok) return; s_want = m; s_gen++; }

bool begin()
{
  if (s_radio) return s_ok;
  loadSettings();
  gSpec = (Spectrum *)heap_caps_calloc(1, sizeof(Spectrum), MALLOC_CAP_SPIRAM);
  if (!gSpec) gSpec = (Spectrum *)calloc(1, sizeof(Spectrum));
  new (gSpec) Spectrum();
  gListen = new Listen();
  clearSpectrum(NCH, F0, STEP, 234.3f);
  femRx(true);
  s_spi.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  s_radio = new SX1262(new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY, s_spi));
#ifdef LORA_RXEN
  s_radio->setRfSwitchPins(LORA_RXEN, RADIOLIB_NC);
#endif
  int st = s_radio->beginFSK(915.0, 50.0, 25.0, 234.3, 0, 16, 1.8);
  if (st != RADIOLIB_ERR_NONE) {
    snprintf(s_err, sizeof(s_err), "SX1262 didn't start (RadioLib error %d)", st);
    femRx(false); s_ok = false; return false;
  }
  s_radio->setDio2AsRfSwitch(true);
  s_radio->setRxBoostedGainMode(true);
  s_radio->standby(); s_radio->sleep();
  femRx(false);
  s_ok = true;
  xTaskCreatePinnedToCore(radioTask, "rf", 12288, nullptr, 2, nullptr, 0);
  disableCore0WDT();     // the sweep keeps core 0 busy on purpose (as in TidyOS Pro)
  return true;
}

void powerDown()
{
  s_want = Mode::Off; s_gen++;
  for (int i = 0; i < 50 && s_mode != Mode::Off; ++i) delay(10);
  if (s_radio && s_ok) { s_radio->standby(); s_radio->sleep(); }
  femRx(false);
#ifdef HAS_FEM
  digitalWrite(FEM_POWER, LOW);
#endif
}

}  // namespace rf
