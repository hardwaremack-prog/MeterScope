// MeterScope - the 900 MHz engine (SX1262), grown out of TidyOS Pro's Band Watch / Test Signal engine.
//
// What the radio does, one job at a time:
//   Sweep   902-928 MHz in 200 kHz steps (the Wi-SUN / AMI channel plan): average, peak, min/max hold,
//           video averaging, noise floor, occupancy, per-channel busy %, waterfall, signals heard
//   Zoom    a narrow span (0.4-6 MHz) with fine steps (25/50/100 kHz) and a matching narrow receiver
//           bandwidth: a lower noise floor and the real shape of one transmitter
//   Listen  one frequency at full speed: RSSI trace, bursts, burst lengths, gaps, duty cycle, bursts/min
//   Link    two-way LoRa ping between two MeterScopes: RSSI and SNR both ways, packet loss, round trip,
//           fade margin against the receiver's sensitivity
//   Reply   the other end of Link: answers pings with what it heard
//   Beacon  one-way test packets (the same packets as TidyOS Pro's Test Signal) for checking a receiver
//   Count   hears Beacon / TidyOS Pro Test Signal packets and counts them (loss, RSSI, SNR)
//
// It measures power at the radio, corrected by the calibration settings. It is not a calibrated
// spectrum analyzer: use the calibration offset against a known source for best accuracy.
#pragma once
#include <Arduino.h>
#include <mutex>

namespace rf {

constexpr int   NCH     = 129;            // 902.2 ... 927.8 MHz in 200 kHz steps
constexpr float F0      = 902.2f;
constexpr float STEP    = 0.2f;
constexpr int   MAXPTS  = 241;            // most points in one sweep (zoom: 6 MHz / 25 kHz)
constexpr int   WF_ROWS = 96;
constexpr int   HIT_RING = 128;
inline float chFreq(int ch) { return F0 + STEP * ch; }

enum class Mode : uint8_t { Off, Sweep, Zoom, Listen, Link, Reply, Beacon, Count };
const char * modeName(Mode m);

struct Settings {
  float calOffsetDb = 0;      // added to every reading (from a calibration against a known level)
  float attenDb     = 0;      // inline attenuator fitted
  float cableLossDb = 0;      // cable / adapter loss between antenna and board
  float antGainDbi  = 2.0f;   // for the exposure estimate (stock whip ~2 dBi)
  float threshDb    = 10.0f;  // "busy" = this far above the noise floor
  int   dwellUs     = 1500;   // time on each point in a sweep
  int   avgSweeps   = 4;      // video averaging (1 = off)
  // Zoom
  float zoomCenter  = 915.0f;
  float zoomSpan    = 2.0f;   // MHz
  int   zoomStepKHz = 50;     // 25 / 50 / 100
  // Listen
  float listenMHz   = 915.0f;
  int   listenBwKHz = 234;    // receiver bandwidth while listening (passed to the radio's nearest)
  // Link / Beacon / Count (LoRa)
  float loraMHz     = 915.0f;
  int   loraBwKHz   = 125;    // 125 / 250 / 500
  int   loraSf      = 9;      // 7..12
  int   txDbm       = 14;     // at the antenna connector
  int   pingMs      = 1000;
  int   beaconPattern = 0;    // 0 fixed, 1 hop, 2 step up, 3 up and down
};

struct Hit { uint32_t atMs, epoch; float mhz; uint8_t width; int8_t peakDbm, noiseDbm; };

struct Spectrum {
  int     n = NCH;            // points in the current sweep
  float   f0 = F0, step = STEP;
  float   rbwKHz = 234.3f;
  float   cur[MAXPTS];        // last sweep average
  float   vavg[MAXPTS];       // video average over avgSweeps sweeps
  float   peak[MAXPTS];       // last sweep peak
  float   maxHold[MAXPTS];
  float   minHold[MAXPTS];
  uint32_t busy[MAXPTS], samples[MAXPTS];
  float   noiseFloor = -120, bandPeak = -140, occupancy = 0;
  int     bandPeakIdx = 0;
  bool    overload = false;
  uint32_t sweeps = 0, sweepMs = 0, resetAt = 0;
  uint32_t seq = 0;           // bumps every sweep
  int8_t  wf[WF_ROWS][MAXPTS];
  int     wfHead = 0;
  uint32_t wfSeq = 0;         // rows written since start (the web asks for rows after its own count)
  Hit     hits[HIT_RING];
  uint32_t hitSeq = 0;
};

struct Burst { uint32_t atMs; uint16_t lenMs; int8_t peakDbm; };
struct Listen {
  float mhz = 915.0f;
  float noise = -120, now = -140, peak = -140;
  uint32_t bursts = 0, busyMs = 0, startedAt = 0, lastBurstAt = 0;
  double gapSum = 0; uint32_t gapN = 0; uint32_t gapMin = 0xFFFFFFFF, gapMax = 0;
  uint16_t hist[8] = {0};     // burst lengths: <2,<5,<10,<20,<50,<100,<250,>=250 ms
  Burst recent[48]; int recentN = 0, recentHead = 0;
  float trace[400]; int traceHead = 0; uint32_t traceSeq = 0;   // one sample per ~5 ms
};

struct LinkSample { uint32_t seq, atMs; int16_t upRssi10, dnRssi10; int8_t upSnr4, dnSnr4; uint16_t rttMs; bool ok; };
struct LinkStats {
  uint32_t sent = 0, replies = 0, timeouts = 0, lastSeq = 0;
  float upRssi = 0, upSnr = 0, dnRssi = 0, dnSnr = 0; uint16_t rtt = 0;
  float upMin = 0, upMax = -200, dnMin = 0, dnMax = -200;
  double upSum = 0, dnSum = 0;
  uint16_t peerId = 0; int8_t peerTx = 0;
  LinkSample ring[120]; int ringN = 0, ringHead = 0;
  // responder side
  uint32_t answered = 0; float lastPingRssi = 0, lastPingSnr = 0; uint32_t lastPingMs = 0;
};

struct CountPkt { uint32_t seq, atMs; int8_t rssi, snr; float mhz; };
struct CountStats {
  uint32_t sent = 0, txFail = 0;                // beacon side
  float txMHz = 915;
  uint32_t heard = 0, lost = 0, bad = 0, lastSeq = 0, lastHeardMs = 0; bool any = false;
  float rssi = 0, snr = 0, rssiMin = 0, rssiMax = -200; double rssiSum = 0; uint16_t from = 0; int8_t fromDbm = 0;
  CountPkt recent[60]; int recentN = 0, recentHead = 0;
};

extern Settings   gSet;
extern Spectrum * gSpec;
extern Listen   * gListen;
extern LinkStats  gLink;
extern CountStats gCount;
extern std::mutex gMx;

bool  begin();
bool  ok();
const char * lastError();
void  setMode(Mode m);
Mode  mode();
void  restart();                 // settings changed: the current job starts again with them
void  resetStats();
void  loadSettings();
void  saveSettings();
void  powerDown();
uint16_t myId();

// readings corrected to the antenna connector
inline float corrected(float raw) { return raw + gSet.calOffsetDb + gSet.attenDb + gSet.cableLossDb; }
// LoRa receiver sensitivity, dBm (thermal noise + 6 dB noise figure + the SF's required SNR)
float loraSensitivity(int sf, int bwKHz);
float loraSnrLimit(int sf);
uint32_t loraAirtimeMs(int sf, int bwKHz, int bytes);
// power density (mW/cm^2) of a plane wave putting `dbm` into an antenna of gain g dBi at f MHz
float powerDensity(float dbm, float gDbi, float fMHz);

}  // namespace rf
