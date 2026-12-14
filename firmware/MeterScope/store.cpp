// MeterScope - settings + survey log
#include "board.h"
#include "store.h"
#include "rf.h"
#include "gnss.h"
#include <Preferences.h>
#include <FS.h>
#include <FFat.h>
#ifdef HAS_SD
#include <SD.h>
#include <SPI.h>
static SPIClass s_sdSpi(FSPI);
#endif
#include <math.h>
#include <mutex>

DevSettings gDev;
static bool s_sd = false, s_ffat = false;
static std::vector<SurveyPoint> s_pts;
static std::mutex s_mx;
static uint32_t s_next = 1;
static const char * CSV = "/survey.csv";
static const char * HDR = "n,time_utc,uptime_s,lat,lon,hdop,sats,label,note,mode,noise_dbm,peak_dbm,peak_mhz,occupancy_pct,"
                          "up_rssi_dbm,up_snr_db,down_rssi_dbm,down_snr_db,link_loss_pct,listen_mhz,bursts_per_min,duty_pct,tech,site,device\n";

void devLoad()
{
  Preferences p; if (!p.begin("ms-dev", true)) return;
  gDev.apSsid = p.getString("ap", ""); gDev.apPass = p.getString("app", "meterscope");
  gDev.staSsid = p.getString("st", ""); gDev.staPass = p.getString("stp", "");
  gDev.tech = p.getString("tech", ""); gDev.site = p.getString("site", "");
  gDev.autoLogSec = p.getInt("auto", 0); gDev.oledContrast = p.getInt("ctr", 200); gDev.ledOn = p.getBool("led", true);
  p.end();
}
void devSave()
{
  Preferences p; if (!p.begin("ms-dev", false)) return;
  p.putString("ap", gDev.apSsid); p.putString("app", gDev.apPass); p.putString("st", gDev.staSsid); p.putString("stp", gDev.staPass);
  p.putString("tech", gDev.tech); p.putString("site", gDev.site); p.putInt("auto", gDev.autoLogSec);
  p.putInt("ctr", gDev.oledContrast); p.putBool("led", gDev.ledOn);
  p.end();
}

bool sdMounted() { return s_sd; }
uint64_t flashFree()  { return s_ffat ? FFat.freeBytes() : 0; }
uint64_t flashTotal() { return s_ffat ? FFat.totalBytes() : 0; }
#ifdef HAS_SD
uint64_t sdFree()  { return s_sd ? SD.totalBytes() - SD.usedBytes() : 0; }
uint64_t sdTotal() { return s_sd ? SD.totalBytes() : 0; }
#else
uint64_t sdFree() { return 0; } uint64_t sdTotal() { return 0; }
#endif
String surveyCsvPath() { return CSV; }
const std::vector<SurveyPoint> & surveyPoints() { return s_pts; }

// ---- CSV
static void csvField(String & o, const char * s)
{
  bool q = strpbrk(s, ",\"\n") != nullptr;
  if (!q) { o += s; return; }
  o += '"'; for (const char * p = s; *p; ++p) { if (*p == '"') o += '"'; o += *p; } o += '"';
}
static void num(String & o, float v, int d) { if (isnan(v)) return; o += String(v, d); }
static String row(const SurveyPoint & p)
{
  String o; o.reserve(260);
  char t[24] = "";
  if (p.epoch) { time_t e = p.epoch; struct tm tm; gmtime_r(&e, &tm); strftime(t, sizeof(t), "%Y-%m-%dT%H:%M:%SZ", &tm); }
  o += p.n; o += ','; o += t; o += ','; o += p.upSec; o += ',';
  if (p.lat || p.lon) { o += String(p.lat, 6); o += ','; o += String(p.lon, 6); o += ','; o += String(p.hdop, 1); }
  else o += ",,";
  o += ','; o += p.sats; o += ',';
  csvField(o, p.label); o += ','; csvField(o, p.note); o += ','; o += p.mode; o += ',';
  num(o, p.noise, 1); o += ','; num(o, p.peak, 1); o += ','; num(o, p.peakMHz, 3); o += ','; num(o, p.occ, 1); o += ',';
  num(o, p.upRssi, 1); o += ','; num(o, p.upSnr, 1); o += ','; num(o, p.dnRssi, 1); o += ','; num(o, p.dnSnr, 1); o += ','; num(o, p.loss, 1); o += ',';
  num(o, p.lMHz, 3); o += ','; num(o, p.lBpm, 1); o += ','; num(o, p.lDuty, 2); o += ',';
  csvField(o, gDev.tech.c_str()); o += ','; csvField(o, gDev.site.c_str()); o += ','; o += MS_BOARD; o += '\n';
  return o;
}
// splits one CSV line (quotes allowed)
static int split(const String & l, String * f, int max)
{
  int n = 0; String cur; bool q = false;
  for (size_t i = 0; i < l.length(); ++i) {
    char c = l[i];
    if (q) { if (c == '"') { if (i + 1 < l.length() && l[i + 1] == '"') { cur += '"'; ++i; } else q = false; } else cur += c; }
    else if (c == '"') q = true;
    else if (c == ',') { if (n < max) f[n++] = cur; cur = ""; }
    else cur += c;
  }
  if (n < max) f[n++] = cur;
  return n;
}
static float fnum(const String & s) { return s.length() ? s.toFloat() : NAN; }

static void loadCsv()
{
  s_pts.clear();
  File f = FFat.open(CSV, FILE_READ);
  if (!f) return;
  f.readStringUntil('\n');
  String fl[26];
  while (f.available()) {
    String l = f.readStringUntil('\n'); l.trim();
    if (!l.length() || split(l, fl, 26) < 22) continue;
    SurveyPoint p = {};
    p.n = fl[0].toInt(); p.upSec = fl[2].toInt();
    p.lat = fl[3].toDouble(); p.lon = fl[4].toDouble(); p.hdop = fl[5].toFloat(); p.sats = fl[6].toInt();
    strlcpy(p.label, fl[7].c_str(), sizeof(p.label)); strlcpy(p.note, fl[8].c_str(), sizeof(p.note)); strlcpy(p.mode, fl[9].c_str(), sizeof(p.mode));
    p.noise = fnum(fl[10]); p.peak = fnum(fl[11]); p.peakMHz = fnum(fl[12]); p.occ = fnum(fl[13]);
    p.upRssi = fnum(fl[14]); p.upSnr = fnum(fl[15]); p.dnRssi = fnum(fl[16]); p.dnSnr = fnum(fl[17]); p.loss = fnum(fl[18]);
    p.lMHz = fnum(fl[19]); p.lBpm = fnum(fl[20]); p.lDuty = fnum(fl[21]);
    if (fl[1].length() >= 19) {
      struct tm tm = {}; tm.tm_year = fl[1].substring(0, 4).toInt() - 1900; tm.tm_mon = fl[1].substring(5, 7).toInt() - 1;
      tm.tm_mday = fl[1].substring(8, 10).toInt(); tm.tm_hour = fl[1].substring(11, 13).toInt();
      tm.tm_min = fl[1].substring(14, 16).toInt(); tm.tm_sec = fl[1].substring(17, 19).toInt();
      p.epoch = (uint32_t)mktime(&tm);      // (TZ is UTC on the board)
    }
    s_pts.push_back(p);
    if (p.n >= s_next) s_next = p.n + 1;
    if (s_pts.size() > 2000) s_pts.erase(s_pts.begin());
  }
  f.close();
}

static void appendTo(fs::FS & fs, const char * path, const String & line)
{
  bool fresh = !fs.exists(path);
  File f = fs.open(path, FILE_APPEND);
  if (!f) return;
  if (fresh) f.print(HDR);
  f.print(line); f.close();
}

bool storageBegin()
{
  setenv("TZ", "UTC0", 1); tzset();
  s_ffat = FFat.begin(true);
#ifdef HAS_SD
  s_sdSpi.begin(SD_CLK, SD_MISO, SD_MOSI, SD_CS);
  s_sd = SD.begin(SD_CS, s_sdSpi, 20000000, "/sd", 5);
  if (s_sd && !SD.exists("/MeterScope")) SD.mkdir("/MeterScope");
#endif
  if (s_ffat) loadCsv();
  return s_ffat;
}

uint32_t surveyMark(const char * label, const char * note)
{
  SurveyPoint p = {};
  std::lock_guard<std::mutex> lk(s_mx);
  p.n = s_next++;
  time_t now = time(nullptr); p.epoch = now > 1600000000 ? (uint32_t)now : 0;
  p.upSec = millis() / 1000;
  GnssFix g = gnssGet();
  if (g.fix) { p.lat = g.lat; p.lon = g.lon; p.hdop = g.hdop; } p.sats = g.sats;
  strlcpy(p.label, label ? label : "", sizeof(p.label)); strlcpy(p.note, note ? note : "", sizeof(p.note));
  rf::Mode m = rf::mode(); strlcpy(p.mode, rf::modeName(m), sizeof(p.mode));
  p.noise = p.peak = p.peakMHz = p.occ = NAN;
  p.upRssi = p.upSnr = p.dnRssi = p.dnSnr = p.loss = NAN;
  p.lMHz = p.lBpm = p.lDuty = NAN;
  {
    std::lock_guard<std::mutex> rl(rf::gMx);
    if (rf::gSpec && rf::gSpec->sweeps > 0) {
      p.noise = rf::gSpec->noiseFloor; p.peak = rf::gSpec->bandPeak;
      p.peakMHz = rf::gSpec->f0 + rf::gSpec->step * rf::gSpec->bandPeakIdx; p.occ = rf::gSpec->occupancy * 100;
    }
    if (rf::gLink.replies > 0 && (m == rf::Mode::Link)) {
      p.upRssi = rf::gLink.upRssi; p.upSnr = rf::gLink.upSnr; p.dnRssi = rf::gLink.dnRssi; p.dnSnr = rf::gLink.dnSnr;
      p.loss = rf::gLink.sent ? 100.0f * (rf::gLink.sent - rf::gLink.replies) / rf::gLink.sent : NAN;
    } else if (m == rf::Mode::Reply && rf::gLink.answered) {
      p.upRssi = rf::gLink.lastPingRssi; p.upSnr = rf::gLink.lastPingSnr;
    } else if (m == rf::Mode::Count && rf::gCount.heard) {
      p.dnRssi = rf::gCount.rssi; p.dnSnr = rf::gCount.snr;
      uint32_t tot = rf::gCount.heard + rf::gCount.lost; p.loss = tot ? 100.0f * rf::gCount.lost / tot : NAN;
    }
    if (m == rf::Mode::Listen && rf::gListen) {
      float mins = (millis() - rf::gListen->startedAt) / 60000.0f;
      p.lMHz = rf::gListen->mhz;
      p.lBpm = mins > 0.01f ? rf::gListen->bursts / mins : 0;
      p.lDuty = (millis() - rf::gListen->startedAt) ? 100.0f * rf::gListen->busyMs / (millis() - rf::gListen->startedAt) : 0;
      p.noise = rf::gListen->noise;
    }
  }
  String line = row(p);
  if (s_ffat) appendTo(FFat, CSV, line);
#ifdef HAS_SD
  if (s_sd) appendTo(SD, "/MeterScope/survey.csv", line);
#endif
  s_pts.push_back(p);
  if (s_pts.size() > 2000) s_pts.erase(s_pts.begin());
  return p.n;
}

static void rewrite()
{
  if (!s_ffat) return;
  File f = FFat.open(CSV, FILE_WRITE); if (!f) return;
  f.print(HDR); for (auto & p : s_pts) f.print(row(p)); f.close();
}
bool surveyDelete(uint32_t n)
{
  std::lock_guard<std::mutex> lk(s_mx);
  for (size_t i = 0; i < s_pts.size(); ++i) if (s_pts[i].n == n) { s_pts.erase(s_pts.begin() + i); rewrite(); return true; }
  return false;
}
void surveyClear()
{
  std::lock_guard<std::mutex> lk(s_mx);
  if (s_ffat && FFat.exists(CSV)) {
    // keep the old log, renamed with the time, so a slip of the finger loses nothing
    char nm[40]; snprintf(nm, sizeof(nm), "/survey-%lu.csv", (unsigned long)(time(nullptr) > 1600000000 ? time(nullptr) : millis() / 1000));
    FFat.rename(CSV, nm);
  }
  s_pts.clear(); s_next = 1;
}
