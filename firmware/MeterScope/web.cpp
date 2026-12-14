// MeterScope - the web dashboard's server and JSON API
#include "board.h"
#include "web.h"
#include "rf.h"
#include "gnss.h"
#include "store.h"
#include "sys.h"
#include "update.h"
#include "web_index.h"      // the dashboard, gzipped (made by tools/embed_web.py from web/index.html)
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <FFat.h>
#include <math.h>
#include <vector>

static WebServer s_srv(80);
static DNSServer s_dns;

// ------------------------------------------------------------------ JSON helpers
struct J {
  String s; bool first = true;
  J() { s.reserve(4096); }
  void k(const char * key) { if (!first) s += ','; first = false; s += '"'; s += key; s += "\":"; }
  void open(const char * key = nullptr) { if (key) k(key); else if (!first) s += ','; s += '{'; first = true; }
  void close() { s += '}'; first = false; }
  void arr(const char * key) { k(key); s += '['; first = true; }
  void end() { s += ']'; first = false; }
  void v(const char * key, float x, int d = 1) { k(key); if (isnan(x) || isinf(x)) s += "null"; else s += String(x, d); }
  void v(const char * key, double x, int d) { k(key); if (isnan(x)) s += "null"; else s += String(x, d); }
  void v(const char * key, int x) { k(key); s += x; }
  void v(const char * key, unsigned long x) { k(key); s += x; }
  void v(const char * key, uint32_t x) { k(key); s += x; }
  void v(const char * key, bool x) { k(key); s += x ? "true" : "false"; }
  void str(const char * key, const char * x)
  {
    k(key); s += '"';
    for (const char * p = x; *p; ++p) {
      if (*p == '"' || *p == '\\') { s += '\\'; s += *p; }
      else if ((uint8_t)*p < 0x20) s += ' ';
      else s += *p;
    }
    s += '"';
  }
  void str(const char * key, const String & x) { str(key, x.c_str()); }
  // array of tenths, from floats
  void tenths(const char * key, const float * a, int n)
  {
    arr(key);
    for (int i = 0; i < n; ++i) { if (i) s += ','; s += (int)lroundf(fmaxf(-1999, fminf(999, a[i])) * 10); }
    end();
  }
};
// The same handlers answer the browser over Wi-Fi and a laptop over the USB cable (see serialLoop below):
// while a USB request is being answered, arguments come from it and the answer goes back down the cable.
static bool s_usb = false;
static String s_usbOut;
static std::vector<std::pair<String, String>> s_usbArgs;
static void sendRaw(const String & json)
{
  if (s_usb) { s_usbOut = json; return; }
  s_srv.sendHeader("Cache-Control", "no-store"); s_srv.send(200, "application/json", json);
}
static void sendJson(J & j) { sendRaw(j.s); }
static void sendOk() { sendRaw("{\"ok\":true}"); }
static bool hasA(const char * n)
{
  if (!s_usb) return s_srv.hasArg(n);
  for (auto & a : s_usbArgs) if (a.first == n) return true;
  return false;
}
static String arg(const char * n)
{
  if (!s_usb) return s_srv.hasArg(n) ? s_srv.arg(n) : String();
  for (auto & a : s_usbArgs) if (a.first == n) return a.second;
  return String();
}

// ------------------------------------------------------------------ settings in / out
static void putSettings(J & j)
{
  using namespace rf;
  j.open("rf");
  j.v("cal", gSet.calOffsetDb); j.v("att", gSet.attenDb); j.v("cable", gSet.cableLossDb); j.v("ant", gSet.antGainDbi);
  j.v("thr", gSet.threshDb); j.v("dwell", gSet.dwellUs); j.v("avg", gSet.avgSweeps);
  j.v("zc", gSet.zoomCenter, 3); j.v("zs", gSet.zoomSpan, 2); j.v("zstep", gSet.zoomStepKHz);
  j.v("lf", gSet.listenMHz, 3); j.v("lbw", gSet.listenBwKHz);
  j.v("lora", gSet.loraMHz, 3); j.v("bw", gSet.loraBwKHz); j.v("sf", gSet.loraSf); j.v("tx", gSet.txDbm);
  j.v("ping", gSet.pingMs); j.v("pat", gSet.beaconPattern); j.v("txmin", TX_MIN_DBM); j.v("txmax", TX_MAX_DBM);
  j.close();
  j.open("dev");
  j.str("ap", apName()); j.str("appass", gDev.apPass); j.str("sta", gDev.staSsid);
  j.str("tech", gDev.tech); j.str("site", gDev.site); j.v("auto", gDev.autoLogSec); j.v("contrast", gDev.oledContrast);
  j.close();
}

static bool setF(const char * n, float & dst, float lo, float hi) { if (!hasA(n)) return false; dst = constrain(arg(n).toFloat(), lo, hi); return true; }
static bool setI(const char * n, int & dst, int lo, int hi) { if (!hasA(n)) return false; dst = constrain((int)arg(n).toInt(), lo, hi); return true; }

static void handleSet()
{
  using namespace rf;
  bool radio = false;
  radio |= setF("cal", gSet.calOffsetDb, -60, 60);   radio |= setF("att", gSet.attenDb, 0, 60);
  radio |= setF("cable", gSet.cableLossDb, 0, 30);   setF("ant", gSet.antGainDbi, -10, 15);
  radio |= setF("thr", gSet.threshDb, 3, 40);        radio |= setI("dwell", gSet.dwellUs, 500, 20000);
  setI("avg", gSet.avgSweeps, 1, 32);
  radio |= setF("zc", gSet.zoomCenter, 902, 928);    radio |= setF("zs", gSet.zoomSpan, 0.2f, 6);
  radio |= setI("zstep", gSet.zoomStepKHz, 10, 200);
  radio |= setF("lf", gSet.listenMHz, 900, 930);     radio |= setI("lbw", gSet.listenBwKHz, 5, 467);
  radio |= setF("lora", gSet.loraMHz, 902, 928);     radio |= setI("sf", gSet.loraSf, 7, 12);
  if (hasA("bw")) { int b = arg("bw").toInt(); gSet.loraBwKHz = b >= 500 ? 500 : b >= 250 ? 250 : 125; radio = true; }
  radio |= setI("tx", gSet.txDbm, TX_MIN_DBM, TX_MAX_DBM);
  radio |= setI("ping", gSet.pingMs, 200, 60000);    radio |= setI("pat", gSet.beaconPattern, 0, 3);
  saveSettings();
  bool dev = false;
  if (hasA("ap"))     { gDev.apSsid = arg("ap"); dev = true; }
  if (hasA("appass")) { String p = arg("appass"); if (p.length() >= 8 || p.length() == 0) gDev.apPass = p; dev = true; }
  if (hasA("sta"))    { gDev.staSsid = arg("sta"); dev = true; }
  if (hasA("stapass")){ gDev.staPass = arg("stapass"); dev = true; }
  if (hasA("tech"))   { gDev.tech = arg("tech"); dev = true; }
  if (hasA("site"))   { gDev.site = arg("site"); dev = true; }
  if (setI("auto", gDev.autoLogSec, 0, 3600)) dev = true;
  if (setI("contrast", gDev.oledContrast, 1, 255)) dev = true;
  if (dev) devSave();
  if (radio) restart();
  sendOk();
}

// ------------------------------------------------------------------ API
static void handleStatus()
{
  J j; j.open();
  j.str("name", MS_NAME); j.str("ver", MS_VERSION); j.str("board", MS_BOARD); j.str("boardId", MS_BOARD_ID);
  j.v("radio", rf::ok()); j.str("radioErr", rf::lastError()); j.str("mode", rf::modeName(rf::mode()));
  char id[8]; snprintf(id, sizeof(id), "%04X", rf::myId()); j.str("id", id);
  j.v("up", (unsigned long)(millis() / 1000)); j.v("heap", (unsigned long)ESP.getFreeHeap()); j.v("psram", (unsigned long)ESP.getFreePsram());
  j.v("batt", batteryPct()); j.v("battV", batteryV(), 2);
  j.v("flashFree", (unsigned long)(flashFree() / 1024)); j.v("flashTotal", (unsigned long)(flashTotal() / 1024));
  j.v("sd", sdMounted()); j.v("sdFree", (unsigned long)(sdFree() / 1048576)); j.v("sdTotal", (unsigned long)(sdTotal() / 1048576));
  j.v("clients", wifiClients()); j.v("usb", usbActive());
  j.v("online", WiFi.status() == WL_CONNECTED); j.str("updateUrl", MS_UPDATE_URL);
  j.open("upd"); j.v("busy", (bool)gUpd.busy); j.v("pct", (int)gUpd.pct); j.v("done", (bool)gUpd.done); j.v("failed", (bool)gUpd.failed); j.str("msg", gUpd.msg); j.close(); j.str("ip", ipText());
  j.str("staIp", WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String(""));
  time_t now = time(nullptr); j.v("epoch", (unsigned long)(now > 1600000000 ? now : 0));
  j.v("points", (int)surveyPoints().size());
  GnssFix g = gnssGet();
  j.open("gps");
  j.v("present", g.present); j.v("fix", g.fix); j.v("lat", g.lat, 6); j.v("lon", g.lon, 6); j.v("alt", g.altM, 0);
  j.v("hdop", g.hdop); j.v("sats", g.sats); j.v("inView", g.satsInView); j.v("kmh", g.speedKmh); j.v("course", g.courseDeg, 0);
  j.close();
  putSettings(j);
  j.close();
  sendJson(j);
}

static void handleSpec()
{
  using namespace rf;
  uint32_t wfFrom = arg("wf").toInt(), hitFrom = arg("hits").toInt();
  J j; j.s.reserve(16384);
  std::lock_guard<std::mutex> lk(gMx);
  Spectrum & S = *gSpec;
  j.open();
  j.str("mode", modeName(mode()));
  j.v("n", S.n); j.v("f0", S.f0, 4); j.v("step", S.step, 4); j.v("rbw", S.rbwKHz);
  j.v("nf", S.noiseFloor); j.v("bp", S.bandPeak); j.v("bpi", S.bandPeakIdx); j.v("occ", S.occupancy * 100, 2);
  j.v("ovl", S.overload); j.v("sweeps", S.sweeps); j.v("sweepMs", S.sweepMs); j.v("seq", S.seq);
  j.v("age", (unsigned long)(millis() - S.resetAt) / 1000);
  j.tenths("cur", S.cur, S.n); j.tenths("avg", S.vavg, S.n); j.tenths("pk", S.peak, S.n);
  j.tenths("mx", S.maxHold, S.n); j.tenths("mn", S.minHold, S.n);
  j.arr("busy");
  for (int i = 0; i < S.n; ++i) { if (i) j.s += ','; j.s += S.samples[i] ? (int)(1000.0f * S.busy[i] / S.samples[i]) : 0; }
  j.end();
  // waterfall rows newer than the page has (newest last)
  uint32_t have = S.wfSeq;
  uint32_t from = (wfFrom > have || have - wfFrom > (uint32_t)WF_ROWS) ? (have > WF_ROWS ? have - WF_ROWS : 0) : wfFrom;
  if (have - from > 24) from = have - 24;
  j.v("wfSeq", have);
  j.arr("wf");
  for (uint32_t r = from; r < have; ++r) {
    int idx = (S.wfHead - (int)(have - r) + WF_ROWS * 4) % WF_ROWS;
    if (r != from) j.s += ',';
    j.s += '[';
    for (int i = 0; i < S.n; ++i) { if (i) j.s += ','; j.s += (int)S.wf[idx][i]; }
    j.s += ']';
  }
  j.end(); j.first = false;
  // signals heard
  uint32_t hs = S.hitSeq; uint32_t hf = (hitFrom > hs || hs - hitFrom > (uint32_t)HIT_RING) ? (hs > 40 ? hs - 40 : 0) : hitFrom;
  if (hs - hf > 40) hf = hs - 40;
  j.v("hitSeq", hs);
  j.arr("hits");
  for (uint32_t h = hf; h < hs; ++h) {
    Hit & x = S.hits[h % HIT_RING];
    if (h != hf) j.s += ',';
    j.s += '['; j.s += String(x.mhz, 3); j.s += ','; j.s += x.width; j.s += ','; j.s += x.peakDbm; j.s += ','; j.s += x.noiseDbm; j.s += ',';
    j.s += (unsigned long)x.epoch; j.s += ','; j.s += (unsigned long)((millis() - x.atMs) / 1000); j.s += ']';
  }
  j.end(); j.first = false;
  j.close();
  sendJson(j);
}

static void handleListen()
{
  using namespace rf;
  uint32_t tFrom = arg("t").toInt();
  J j; j.s.reserve(8192);
  std::lock_guard<std::mutex> lk(gMx);
  Listen & L = *gListen;
  j.open();
  j.str("mode", modeName(mode()));
  j.v("mhz", L.mhz, 3); j.v("now", L.now); j.v("noise", L.noise); j.v("peak", L.peak); j.v("thr", gSet.threshDb);
  uint32_t el = millis() - L.startedAt;
  j.v("elapsed", (unsigned long)el); j.v("bursts", L.bursts); j.v("busyMs", L.busyMs);
  j.v("gapAvg", L.gapN ? (float)(L.gapSum / L.gapN) : NAN, 0); j.v("gapMin", L.gapN ? (int)L.gapMin : 0); j.v("gapMax", (int)L.gapMax);
  j.arr("hist"); for (int i = 0; i < 8; ++i) { if (i) j.s += ','; j.s += L.hist[i]; } j.end();
  j.arr("recent");
  for (int i = 0; i < L.recentN; ++i) {
    Burst & b = L.recent[(L.recentHead - 1 - i + 48) % 48];
    if (i) j.s += ','; j.s += '['; j.s += (unsigned long)((millis() - b.atMs)); j.s += ','; j.s += b.lenMs; j.s += ','; j.s += b.peakDbm; j.s += ']';
  }
  j.end();
  uint32_t ts = L.traceSeq; uint32_t tf = (tFrom > ts || ts - tFrom > 400) ? (ts > 400 ? ts - 400 : 0) : tFrom;
  j.v("tSeq", ts);
  j.arr("trace");
  for (uint32_t t = tf; t < ts; ++t) { if (t != tf) j.s += ','; j.s += (int)lroundf(L.trace[(L.traceHead - (int)(ts - t) + 1600) % 400] * 10); }
  j.end();
  j.close();
  sendJson(j);
}

static void handleLink()
{
  using namespace rf;
  J j;
  std::lock_guard<std::mutex> lk(gMx);
  LinkStats & L = gLink;
  j.open();
  j.str("mode", modeName(mode()));
  j.v("sent", L.sent); j.v("replies", L.replies); j.v("timeouts", L.timeouts);
  j.v("upRssi", L.upRssi); j.v("upSnr", L.upSnr); j.v("dnRssi", L.dnRssi); j.v("dnSnr", L.dnSnr); j.v("rtt", (int)L.rtt);
  j.v("upMin", L.upMin); j.v("upMax", L.upMax); j.v("dnMin", L.dnMin); j.v("dnMax", L.dnMax);
  j.v("upAvg", L.replies ? (float)(L.upSum / L.replies) : NAN); j.v("dnAvg", L.replies ? (float)(L.dnSum / L.replies) : NAN);
  char id[8]; snprintf(id, sizeof(id), "%04X", L.peerId); j.str("peer", id); j.v("peerTx", (int)L.peerTx);
  j.v("answered", L.answered); j.v("pingRssi", L.lastPingRssi); j.v("pingSnr", L.lastPingSnr);
  j.v("pingAgo", L.lastPingMs ? (unsigned long)(millis() - L.lastPingMs) : 0UL);
  j.v("sens", loraSensitivity(gSet.loraSf, gSet.loraBwKHz)); j.v("snrLim", loraSnrLimit(gSet.loraSf));
  j.v("air", (int)loraAirtimeMs(gSet.loraSf, gSet.loraBwKHz, 16));
  j.arr("ring");
  for (int i = 0; i < L.ringN; ++i) {
    LinkSample & s = L.ring[(L.ringHead - L.ringN + i + 120) % 120];
    if (i) j.s += ',';
    j.s += '['; j.s += (unsigned long)s.seq; j.s += ','; j.s += s.ok ? 1 : 0; j.s += ',';
    j.s += s.upRssi10; j.s += ','; j.s += s.upSnr4; j.s += ','; j.s += s.dnRssi10; j.s += ','; j.s += s.dnSnr4; j.s += ','; j.s += s.rttMs; j.s += ']';
  }
  j.end();
  j.close();
  sendJson(j);
}

static void handleCount()
{
  using namespace rf;
  J j;
  std::lock_guard<std::mutex> lk(gMx);
  CountStats & C = gCount;
  j.open();
  j.str("mode", modeName(mode()));
  j.v("sent", C.sent); j.v("txFail", C.txFail); j.v("txMHz", C.txMHz, 3);
  j.v("heard", C.heard); j.v("lost", C.lost); j.v("bad", C.bad); j.v("rssi", C.rssi); j.v("snr", C.snr);
  j.v("rssiMin", C.rssiMin); j.v("rssiMax", C.rssiMax); j.v("rssiAvg", C.heard ? (float)(C.rssiSum / C.heard) : NAN);
  char id[8]; snprintf(id, sizeof(id), "%04X", C.from); j.str("from", id); j.v("fromDbm", (int)C.fromDbm);
  j.v("ago", C.lastHeardMs ? (unsigned long)(millis() - C.lastHeardMs) : 0UL);
  j.arr("recent");
  for (int i = 0; i < C.recentN; ++i) {
    CountPkt & p = C.recent[(C.recentHead - C.recentN + i + 60) % 60];
    if (i) j.s += ','; j.s += '['; j.s += (unsigned long)p.seq; j.s += ','; j.s += p.rssi; j.s += ','; j.s += p.snr; j.s += ','; j.s += String(p.mhz, 3); j.s += ']';
  }
  j.end();
  j.close();
  sendJson(j);
}

static void handleSurvey()
{
  J j; j.s.reserve(8192);
  j.open(); j.arr("points");
  for (auto & p : surveyPoints()) {
    j.open();
    j.v("n", p.n); j.v("t", p.epoch); j.v("lat", p.lat, 6); j.v("lon", p.lon, 6); j.v("hdop", p.hdop);
    j.str("label", p.label); j.str("note", p.note); j.str("mode", p.mode);
    j.v("nf", p.noise); j.v("pk", p.peak); j.v("pkf", p.peakMHz, 3); j.v("occ", p.occ);
    j.v("up", p.upRssi); j.v("upS", p.upSnr); j.v("dn", p.dnRssi); j.v("dnS", p.dnSnr); j.v("loss", p.loss);
    j.v("lf", p.lMHz, 3); j.v("bpm", p.lBpm); j.v("duty", p.lDuty, 2);
    j.close();
  }
  j.end(); j.first = false; j.close();
  sendJson(j);
}

static void handleCsv()
{
  File f = FFat.open(surveyCsvPath(), FILE_READ);
  if (!f) { s_srv.send(200, "text/csv", "n,time_utc\n"); return; }
  char nm[64]; time_t t = time(nullptr);
  if (t > 1600000000) { struct tm tm; gmtime_r(&t, &tm); strftime(nm, sizeof(nm), "attachment; filename=MeterScope-survey-%Y%m%d-%H%M.csv", &tm); }
  else strcpy(nm, "attachment; filename=MeterScope-survey.csv");
  s_srv.sendHeader("Content-Disposition", nm);
  s_srv.streamFile(f, "text/csv");
  f.close();
}

static void handleMode()
{
  String m = arg("m");
  rf::Mode md = rf::Mode::Off;
  if (m == "sweep") md = rf::Mode::Sweep; else if (m == "zoom") md = rf::Mode::Zoom; else if (m == "listen") md = rf::Mode::Listen;
  else if (m == "link") md = rf::Mode::Link; else if (m == "reply") md = rf::Mode::Reply; else if (m == "beacon") md = rf::Mode::Beacon;
  else if (m == "count") md = rf::Mode::Count;
  rf::setMode(md);
  sendOk();
}

// ------------------------------------------------------------------ firmware update
static bool s_otaOk = false;
static void otaUpload()
{
  HTTPUpload & u = s_srv.upload();
  if (u.status == UPLOAD_FILE_START) { rf::powerDown(); s_otaOk = Update.begin(UPDATE_SIZE_UNKNOWN); }
  else if (u.status == UPLOAD_FILE_WRITE) { if (s_otaOk && Update.write(u.buf, u.currentSize) != u.currentSize) s_otaOk = false; }
  else if (u.status == UPLOAD_FILE_END) { s_otaOk = s_otaOk && Update.end(true); }
}

// ------------------------------------------------------------------ start
// routes reachable over USB too: path -> handler
static std::vector<std::pair<String, std::function<void()>>> s_routes;
static void route(const char * path, HTTPMethod m, std::function<void()> fn)
{
  s_srv.on(path, m, fn);
  s_routes.push_back({ String(m == HTTP_GET ? "GET " : "POST ") + path, fn });
}

void webBegin()
{
  WiFi.persistent(false);
  bool sta = gDev.staSsid.length() > 0;
  WiFi.mode(sta ? WIFI_AP_STA : WIFI_AP);
  IPAddress ip(AP_IP), mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, ip, mask);
  WiFi.softAP(apName().c_str(), gDev.apPass.length() >= 8 ? gDev.apPass.c_str() : nullptr, 6, 0, 6);
  if (sta) WiFi.begin(gDev.staSsid.c_str(), gDev.staPass.c_str());
  WiFi.setSleep(false);
  s_dns.start(53, "*", ip);
  MDNS.begin("meterscope");
  MDNS.addService("http", "tcp", 80);

  s_srv.on("/", HTTP_GET, [] {
    s_srv.sendHeader("Content-Encoding", "gzip");
    s_srv.sendHeader("Cache-Control", "no-cache");
    s_srv.send_P(200, "text/html", (const char *)WEB_INDEX_GZ, WEB_INDEX_GZ_LEN);
  });
  route("/api/status", HTTP_GET, handleStatus);
  route("/api/spec", HTTP_GET, handleSpec);
  route("/api/listen", HTTP_GET, handleListen);
  route("/api/link", HTTP_GET, handleLink);
  route("/api/count", HTTP_GET, handleCount);
  route("/api/survey", HTTP_GET, handleSurvey);
  s_srv.on("/survey.csv", HTTP_GET, handleCsv);
  route("/api/mode", HTTP_POST, handleMode);
  route("/api/set", HTTP_POST, handleSet);
  route("/api/reset", HTTP_POST, [] { rf::resetStats(); sendOk(); });
  route("/api/mark", HTTP_POST, [] {
    uint32_t n = surveyMark(arg("label").c_str(), arg("note").c_str());
    sendRaw(String("{\"ok\":true,\"n\":") + n + "}");
  });
  route("/api/survey/clear", HTTP_POST, [] { surveyClear(); sendOk(); });
  route("/api/survey/del", HTTP_POST, [] { surveyDelete(arg("n").toInt()); sendOk(); });
  route("/api/time", HTTP_POST, [] {          // the phone's clock, when there's no GPS or internet
    uint32_t e = arg("epoch").toInt();
    if (e > 1600000000 && time(nullptr) < 1600000000) { struct timeval tv = { (time_t)e, 0 }; settimeofday(&tv, nullptr); }
    sendOk();
  });
  route("/api/ota/begin", HTTP_POST, [] { sendRaw(updChunkBegin(arg("size").toInt(), arg("md5")) ? "{\"ok\":true}" : "{\"ok\":false}"); });
  route("/api/ota/chunk", HTTP_POST, [] { sendRaw(updChunkWrite(arg("d")) ? "{\"ok\":true}" : "{\"ok\":false}"); });
  route("/api/ota/end", HTTP_POST, [] { bool ok = updChunkEnd(); sendRaw(String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":\"" + gUpd.msg + "\"}"); });
  route("/api/update/check", HTTP_POST, [] { String v = updCheckOnline(); sendRaw(v.length() ? v : String("{\"offline\":true}")); });
  route("/api/update/install", HTTP_POST, [] { sendRaw(updInstallOnline() ? "{\"ok\":true}" : "{\"ok\":false}"); });
  route("/api/reboot", HTTP_POST, [] { sendOk(); delay(300); ESP.restart(); });
  s_srv.on("/api/ota", HTTP_POST, [] {
    s_srv.send(200, "application/json", s_otaOk ? "{\"ok\":true}" : "{\"ok\":false}");
    delay(500); ESP.restart();
  }, otaUpload);
  // captive portal: anything else goes to the dashboard
  s_srv.onNotFound([] {
    s_srv.sendHeader("Location", String("http://") + ipText() + "/");
    s_srv.send(302, "text/plain", "");
  });
  s_srv.begin();
}

// ---- USB: a laptop sends "MS GET /api/spec?wf=12" (or POST) one per line; the answer comes back as "MS" + JSON
static String urlDecode(const String & v)
{
  String o; o.reserve(v.length());
  for (size_t i = 0; i < v.length(); ++i) {
    char c = v[i];
    if (c == '+') o += ' ';
    else if (c == '%' && i + 2 < v.length()) { o += (char)strtol(v.substring(i + 1, i + 3).c_str(), nullptr, 16); i += 2; }
    else o += c;
  }
  return o;
}
static void usbRequest(const String & line)
{
  int sp = line.indexOf(' ', 3);
  if (sp < 0) return;
  String method = line.substring(3, sp), rest = line.substring(sp + 1), path = rest, q;
  int qm = rest.indexOf('?'); if (qm >= 0) { path = rest.substring(0, qm); q = rest.substring(qm + 1); }
  s_usbArgs.clear();
  while (q.length()) {
    int amp = q.indexOf('&'); String kv = amp < 0 ? q : q.substring(0, amp); q = amp < 0 ? String() : q.substring(amp + 1);
    int eq = kv.indexOf('='); s_usbArgs.push_back({ urlDecode(eq < 0 ? kv : kv.substring(0, eq)), eq < 0 ? String() : urlDecode(kv.substring(eq + 1)) });
  }
  String key = method + " " + path;
  s_usb = true; s_usbOut = "{\"ok\":false,\"err\":\"unknown\"}";
  for (auto & r : s_routes) if (r.first == key) { r.second(); break; }
  s_usb = false;
  Serial.print("MS"); Serial.print(s_usbOut); Serial.print('\n');
  gUsbLastMs = millis();
}
static void serialLoop()
{
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (buf.startsWith("MS ")) usbRequest(buf); buf = ""; }
    else if (buf.length() < 8192) buf += c;
  }
}

void webLoop()
{
  s_dns.processNextRequest();
  s_srv.handleClient();
  serialLoop();
}
