// MeterScope - GNSS reader (from TidyOS Pro's GNSS code)
#include "board.h"
#include "gnss.h"
#include <mutex>
#include <sys/time.h>

static GnssFix s_g;
static std::mutex s_mx;
static HardwareSerial & s_ser = Serial1;

GnssFix gnssGet() { std::lock_guard<std::mutex> lk(s_mx); GnssFix c = s_g; if (c.fix && millis() - c.fixAtMs > 5000) c.fix = false; return c; }

static int hexv(char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }
static bool nmeaOk(const char * s)
{
  if (s[0] != '$') return false;
  const char * star = strchr(s, '*'); if (!star || hexv(star[1]) < 0 || hexv(star[2]) < 0) return false;
  uint8_t c = 0; for (const char * p = s + 1; p < star; ++p) c ^= (uint8_t)*p;
  return c == hexv(star[1]) * 16 + hexv(star[2]);
}
static int fields(char * s, char ** f, int max)
{
  int n = 0; f[n++] = s;
  for (char * p = s; *p && n < max; ++p) if (*p == ',' || *p == '*') { *p = 0; f[n++] = p + 1; }
  return n;
}
static double deg(const char * v, const char * h)
{
  if (!*v) return 0;
  double x = atof(v); int d = (int)(x / 100); double r = d + (x - d * 100) / 60.0;
  return (*h == 'S' || *h == 'W') ? -r : r;
}
static void parse(char * line)
{
  if (!nmeaOk(line)) return;
  char * f[24]; int n = fields(line, f, 24);
  const char * t = f[0] + 3;
  std::lock_guard<std::mutex> lk(s_mx);
  s_g.sentences++;
  if (!strncmp(t, "GGA", 3) && n > 9) {
    s_g.sats = atoi(f[7]); s_g.hdop = *f[8] ? atof(f[8]) : 99;
    if (atoi(f[6]) > 0) { s_g.lat = deg(f[2], f[3]); s_g.lon = deg(f[4], f[5]); s_g.altM = atof(f[9]); s_g.fix = true; s_g.fixAtMs = millis(); }
  } else if (!strncmp(t, "RMC", 3) && n > 9) {
    if (*f[2] == 'A') {
      s_g.speedKmh = atof(f[7]) * 1.852f; s_g.courseDeg = atof(f[8]);
      if (strlen(f[1]) >= 6 && strlen(f[9]) == 6 && time(nullptr) < 1700000000) {   // set the clock from the satellites
        struct tm tm = {};
        tm.tm_hour = (f[1][0]-'0')*10 + f[1][1]-'0'; tm.tm_min = (f[1][2]-'0')*10 + f[1][3]-'0'; tm.tm_sec = (f[1][4]-'0')*10 + f[1][5]-'0';
        tm.tm_mday = (f[9][0]-'0')*10 + f[9][1]-'0'; tm.tm_mon = (f[9][2]-'0')*10 + f[9][3]-'0' - 1; tm.tm_year = 100 + (f[9][4]-'0')*10 + f[9][5]-'0';
        setenv("TZ", "UTC0", 1); tzset();
        struct timeval tv = { mktime(&tm), 0 }; settimeofday(&tv, nullptr);
      }
    }
  } else if (!strncmp(t, "GSV", 3) && n > 3) {
    s_g.satsInView = atoi(f[3]);
  }
}
static void task(void *)
{
  char line[100]; int n = 0;
  for (;;) {
    while (s_ser.available()) {
      char c = s_ser.read();
      if (c == '\n' || c == '\r') { if (n) { line[n] = 0; parse(line); n = 0; } }
      else if (n < (int)sizeof(line) - 1) line[n++] = c; else n = 0;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
static bool listenFor(int baud, int rx, int tx, uint32_t ms)
{
  s_ser.end(); s_ser.begin(baud, SERIAL_8N1, rx, tx);
  uint32_t t0 = millis(); char buf[100]; int n = -1, good = 0;
  while (millis() - t0 < ms) {
    while (s_ser.available()) {
      char c = s_ser.read();
      if (c == '$') { buf[0] = '$'; n = 1; continue; }
      if (n < 0) continue;
      if (c == '\r' || c == '\n') { buf[n] = 0; if (nmeaOk(buf) && ++good >= 2) return true; n = -1; }
      else if (n < (int)sizeof(buf) - 1) buf[n++] = c; else n = -1;
    }
    delay(10);
  }
  return false;
}

bool gnssBegin()
{
#ifndef HAS_GNSS
  return false;
#else
  if (GNSS_EN >= 0)   { pinMode(GNSS_EN, OUTPUT); digitalWrite(GNSS_EN, LOW); }
  if (GNSS_WAKE >= 0) { pinMode(GNSS_WAKE, OUTPUT); digitalWrite(GNSS_WAKE, HIGH); }
  if (GNSS_RST >= 0)  { pinMode(GNSS_RST, OUTPUT); digitalWrite(GNSS_RST, LOW); delay(10); digitalWrite(GNSS_RST, HIGH); }
  delay(300);
  static const int combos[4][3] = { { 9600, GNSS_RX, GNSS_TX }, { 9600, GNSS_TX, GNSS_RX }, { 115200, GNSS_RX, GNSS_TX }, { 115200, GNSS_TX, GNSS_RX } };
  for (auto & c : combos) {
    if (listenFor(c[0], c[1], c[2], 2200)) {
      { std::lock_guard<std::mutex> lk(s_mx); s_g.present = true; s_g.baud = c[0]; }
      xTaskCreatePinnedToCore(task, "gnss", 4096, nullptr, 1, nullptr, 1);
      return true;
    }
  }
  s_ser.end();
  if (GNSS_EN >= 0) digitalWrite(GNSS_EN, HIGH);     // nothing there: power the header off
  return false;
#endif
}
