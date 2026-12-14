// MeterScope - firmware updates (see update.h)
#include "board.h"
#include "update.h"
#include "rf.h"
#include <Update.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <mbedtls/base64.h>

UpdState gUpd;
static size_t s_size = 0, s_written = 0;
static uint32_t s_restartAt = 0;
static void setMsg(const char * m) { strlcpy(gUpd.msg, m, sizeof(gUpd.msg)); }

bool updChunkBegin(size_t size, const String & md5)
{
  if (gUpd.busy && !s_size) return false;
  if (Update.isRunning()) Update.abort();
  rf::powerDown();
  gUpd = UpdState(); gUpd.busy = true; gUpd.pct = 0; setMsg("receiving");
  s_size = size; s_written = 0;
  if (!Update.begin(size, U_FLASH)) { gUpd.failed = true; gUpd.busy = false; setMsg("not enough room for this file"); return false; }
  if (md5.length() == 32) Update.setMD5(md5.c_str());
  return true;
}
bool updChunkWrite(const String & b64)
{
  if (!Update.isRunning()) return false;
  static uint8_t buf[6144];
  size_t n = 0;
  if (mbedtls_base64_decode(buf, sizeof(buf), &n, (const uint8_t *)b64.c_str(), b64.length()) != 0) { setMsg("bad chunk"); return false; }
  if (Update.write(buf, n) != n) { gUpd.failed = true; setMsg("flash write failed"); return false; }
  s_written += n; gUpd.pct = s_size ? (int)(s_written * 100 / s_size) : 0;
  return true;
}
bool updChunkEnd()
{
  bool ok = Update.isRunning() && Update.end(true);
  gUpd.busy = false; s_size = 0;
  if (ok) { gUpd.done = true; gUpd.pct = 100; setMsg("verified, restarting"); s_restartAt = millis() + 1500; }
  else { gUpd.failed = true; setMsg(Update.getError() == UPDATE_ERROR_MD5 ? "checksum didn't match: not installed" : "update didn't finish: not installed"); }
  return ok;
}

static bool online() { return WiFi.status() == WL_CONNECTED; }

String updCheckOnline()
{
  if (!online()) return "";
  WiFiClientSecure c; c.setInsecure();          // the download is checked against its MD5 instead
  HTTPClient h; h.setTimeout(8000);
  if (!h.begin(c, MS_UPDATE_URL "version.json")) return "";
  String body = h.GET() == 200 ? h.getString() : String();
  h.end();
  return body;
}

// tiny lookups in version.json: "files":{"v4":{"app":"...","md5":"...","size":123}}
static String field(const String & js, const String & board, const char * key)
{
  int b = js.indexOf("\"" + board + "\""); if (b < 0) return "";
  int k = js.indexOf(String("\"") + key + "\"", b); if (k < 0) return "";
  int c = js.indexOf(':', k) + 1; while (js[c] == ' ' || js[c] == '"') ++c;
  int e = c; while (e < (int)js.length() && js[e] != '"' && js[e] != ',' && js[e] != '}') ++e;
  return js.substring(c, e);
}

static void dlTask(void *)
{
  String js = updCheckOnline();
  String app = field(js, MS_BOARD_ID, "app"), md5 = field(js, MS_BOARD_ID, "md5");
  if (!app.length()) { gUpd.failed = true; gUpd.busy = false; setMsg("couldn't read version.json"); vTaskDelete(nullptr); }
  WiFiClientSecure c; c.setInsecure();
  HTTPClient h; h.setTimeout(15000);
  h.begin(c, String(MS_UPDATE_URL) + app);
  int code = h.GET(); int len = h.getSize();
  if (code != 200 || len <= 0) { gUpd.failed = true; gUpd.busy = false; snprintf(gUpd.msg, sizeof(gUpd.msg), "download failed (%d)", code); h.end(); vTaskDelete(nullptr); }
  rf::powerDown();
  if (!Update.begin(len)) { gUpd.failed = true; gUpd.busy = false; setMsg("not enough room"); h.end(); vTaskDelete(nullptr); }
  if (md5.length() == 32) Update.setMD5(md5.c_str());
  setMsg("downloading from GitHub");
  WiFiClient * s = h.getStreamPtr(); uint8_t buf[2048]; int got = 0; uint32_t last = millis();
  while (got < len && millis() - last < 20000) {
    size_t a = s->available();
    if (!a) { delay(5); continue; }
    int r = s->readBytes(buf, min(a, sizeof(buf)));
    if (r > 0) { if (Update.write(buf, r) != (size_t)r) break; got += r; gUpd.pct = got * 100 / len; last = millis(); }
  }
  h.end();
  if (got == len && Update.end(true)) { gUpd.done = true; gUpd.pct = 100; setMsg("verified, restarting"); s_restartAt = millis() + 1500; }
  else { if (Update.isRunning()) Update.abort(); gUpd.failed = true; setMsg("download didn't finish: not installed"); }
  gUpd.busy = false;
  vTaskDelete(nullptr);
}

bool updInstallOnline()
{
  if (!online() || gUpd.busy) return false;
  gUpd = UpdState(); gUpd.busy = true; gUpd.pct = 0; setMsg("checking GitHub");
  xTaskCreatePinnedToCore(dlTask, "upd", 12288, nullptr, 1, nullptr, 1);
  return true;
}

void updLoop() { if (s_restartAt && (int32_t)(millis() - s_restartAt) > 0) ESP.restart(); }
