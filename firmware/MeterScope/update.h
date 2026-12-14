// MeterScope - firmware updates
//   1. Chunked upload (/api/ota/begin, /chunk, /end): the browser fetches the new firmware from GitHub and
//      hands it to the board in pieces - works over Wi-Fi and over the USB cable. MD5-checked by the board.
//   2. Straight from GitHub: when the board has joined a network with internet, it downloads the update itself.
#pragma once
#include <Arduino.h>
struct UpdState { volatile int pct = -1; volatile bool busy = false, done = false, failed = false; char msg[80] = ""; };
extern UpdState gUpd;
bool   updChunkBegin(size_t size, const String & md5);
bool   updChunkWrite(const String & b64);
bool   updChunkEnd();                      // true = verified; the board restarts shortly after
String updCheckOnline();                   // version.json from GitHub, or "" (board has no internet)
bool   updInstallOnline();                 // starts the download in the background; progress in gUpd
void   updLoop();                          // restarts the board once an update is done
