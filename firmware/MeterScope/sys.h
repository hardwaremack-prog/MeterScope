// MeterScope - small system helpers shared by the screen and the web pages
#pragma once
#include <Arduino.h>
int   batteryPct();           // -1 = no battery reading (USB / XIAO)
float batteryV();
void  batteryRead();          // every few seconds
String apName();
String ipText();
int   wifiClients();
extern volatile uint32_t gWebHits;
extern volatile uint32_t gUsbLastMs;        // last request from a laptop over USB
inline bool usbActive() { return gUsbLastMs && millis() - gUsbLastMs < 4000; }
extern volatile float gLastSweepPeakMHz;   // strongest signal of the last full-band sweep
extern volatile int gUiPageReq;            // the web asking the screen to show a page (-1 none)
