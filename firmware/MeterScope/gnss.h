// MeterScope - GNSS (L76K-type module on the Heltec V4's GNSS header, or any NMEA module on the XIAO's D6/D7)
#pragma once
#include <Arduino.h>

struct GnssFix {
  bool present = false, fix = false;
  double lat = 0, lon = 0;
  float altM = 0, hdop = 99, speedKmh = 0, courseDeg = 0;
  int sats = 0, satsInView = 0;
  uint32_t fixAtMs = 0, sentences = 0;
  int baud = 0;
};

bool    gnssBegin();          // looks for a module; true if NMEA is coming in
GnssFix gnssGet();            // a copy, safe from any task
