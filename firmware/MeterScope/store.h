// MeterScope - device settings and the survey log (GPS-tagged readings, kept as CSV in the board's flash,
// and on the microSD card too when one is fitted)
#pragma once
#include <Arduino.h>
#include <vector>

struct DevSettings {
  String apSsid;              // blank = "MeterScope-XXXX"
  String apPass = "meterscope";
  String staSsid, staPass;    // join this network as well (optional)
  String tech;                // the tech's name / ID, written into every survey row
  String site;                // the job / work order / area
  int    autoLogSec = 0;      // 0 = off; else log a point every N seconds
  int    oledContrast = 200;
  bool   ledOn = true;
};
extern DevSettings gDev;
void devLoad();
void devSave();

struct SurveyPoint {
  uint32_t n, epoch, upSec;
  double lat, lon; float hdop; uint8_t sats;
  char label[24]; char note[40]; char mode[8];
  float noise, peak, peakMHz, occ;
  float upRssi, upSnr, dnRssi, dnSnr, loss;   // NAN when there was no link test
  float lMHz, lBpm, lDuty;                    // listen: frequency, bursts per minute, duty %
};

bool storageBegin();                          // FFat (+ SD on the V4)
bool sdMounted();
uint64_t flashFree(); uint64_t flashTotal();
uint64_t sdFree();    uint64_t sdTotal();
uint32_t surveyMark(const char * label, const char * note);   // takes a reading now; returns its number
const std::vector<SurveyPoint> & surveyPoints();
void surveyClear();
String surveyCsvPath();
bool surveyDelete(uint32_t n);
