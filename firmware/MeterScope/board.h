// MeterScope - board pins (from TidyOS Pro's proven layouts)
#pragma once
#include <Arduino.h>

#define MS_NAME    "MeterScope"
#define MS_VERSION "1.1.0"
#define MS_UPDATE_URL "https://hardwaremack-prog.github.io/MeterScope/"   // version.json + firmware/ live here (GitHub Pages)

#if defined(MS_HELTEC_V4)
  #define MS_BOARD   "Heltec V4"
  #define MS_BOARD_ID "v4"
  // SX1262
  #define LORA_NSS   8
  #define LORA_SCK   9
  #define LORA_MOSI  10
  #define LORA_MISO  11
  #define LORA_RST   12
  #define LORA_BUSY  13
  #define LORA_DIO1  14
  // RF front end (GC1109 on V4.2, KCT8103L on V4.3): LNA on receive, PA on transmit (~+11 dB)
  #define HAS_FEM    1
  #define FEM_POWER  7
  #define FEM_EN     2
  #define FEM_CPS    46
  #define FEM_CTX    5
  #define FEM_GAIN_DB 11
  // OLED 128x64 SSD1306 (built in)
  #define OLED_SDA   17
  #define OLED_SCL   18
  #define OLED_RST   21
  #define PIN_VEXT   36      // LOW = OLED / Vext on
  #define PIN_BTN_A  0       // PRG
  #define PIN_BTN_B  -1
  #define PIN_LED    35
  #define PIN_VBAT   1
  #define PIN_ADC_CTRL 37
  // GNSS header (L76K-type)
  #define HAS_GNSS   1
  #define GNSS_RX    39
  #define GNSS_TX    38
  #define GNSS_EN    34      // LOW = powered
  #define GNSS_RST   42
  #define GNSS_WAKE  40
  // microSD (SPI, its own bus)
  #define HAS_SD     1
  #define SD_CS      4
  #define SD_MISO    6
  #define SD_CLK     47
  #define SD_MOSI    48
  #define TX_MAX_DBM 20      // at the antenna connector (chip 9 dBm + front end)
  #define TX_MIN_DBM 2
#elif defined(MS_XIAO)
  #define MS_BOARD   "XIAO ESP32S3"
  #define MS_BOARD_ID "xiao"
  // Wio-SX1262 on the board-to-board connector
  #define LORA_NSS   41
  #define LORA_SCK   7
  #define LORA_MOSI  9
  #define LORA_MISO  8
  #define LORA_RST   42
  #define LORA_BUSY  40
  #define LORA_DIO1  39
  #define LORA_RXEN  38
  #define FEM_GAIN_DB 0
  // optional plug-in SSD1306 on D4 / D5
  #define OLED_SDA   5
  #define OLED_SCL   6
  #define OLED_RST   255
  #define PIN_BTN_A  21      // Wio-SX1262 user button
  #define PIN_BTN_B  0       // XIAO BOOT button
  #define PIN_LED    -1
  // GNSS: optional module on D6 (TX out of XIAO, GPIO 43) / D7 (RX into XIAO, GPIO 44)
  #define HAS_GNSS   1
  #define GNSS_RX    44
  #define GNSS_TX    43
  #define GNSS_EN    -1
  #define GNSS_RST   -1
  #define GNSS_WAKE  -1
  #define TX_MAX_DBM 20
  #define TX_MIN_DBM -9
#else
  #error "Build with -DMS_HELTEC_V4 or -DMS_XIAO"
#endif

#define AP_IP      10,1,1,250
