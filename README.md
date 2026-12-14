<p align="center"><img src="docs/img/logo-512.png" width="120" alt="MeterScope logo"></p>

# MeterScope  ·  v1.1.0

**[Try it live](https://hardwaremack-prog.github.io/MeterScope/dashboard.html)** · **[Install from the web](https://hardwaremack-prog.github.io/MeterScope/)** · [Releases](https://github.com/hardwaremack-prog/MeterScope/releases) · [Changelog](CHANGELOG.md)

![MeterScope on a laptop](docs/img/spectrum-laptop.png)

**A 900 MHz field instrument for smart meter field techs and engineers.**
Runs on a **Heltec WiFi LoRa 32 V4** or a **Seeed XIAO ESP32S3 + Wio-SX1262**. Your phone is the screen: join the board's Wi-Fi and the dashboard opens. The board's OLED has a full button menu too, so it works without a phone.

Inspired by The Shelf and built on the radio engine from TidyOS Pro (Band Watch / Test Signal), with more precision, more tools and a proper instrument look.

**Install:** open the web flasher on this repo's GitHub Pages (`docs/index.html`) in Chrome or Edge, plug the board in, press Install.
**Try it without a board:** `docs/dashboard.html` runs the dashboard in demo mode.

## On a laptop (bigger screen, deeper data)

* **Over Wi-Fi:** join the hotspot and open http://10.1.1.250 — on a wide screen the dashboard switches to a lab layout: taller spectrum, a waterfall holding up to 400 sweeps, and the channel tables beside the plot.
* **Over the USB cable (no Wi-Fi needed):** open the dashboard from this repo's GitHub Pages in **Chrome or Edge**, plug the board in, press **Connect USB** and pick its port. Everything works the same, driven down the cable (the board answers one JSON request per line: `MS GET /api/spec?wf=0`).
* **Save CSV / Save image** on the Spectrum page export the current traces (avg, max, min, live, busy %) or a picture of the spectrum and waterfall. Survey CSV downloads work over USB too.

## What it does

| Tool | What you get |
|---|---|
| **Spectrum** | 902–928 MHz in 200 kHz channels (the Wi-SUN / AMI plan). Average, live, max hold and min hold traces, video averaging, noise floor, band occupancy, busy % per channel, colour waterfall, "signals heard" log, overlay of LoRaWAN / Meshtastic / Z-Wave channels. Tap anywhere to read it, then Zoom or Listen there. |
| **Zoom** | 0.4–6 MHz span with 25 / 50 / 100 kHz steps and a matching narrow receiver filter (down to ~23 kHz): a lower noise floor, the real shape of one transmitter, its −10 dB occupied bandwidth and channel power. |
| **Listen** | Parks on one frequency at full speed: RSSI trace every 5 ms, burst count, bursts per minute, duty cycle %, average / min / max gap, burst-length histogram. "Listen on strongest" from the OLED. |
| **Link test** | Two MeterScopes ping each other over LoRa (SF7–12, 125/250/500 kHz, 2–20 dBm). RSSI and SNR **both directions**, packet loss, round trip, fade margin against the receiver's sensitivity, and a plain-English verdict. |
| **Beacon / Count** | One-way test packets and a counter for loss, RSSI and SNR. Same packets as TidyOS Pro's Test Signal. |
| **Survey** | "Mark here" saves GPS + whatever is being measured (floor/peak, link both ways, burst rate) with a meter number and note. Auto-log every 10 s–5 min while walking. Map coloured by floor, peak or link strength. CSV download for Excel. Kept in flash and on the microSD. |
| **Calculators** | dBm / W / µV, free-space path loss, full link budget with LoRa sensitivity, Fresnel zone + earth bulge, distance from RSSI, coax loss, EIRP/ERP, LoRa airtime. |
| **Reference** | 902–928 MHz band map, RSSI / margin / SNR rules of thumb, step-by-step playbooks for "meter won't communicate" and "hunting interference", transmit rules, RF exposure. |
| **Settings** | Guided calibration against a known level, attenuator, cable loss, antenna gain, busy threshold, dwell, averaging, tech name and work order (written into the survey), Wi-Fi hotspot and joining a network, firmware update from the browser. |

## Updates

Settings → **Updates** shows the installed version and checks GitHub for a newer one. **Update from GitHub** installs it: the board downloads it itself when it has joined a network with internet, otherwise the browser fetches it and streams it over Wi-Fi or USB. Every update is MD5-checked (`docs/version.json`).

## Screens

| | |
|---|---|
| ![Link test](docs/img/link-test.png) | ![Survey](docs/img/survey.png) |
| ![Zoom](docs/img/zoom.png) | ![Listen](docs/img/listen.png) |

## OLED and buttons

* **Menu:** short press = next item, long press = open.
* **In a page:** short press = that page's action (reset holds, center zoom on the peak, listen on the strongest signal, mark a survey point…), long press = back to the menu.
* XIAO: the Wio's user button works as above; the BOOT button is "open / action", and a long press on it goes back.
* The screen follows the phone: start a link test on the dashboard and the OLED shows it.

## Wi-Fi

Hotspot **MeterScope-XXXX**, password **meterscope**, always at **http://10.1.1.250** (also `meterscope.local`). Any web address you type while connected goes to the dashboard. It can also join a network as well (Settings → Wi-Fi).

## Hardware notes

* **Heltec V4:** SX1262 + front end (GC1109 / KCT8103L): LNA on receive, about +11 dB on transmit (20 dBm at the connector). GNSS on the V4's GNSS header. microSD on GPIO 4 (CS) / 6 (MISO) / 47 (CLK) / 48 (MOSI) — the same wiring as TidyOS Pro. Battery % on the OLED and dashboard. White LED: slow blink while receiving, fast blink while transmitting.
* **XIAO ESP32S3 + Wio-SX1262:** radio on the board-to-board connector, optional SSD1306 on D4/D5, optional NMEA GPS on D6 (TX out) / D7 (RX in). Survey log kept in flash (about 2.9 MB).
* Readings are power at the antenna connector, corrected by the calibration settings. Calibrate against a signal generator or a reference unit for best accuracy. Above about −30 dBm the receiver can overload: the dashboard warns, fit an attenuator and enter it in Settings.

## Building

```
./build.sh            # both boards  (ONLY=v4 or ONLY=xiao for one)
```
Needs arduino-cli, the ESP32 Arduino core **2.0.17**, **RadioLib 7.1.2** and **U8g2**. `tools/embed_web.py` gzips `web/index.html` into the firmware. Output: `docs/firmware/meterscope-<board>.bin` (whole flash, for the web flasher) and `meterscope-<board>-app.bin` (for Settings → Update firmware).

Partitions: V4 16 MB = two 3 MB app slots + 9.9 MB log space. XIAO 8 MB = two 2.5 MB app slots + 2.9 MB.

## API (for scripts)

`GET /api/status · /api/spec?wf=&hits= · /api/listen?t= · /api/link · /api/count · /api/survey · /survey.csv`
`POST /api/mode?m=sweep|zoom|listen|link|reply|beacon|count|off · /api/set (any setting) · /api/reset · /api/mark?label=&note= · /api/survey/clear · /api/ota`

## Transmitting responsibly

Link and Beacon send short LoRa test packets at up to 20 dBm in the 902–928 MHz ISM band (FCC Part 15.247), with gaps between packets. AMI networks are critical infrastructure: use low power and short sessions, and stay off channels you can see are busy.
