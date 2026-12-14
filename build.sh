#!/usr/bin/env bash
# MeterScope - builds the firmware for the Heltec V4 and the XIAO ESP32S3 + Wio-SX1262 and packages it
# for the web flasher (docs/). Needs arduino-cli, the esp32 core 2.0.17, RadioLib 7.1.2 and U8g2.
#   ONLY=v4 or ONLY=xiao builds one board.
set -euo pipefail
cd "$(dirname "$0")"
python3 tools/embed_web.py
VER=$(sed -n 's/^#define MS_VERSION "\(.*\)"/\1/p' firmware/MeterScope/board.h)
B=${BUILD:-build}; mkdir -p "$B" docs/firmware
CORE="$HOME/Arduino/hardware/espressif/esp32"
TP=()
if [ -d "$CORE/tools/xtensa-esp32s3-elf" ]; then
  TP=(--build-property "runtime.tools.esptool_py.path=$CORE/tools/esptool"
      --build-property "runtime.tools.xtensa-esp32s3-elf-gcc.path=$CORE/tools/xtensa-esp32s3-elf"
      --build-property "runtime.tools.xtensa-esp32-elf-gcc.path=$CORE/tools/xtensa-esp32-elf")
  command -v ctags >/dev/null && TP+=(--build-property "runtime.tools.ctags.path=$(dirname "$(command -v ctags)")")
fi
ESPTOOL="python3 $CORE/tools/esptool/esptool.py"; [ -f "$CORE/tools/esptool/esptool.py" ] || ESPTOOL="esptool.py"
for v in ${ONLY:-v4 xiao}; do
  S="$B/src-$v/MeterScope"; rm -rf "$B/src-$v" "$B/b-$v/MeterScope.ino.bin"; mkdir -p "$S"; cp firmware/MeterScope/*.{ino,cpp,h} "$S/"
  if [ $v = v4 ]; then
    cp firmware/MeterScope/partitions-16mb.csv "$S/partitions.csv"
    F="espressif:esp32:esp32s3:FlashSize=16M,FlashMode=qio,PSRAM=enabled,USBMode=hwcdc,CDCOnBoot=cdc,CPUFreq=240"
    X="-DMS_HELTEC_V4"; MAX=3145728; FS=16MB
  else
    cp firmware/MeterScope/partitions-8mb.csv "$S/partitions.csv"
    F="espressif:esp32:esp32s3:FlashSize=8M,FlashMode=qio,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=cdc,CPUFreq=240"
    X="-DMS_XIAO"; MAX=2621440; FS=8MB
  fi
  arduino-cli compile --fqbn "$F" ${TP[@]+"${TP[@]}"} --build-property "compiler.cpp.extra_flags=$X" \
    --build-property "upload.maximum_size=$MAX" --build-path "$B/b-$v" "$S" 2>&1 | grep -v "^Error initializing\|Downloading index" || true
  [ -f "$B/b-$v/MeterScope.ino.bin" ] || { echo "build failed: $v"; exit 1; }
  O="$B/b-$v/MeterScope.ino"
  cp "$O.bin" "docs/firmware/meterscope-$v-app.bin"
  $ESPTOOL --chip esp32s3 merge_bin -o "docs/firmware/meterscope-$v.bin" --flash_mode dio --flash_freq 80m --flash_size $FS \
    0x0 "$O.bootloader.bin" 0x8000 "$O.partitions.bin" 0xe000 "$CORE/tools/partitions/boot_app0.bin" 0x10000 "$O.bin" >/dev/null
  echo "== $v: $(stat -c%s "$O.bin") byte app, docs/firmware/meterscope-$v.bin"
done
# version.json: what the dashboard's "Update from GitHub" and the board itself compare against
python3 - "$VER" <<'PY'
import hashlib, json, os, sys, datetime
v = sys.argv[1]; files = {}
for b in ("v4", "xiao"):
    p = f"docs/firmware/meterscope-{b}-app.bin"
    if os.path.exists(p):
        d = open(p, "rb").read()
        files[b] = {"app": f"firmware/meterscope-{b}-app.bin", "full": f"firmware/meterscope-{b}.bin", "md5": hashlib.md5(d).hexdigest(), "size": len(d)}
notes = open("CHANGELOG.md").read().split("\n## ")[1].split("\n", 1)[1].strip() if os.path.exists("CHANGELOG.md") else ""
json.dump({"name": "MeterScope", "version": v, "date": datetime.date.today().isoformat(), "notes": notes, "files": files}, open("docs/version.json", "w"), indent=2)
print("docs/version.json:", v)
PY
for v in v4 xiao; do
  [ $v = v4 ] && N="Heltec V4" || N="Seeed XIAO ESP32S3 + Wio-SX1262"
  cat > docs/manifest-$v.json <<J
{
  "name": "MeterScope for $N",
  "version": "$VER",
  "new_install_prompt_erase": true,
  "builds": [ { "chipFamily": "ESP32-S3", "parts": [ { "path": "firmware/meterscope-$v.bin", "offset": 0 } ] } ]
}
J
done
