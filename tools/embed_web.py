#!/usr/bin/env python3
"""MeterScope: gzips web/index.html into firmware/MeterScope/web_index.h (the board serves it as-is)."""
import gzip, os, sys
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
src = os.path.join(root, "web", "index.html")
dst = os.path.join(root, "firmware", "MeterScope", "web_index.h")
html = open(src, "rb").read()
# the board copy never runs the demo by default: it has live data
gz = gzip.compress(html, compresslevel=9, mtime=0)
out = ["// made by tools/embed_web.py from web/index.html - don't edit", "#pragma once", "#include <Arduino.h>",
       f"static const size_t WEB_INDEX_GZ_LEN = {len(gz)};", "static const uint8_t WEB_INDEX_GZ[] PROGMEM = {"]
for i in range(0, len(gz), 24):
    out.append("  " + ",".join(str(b) for b in gz[i:i+24]) + ",")
out.append("};")
open(dst, "w").write("\n".join(out) + "\n")
print(f"web_index.h: {len(html)} bytes -> {len(gz)} gzipped")
