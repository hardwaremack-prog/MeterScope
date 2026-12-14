// MeterScope - the OLED (128x64) and its button menu
//   Menu:   short press = next item, long press = open
//   A page: short press = that page's action, long press = back to the menu
//   (XIAO: the BOOT button is "open / action", a long press on it = back)
#pragma once
void uiBegin();
void uiLoop();       // ~30 times a second from the main loop
