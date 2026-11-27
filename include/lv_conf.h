// LVGL 8.4 configuration - kept minimal. Anything not set here uses the LVGL default.
#ifndef LV_CONF_H
#define LV_CONF_H

// 16-bit colour, bytes swapped for the SPI panel
#define LV_COLOR_DEPTH 16
#define LV_COLOR_16_SWAP 1

// LVGL's own heap for widgets (the frame buffers are allocated separately)
#define LV_MEM_CUSTOM 0
#define LV_MEM_SIZE (32U * 1024U)

// Redraw at most every 20 ms (50 Hz)
#define LV_DISP_DEF_REFR_PERIOD 20

// Tick from Arduino millis()
#define LV_TICK_CUSTOM 1
#define LV_TICK_CUSTOM_INCLUDE "Arduino.h"
#define LV_TICK_CUSTOM_SYS_TIME_EXPR (millis())

#define LV_USE_LOG 0
#define LV_USE_ASSERT_NULL 1
#define LV_USE_ASSERT_MALLOC 1
#define LV_USE_ASSERT_STYLE 0
#define LV_USE_ASSERT_OBJ 0
#define LV_USE_PERF_MONITOR 0
#define LV_USE_MEM_MONITOR 0

// No theme: every style is set explicitly in display.cpp, so nothing animates
#define LV_USE_THEME_DEFAULT 0
#define LV_USE_THEME_BASIC 0
#define LV_USE_THEME_MONO 0

// Fonts used by the UI
#define LV_FONT_MONTSERRAT_12 1
#define LV_FONT_MONTSERRAT_14 1
#define LV_FONT_MONTSERRAT_16 1
#define LV_FONT_MONTSERRAT_20 1
#define LV_FONT_MONTSERRAT_24 1
#define LV_FONT_MONTSERRAT_48 1
#define LV_FONT_DEFAULT &lv_font_montserrat_14

// Widgets used: obj, label, arc (+ canvas/img for the QR code). Everything else off to keep the build lean.
#define LV_USE_ARC 1
#define LV_USE_LABEL 1
#define LV_USE_BAR 0
#define LV_USE_BTN 0
#define LV_USE_BTNMATRIX 0
#define LV_USE_CANVAS 1   // needed by the QR code
#define LV_USE_CHECKBOX 0
#define LV_USE_DROPDOWN 0
#define LV_USE_IMG 1      // needed by the canvas (QR code)
#define LV_USE_LINE 0
#define LV_USE_ROLLER 0
#define LV_USE_SLIDER 0
#define LV_USE_SWITCH 0
#define LV_USE_TEXTAREA 0
#define LV_USE_TABLE 0

// Extra widgets (lv_extra) off
#define LV_USE_ANIMIMG 0
#define LV_USE_CALENDAR 0
#define LV_USE_CHART 0
#define LV_USE_COLORWHEEL 0
#define LV_USE_IMGBTN 0
#define LV_USE_KEYBOARD 0
#define LV_USE_LED 0
#define LV_USE_LIST 0
#define LV_USE_MENU 0
#define LV_USE_METER 0
#define LV_USE_MSGBOX 0
#define LV_USE_SPAN 0
#define LV_USE_SPINBOX 0
#define LV_USE_SPINNER 0
#define LV_USE_TABVIEW 0
#define LV_USE_TILEVIEW 0
#define LV_USE_WIN 0
#define LV_USE_GRID 0

// QR code (Menu > Manual)
#define LV_USE_QRCODE 1

#endif
