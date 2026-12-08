// SG98 remote control PCB V1 (REV0A, "LL RS485 Grind Controller")
// Source: SG-PCB-V2 repo, V1/pcb/SG-PCB-V1_schematic.pdf (U18 = ESP32-S3-WROOM-1-N8)
// Pinout as used by the original V1 firmware (LingLong-SG98-Remote-control).
#pragma once

#define BOARD_NAME "SG98 Remote V1"
#define BOARD_PCB_VERSION "SG V1 PCB"   // shown in Menu > About

// ---- Start button + LED (J1 / BTN1) ----
// Inputs have external pull-ups + RC networks: internal pull-ups must stay OFF on this board
// (the firmware never enables them on any input).
#define PIN_BTN             4   // active low, RTC IO: the deep-sleep wake pin
#define PIN_BTN_LED         5   // drives Q1 low-side, high = on

// ---- Rotary encoder EC11E15244G1 (SW3): 15 pulses / 30 detents ----
#define PIN_ENC_A           41
#define PIN_ENC_B           40
#define PIN_ENC_BTN         42  // active low; not an RTC IO, so it cannot wake the controller
#define ENC_COUNTS_PER_DETENT 2 // full-quadrature counting: 2 counts per click
#define ENC_DIRECTION       1   // same sense as the original V1 firmware

// ---- SPI display: 1.69" 240x280 ST7789 (8-pin header SPI_DISPLAY), used in landscape ----
// Module pin order GND VCC SCL SDA RES DC CS BLK.
#define PIN_LCD_CLK         10
#define PIN_LCD_MOSI        11
#define PIN_LCD_RST         12
#define PIN_LCD_DC          13
#define PIN_LCD_CS          14
#define PIN_LCD_BL          21  // backlight, PWM (has a pull-up: on until the firmware drives it)
#define LCD_SPI_HOST        SPI2_HOST
#define LCD_SPI_HZ          (40 * 1000 * 1000)
#define LCD_WIDTH           280 // landscape
#define LCD_HEIGHT          240
#define LCD_SWAP_XY         true
#define LCD_MIRROR_X        false   // landscape; flip both mirrors to rotate the image 180 degrees
#define LCD_MIRROR_Y        true
#define LCD_GAP_X           20      // 280-line panel sits in the middle of the 320-line ST7789 RAM
#define LCD_GAP_Y           0
#define LCD_INVERT_COLORS   true    // IPS panel
#define LCD_BUF_LINES       34      // lines per DMA draw buffer (2 buffers)
#define LCD_CORNER_R        40      // rounded panel corners (radius in px, estimate): text keeps clear.
                                    // Check: the self-test display frame follows this radius; its
                                    // corners must be fully visible and touch the screen's corners.

// ---- RS485 transceiver U6 (MAX3485) ----
#define PIN_RS485_TX        17  // -> DI
#define PIN_RS485_RX        18  // <- RO
#define PIN_RS485_DE        16  // DE: driven by UART1 RTS in hardware RS485 half-duplex mode
#define PIN_RS485_RE        15  // nRE: separate pin; the same RTS signal is routed here too
                                // (GPIO matrix), so it behaves like DE and nRE tied together

// ---- Strapping / USB (informational) ----
#define PIN_BOOT_STRAP      0
#define PIN_USB_DM          19
#define PIN_USB_DP          20

// ---- Board features (compile time: code for absent features is not built) ----
#define BOARD_WAKE_ENC_BTN    0     // only START wakes the controller from deep sleep
#define BOARD_SELFTEST        1     // self-test available (Menu > About, or START + knob at power-on)
#define BOARD_SELFTEST_AUTO   0     // ...but never started by itself: V1 boards are already in use
#define BOARD_STRONG_PULLUPS  0     // pull-ups sit behind series resistors: the self-test only checks
                                    // that each input rests high (no internal pull-down test)
#define BOARD_BOOT_ANIMATION  0     // backlight pulled up at power-on: no fade-in animation
#define BOARD_RS485_SWAP      0     // no "RS485 lines" setting: the V1 board has its own drive cable
#define BOARD_DEFAULT_DRIVE   1     // default drive type: 1 = JMC

// ---- UI layout ----
#define UI_WHEEL_CX           131   // menu wheel centre (same proportion as on the V2 panel)
