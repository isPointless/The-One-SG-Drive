// SG64/SG98 drive PCB ("The One")
// Source: SG-PCB-V2 repo, V2/pcb/SG-PCB-V2_schematic.pdf (U3 = ESP32-S3-MINI-1-N8)
#pragma once

#define BOARD_NAME "SG64/98 Drive"
#define BOARD_PCB_VERSION "SG V2 PCB"   // shown in Menu > About and logged by the self-test

// ---- Start button + LED (CN1, 1.25-4P) ----
// All button/encoder inputs have external 10k pull-ups + RC debounce: firmware uses no internal pulls.
#define PIN_BTN             4   // GPIO4_BT_SW, RC-debounced, 10k pull-up, active low (RTC IO, deep-sleep wake pin)
#define PIN_BTN_LED         5   // GPIO5_BT_LED, drives Q2 (SS8050) low-side, high = on

// ---- Rotary encoder PEC11R-4215F-S0024 (SW1), RC-filtered with 10k pull-ups ----
#define PIN_ENC_A           6
#define PIN_ENC_B           7
#define PIN_ENC_BTN         8   // active low, RTC IO: also a deep-sleep wake pin
// 24 pulses / 24 detents: one full quadrature cycle (4 edges) per click.
// (The old SG98 board had a 15/30 encoder: 2 edges per click.)
#define ENC_COUNTS_PER_DETENT 4
// Set to -1 if turning the knob goes the wrong way.
#define ENC_DIRECTION       1

// ---- SPI display: 1.9" 170x320 ST7789 (SPI_DISPLAY, 8-pin) ----
// GPIO10..13 are the native FSPI IOMUX pins, so SPI2 runs without the GPIO matrix.
#define PIN_LCD_RST         9
#define PIN_LCD_CS          10
#define PIN_LCD_MOSI        11
#define PIN_LCD_CLK         12
#define PIN_LCD_DC          13  // net name GPIO13_LCD_MISO/DC
#define PIN_LCD_BL          14  // backlight, PWM
#define LCD_SPI_HOST        SPI2_HOST
#define LCD_SPI_HZ          (40 * 1000 * 1000)
#define LCD_WIDTH           320 // landscape
#define LCD_HEIGHT          170
#define LCD_SWAP_XY         true
#define LCD_MIRROR_X        true    // flip both mirrors to rotate the image 180 degrees
#define LCD_MIRROR_Y        false
#define LCD_GAP_X           0
#define LCD_GAP_Y           35      // 170-line panel sits in the middle of the 240-line ST7789 RAM
#define LCD_INVERT_COLORS   true    // IPS panel
#define LCD_BUF_LINES       34      // lines per DMA draw buffer (2 buffers)
#define LCD_CORNER_R        0       // square panel corners (the layout keeps its own bezel margins)

// ---- RS485 transceiver U1 (THVD2410) ----
#define PIN_RS485_TX        17  // -> D
#define PIN_RS485_RX        18  // <- R, 100k pull-up
#define PIN_RS485_DE        16  // DE and RE# tied together: high = transmit, low = receive.
                                // Driven by UART1 RTS in hardware RS485 half-duplex mode.
#define PIN_RS485_RE        -1  // no separate receiver-enable pin on this board (required for HW mode)

// ---- Strapping / USB (informational) ----
#define PIN_BOOT_STRAP      0
#define PIN_USB_DM          19
#define PIN_USB_DP          20

// ---- Board features (compile time: code for absent features is not built) ----
#define BOARD_WAKE_ENC_BTN    1     // encoder button is an RTC IO: it can wake from deep sleep
#define BOARD_SELFTEST        1     // factory self-test (and its RS485 pair test) on new boards
#define BOARD_SELFTEST_AUTO   1     // runs by itself at boot until the board has passed once
#define BOARD_STRONG_PULLUPS  1     // plain 10k pull-ups: the self-test checks them against the
                                    // internal pull-down
#define BOARD_BOOT_ANIMATION  1     // backlight starts off: the boot animation fades it in
#define BOARD_RS485_SWAP      1     // Advanced > RS485 lines (TSE): some TSE cables have A and B the other way
                                    // round on the USB-C pair (D+ / D-): RX/TX inverted, with a link test
#define BOARD_DEFAULT_DRIVE   0     // default drive type: 0 = TSE (see DriveType in drive/drive.h)

// ---- UI layout ----
#define UI_WHEEL_CX           150   // menu wheel centre, ~20 mm from the left edge of the panel
