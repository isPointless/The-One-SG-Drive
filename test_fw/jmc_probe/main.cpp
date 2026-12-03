// TOOL - JMC register prober (env: tool-jmc-probe-v1, SG PCB V1). Separate firmware, never part of
// the grinder build. Guide for users: docs/jmc-guide/3-probe.md (developer notes: docs/JMC_PROBE.md)
//
// Finds out which Modbus registers the JMC drive (original SG98) answers to, and which of them
// accept a write. Nothing is tuned and nothing is changed:
//   1. READ scan: every address on its own (function 03, one register; a 2-register read is
//      tried as well where a 32-bit object is likely). Each address ends up as one of:
//        value     the drive answered with a value
//        EXC nn    the drive answered with a Modbus exception (refused)
//        silent    no answer at all within the reply timeout
//        LATE      no answer in time, but bytes came later (drive slower than the timeout)
//        BAD       an answer that is damaged (CRC, wrong length) - printed as hex
//      The addresses that answered with a value are kept in flash, for the write test.
//   2. WRITE-BACK test: every address that answered is written with the value it just
//      returned, so the drive's setting stays the same. Tried with function 06 (single
//      register) and 0x10 (multiple registers, 1 or 2 of them). Read back afterwards to check.
//      Never written: the CiA402 control word 0x6040 and the CiA301 save/restore objects 0x1010
//      and 0x1011.
//   Quick probe: ~50 key registers, read once with the current framing and once with 8N2.
//   Everything scan ('a'): every address 0x0000..0xFFFF with a 50 ms timeout, late replies read
//      again with 500 ms, then function 04 (read input registers) on every address that answered
//      and on the key registers. Reads only; 'w' can follow on its results.
//
// Start: press START, or type 's' in the serial monitor (115200). START again (or 'x') stops.
// Every line of the log is also meant to be pasted somewhere: one result per line, CSV at the end.
// Everything a run prints is also saved on the board (the unused "spiffs" flash partition, never
// NVS: the grinder's settings stay untouched), so a dropped USB connection loses nothing:
// 'd' prints the saved log again, 'c' the results table.
#include <Arduino.h>
#include <LittleFS.h>
#include <lvgl.h>
#include "boards/board.h"
#include "lcd.h"
#include "rs485_dir.h"
#include "ui_safe.h"

#ifndef BOARD_SG_V1
#error "The JMC probe is for the SG PCB V1 only (env: tool-jmc-probe-v1)"
#endif

namespace {

// ================================================================ saved log ====

constexpr const char* LOG_PATH = "/probe.log";
constexpr const char* HITS_PATH = "/hits.bin";
constexpr size_t LOG_MAX = 800 * 1024;   // the partition is 896 KB
bool fsOk = false;
File logFile;                            // open while a probe runs

// Serial, plus the saved log while a probe runs
class Tee : public Print {
public:
    bool full = false;
    size_t write(uint8_t c) override { return write(&c, 1); }
    size_t write(const uint8_t* b, size_t n) override {
        Serial.write(b, n);
        if(logFile) {
            if(logFile.size() + n < LOG_MAX) logFile.write(b, n);
            else if(!full) {
                full = true;
                Serial.println("\n!! the saved log is full: from here on the output is only on serial ('e' clears it)");
            }
        }
        return n;
    }
};
Tee out;

void flushLog() {
    if(logFile) logFile.flush();
}

// ================================================================ settings ====

struct Framing { uint32_t cfg; const char* name; uint8_t bits; };   // bits per character
const Framing FRAMINGS[] = {
    {SERIAL_8N1, "8N1", 10}, {SERIAL_8N2, "8N2", 11}, {SERIAL_8E1, "8E1", 11}, {SERIAL_8O1, "8O1", 11},
};
constexpr uint8_t FRAMING_COUNT = sizeof(FRAMINGS) / sizeof(FRAMINGS[0]);
const uint32_t BAUDS[] = {9600, 19200, 38400, 57600, 115200};
constexpr uint8_t BAUD_COUNT = sizeof(BAUDS) / sizeof(BAUDS[0]);
const uint16_t TIMEOUTS[] = {250, 500, 1000, 100};
constexpr uint8_t TIMEOUT_COUNT = sizeof(TIMEOUTS) / sizeof(TIMEOUTS[0]);

uint8_t framingIdx = 0;   // 9600 8N1, slave 1: what the grinder firmware uses
uint8_t baudIdx = 0;
uint8_t timeoutIdx = 0;
constexpr uint8_t SLAVE = 1;
constexpr uint16_t GAP_MS = 10;           // quiet line before each request (as the app)
constexpr uint16_t WRITE_PAUSE_MS = 60;   // after each write: some go to the drive's EEPROM
bool verbose = false;

// Everything scan ('a'): every address 0x0000..0xFFFF, so a short reply timeout and the Modbus
// minimum gap. Addresses that answer after the short timeout (LATE) are read again at the end
// with LATE_RECHECK_MS, so a timeout that turns out too short costs seconds, not registers.
constexpr uint16_t ALL_TIMEOUT_MS = 50;
constexpr uint16_t ALL_GAP_MS = 4;          // 3.5 characters at 9600 8N1 = 3.6 ms
constexpr uint16_t LATE_RECHECK_MS = 500;
uint16_t timeoutOverride = 0;               // 0 = the 't' setting
uint16_t gapOverride = 0;                   // 0 = GAP_MS
uint16_t timeoutMs() { return timeoutOverride ? timeoutOverride : TIMEOUTS[timeoutIdx]; }
uint16_t gapMs() { return gapOverride ? gapOverride : GAP_MS; }

// Address ranges of the read scan. One address at a time, never a block.
struct Range { uint16_t from, to; const char* what; };
const Range READ_RANGES[] = {
    {0x2000, 0x2FFF, "parameters, hex scheme 0x2GII (P05-10 = 0x2510)"},
    {0, 999, "parameters, decimal scheme (P05-10 = 510)"},
    {2100, 2199, "monitor values, decimal 21xx (d13 = 2113)"},
    {0x1000, 0x10FF, "CiA301 objects (0x10xx)"},
    {0x6000, 0x60FF, "CiA402 objects (0x60xx)"},
};
// The everything scan: all of 0x0000..0xFFFF, in address order, labelled by what may live there
const Range ALL_RANGES[] = {
    {0x0000, 0x03E7, "0..999: parameters, decimal scheme (P05-10 = 510)"},
    {0x03E8, 0x0833, "1000..2099: binary scheme without 0x2000? (P05-10 = 0x050A = 1290)"},
    {0x0834, 0x0897, "2100..2199: monitor values (JAND manual: 2114 = actual speed)"},
    {0x0898, 0x0FFF, "2200..4095: rest of the low area"},
    {0x1000, 0x1FFF, "CiA301 communication objects (0x1010 Save, 0x1018 identity, 0x16xx/0x1Axx PDO maps)"},
    {0x2000, 0x2FFF, "parameters, hex scheme 0x2GII (P05-10 = 0x2510; binary 0x250A / sub-index 0x250B)"},
    {0x3000, 0x5FFF, "manufacturer area, nothing known"},
    {0x6000, 0x6FFF, "CiA402 objects (0x6040.., 0x6502 supported modes)"},
    {0x7000, 0xFFFF, "the rest"},
};

// Silent CiA objects get a 2-register read too (a 32-bit object may only answer that).
// Only the two blocks where known objects live: everywhere it would double the scan time.
bool ciaObject(uint32_t a) { return (a >= 0x1000 && a <= 0x10FF) || (a >= 0x6000 && a <= 0x60FF); }

// Quick probe: the registers that matter for tuning and the swing question
struct Key { uint16_t addr; uint8_t regs; const char* what; };
const Key KEYS[] = {
    {0x6041, 1, "status word"},
    {0x6040, 1, "control word"},
    {0x6060, 1, "mode of operation"},
    {0x6061, 1, "mode display"},
    {0x606C, 2, "actual speed (32 bit)"},
    {0x6074, 1, "torque demand"},
    {0x6077, 1, "actual torque"},
    {0x6078, 1, "actual current"},
    {0x1010, 2, "store parameters ('Save' check)"},
    {0x2101, 1, "P01-01 control mode"},
    {0x2102, 1, "P01-02 tuning mode"},
    {0x2103, 1, "P01-03 rigidity"},
    {0x2104, 1, "P01-04 inertia ratio"},
    {0x2121, 1, "P01-21 quick stop torque"},
    {0x2203, 1, "P02-03 speed feed forward"},
    {0x2204, 1, "P02-04"},
    {0x2210, 1, "P02-10 speed gain"},
    {0x2211, 1, "P02-11 speed integral time"},
    {0x2213, 1, "P02-13 speed gain 2"},
    {0x2214, 1, "P02-14 speed integral time 2"},
    {0x2288, 1, "P02-88 current loop gain"},
    {0x2414, 1, "P04-14 accel time"},
    {0x2415, 1, "P04-15 decel time"},
    {0x2500, 1, "P05-00 torque source"},
    {0x2502, 1, "P05-02 speed limit"},
    {0x2503, 1, "P05-03 torque set point"},
    {0x2510, 1, "P05-10 fwd torque limit"},
    {0x2511, 1, "P05-11 rev torque limit"},
    {0x2817, 1, "P08-17 velocity observer"},
    {0x2818, 1, "P08-18 velocity observer"},
    {0x2820, 1, "P08-20 torque filter"},
    {0x2821, 1, "P08-21 torque filter 2"},
    {2113, 1, "d13 speed command (dec)"},
    {2114, 1, "d14 actual speed (dec)"},
    {2115, 1, "d15 torque command (dec)"},
    {2116, 1, "d16 actual torque (dec)"},
    {2113, 4, "d13..d16 as one block (dec)"},
    {2129, 1, "d29 inertia ratio found (dec)"},
    {2130, 1, "d30 DC bus (dec)"},
    {2131, 1, "d31 temperature (dec)"},
    {2134, 1, "d34 vibration freq 1 (dec)"},
    {2136, 1, "d36 vibration freq 2 (dec)"},
    {2137, 1, "d37 control mode (dec)"},
    {2143, 1, "d43 software version (dec)"},
    {102, 1, "P01-02 (decimal scheme)"},
    {103, 1, "P01-03 (decimal scheme)"},
    {210, 1, "P02-10 (decimal scheme)"},
    {211, 1, "P02-11 (decimal scheme)"},
    {510, 1, "P05-10 (decimal scheme)"},
};

// Never written by the write-back test
bool neverWrite(uint16_t a) {
    return a == 0x6040 || a == 0x1010 || a == 0x1011;
}

// ================================================================ results ====

enum class Res : uint8_t { OK, EXC, SILENT, LATE, BAD, SKIP };

const char* resName(Res r) {
    switch(r) {
        case Res::OK: return "ok";
        case Res::EXC: return "EXC";
        case Res::SILENT: return "silent";
        case Res::LATE: return "LATE";
        case Res::BAD: return "BAD";
        default: return "skip";
    }
}

const char* excName(uint8_t c) {
    switch(c) {
        case 1: return "illegal function";
        case 2: return "illegal address";
        case 3: return "illegal value";
        case 4: return "device failure";
        case 5: return "acknowledge";
        case 6: return "busy";
        default: return "?";
    }
}

// An address that answered a read with a value
struct Hit {
    uint16_t addr;
    uint8_t regs;      // 1 or 2 (32-bit object that only answers a 2-register read)
    uint8_t w06;       // write-back results (Res, 0xFF = not tried yet)
    uint16_t v[2];
    uint8_t w10;
    uint8_t wExc;      // exception code of the last refused write
    uint8_t f04;       // function 04 (read input registers) result (Res, 0xFF = not tried yet)
    uint8_t f04Exc;
    uint16_t v04;      // its first value
};
constexpr int MAX_HITS = 3000;
bool hitsFullWarned = false;

// Addresses whose reply came after the timeout, read again at the end of the everything scan
constexpr int MAX_LATE = 256;
uint16_t lateAddrs[MAX_LATE];
int lateAddrCount = 0;
bool collectLate = false;
Hit hits[MAX_HITS];
int hitCount = 0;

// ================================================================ bus ====

HardwareSerial& bus = Serial1;
uint32_t lastBusUs = 0;   // end of the last transaction
bool prevSilent = false;  // the previous request got no answer (late bytes belong to it)
uint16_t prevAddr = 0;
uint32_t lateCount = 0;

void busBegin() {
    bus.end();
    pinMode(PIN_RS485_DE, OUTPUT);   // receive until the UART owns the pin
    digitalWrite(PIN_RS485_DE, LOW);
    bus.begin(BAUDS[baudIdx], FRAMINGS[framingIdx].cfg, PIN_RS485_RX, PIN_RS485_TX);
    bool ok = bus.setPins(-1, -1, -1, PIN_RS485_DE);   // DE = UART RTS
    ok = ok && bus.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
    ok = ok && bus.setMode(UART_MODE_RS485_HALF_DUPLEX);
    rs485_route_re();   // V1: separate RE# follows DE
    if(!ok) out.println("!! RS485 half-duplex mode failed: nothing can be sent");
    lastBusUs = micros();
}

uint16_t crc16(const uint8_t* b, size_t n) {
    uint16_t crc = 0xFFFF;
    for(size_t i = 0; i < n; i++) {
        crc ^= b[i];
        for(int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

size_t finish(uint8_t* f, size_t n) {
    const uint16_t c = crc16(f, n);
    f[n] = c & 0xFF;
    f[n + 1] = c >> 8;
    return n + 2;
}

uint32_t charUs() { return (FRAMINGS[framingIdx].bits * 1000000UL + BAUDS[baudIdx] - 1) / BAUDS[baudIdx]; }
uint32_t t35Us() { return BAUDS[baudIdx] > 19200 ? 1750 : charUs() * 7 / 2; }

struct Reply {
    Res res;
    uint8_t exc;
    uint8_t len;
    uint8_t b[64];
    uint16_t ms;   // request end -> first byte
};

void uiPump();   // display + buttons + serial, while waiting

// Bytes on an idle line: a late reply to the previous request
void checkLate() {
    if(!bus.available()) return;
    size_t late = 0;
    while(bus.available()) { bus.read(); late++; }
    if(!prevSilent) return;
    prevSilent = false;   // counted once
    lateCount++;
    out.printf("LATE  0x%04X: %u bytes arrived after the %u ms timeout\n", prevAddr, (unsigned)late, timeoutMs());
    if(collectLate && lateAddrCount < MAX_LATE &&
       (lateAddrCount == 0 || lateAddrs[lateAddrCount - 1] != prevAddr))
        lateAddrs[lateAddrCount++] = prevAddr;
}

// One request, one reply. expectLen = length of a normal (non-exception) reply.
Reply transact(const uint8_t* req, size_t n, size_t expectLen, uint16_t addr) {
    Reply r = {};
    checkLate();
    const uint32_t gapUs = max<uint32_t>(gapMs() * 1000UL, t35Us());   // never below the Modbus minimum
    while((uint32_t)(micros() - lastBusUs) < gapUs) delayMicroseconds(200);

    bus.write(req, n);
    bus.flush();   // until the last stop bit is out (the UART drops DE after it)
    const uint32_t t0 = millis();
    uint32_t lastRx = 0;
    for(;;) {
        bool got = false;
        while(bus.available() && r.len < sizeof(r.b)) {
            r.b[r.len++] = bus.read();
            got = true;
        }
        if(got) {
            if(lastRx == 0) r.ms = millis() - t0;
            lastRx = micros();
        }
        if(r.len >= expectLen) break;
        if(r.len > 0 && (uint32_t)(micros() - lastRx) > t35Us() + 1000) break;   // short frame ended
        if(r.len == 0) {
            if(millis() - t0 > timeoutMs()) break;
            uiPump();
        }
    }
    lastBusUs = micros();
    prevAddr = addr;
    prevSilent = r.len == 0;

    if(r.len == 0) { r.res = Res::SILENT; return r; }
    if(r.len >= 5 && r.b[0] == SLAVE && r.b[1] == (req[1] | 0x80) &&
       crc16(r.b, 3) == (uint16_t)(r.b[3] | (r.b[4] << 8))) {
        r.res = Res::EXC;
        r.exc = r.b[2];
        return r;
    }
    const bool crcOk = r.len >= 4 && crc16(r.b, r.len - 2) == (uint16_t)(r.b[r.len - 2] | (r.b[r.len - 1] << 8));
    r.res = (r.len == expectLen && crcOk && r.b[0] == SLAVE && r.b[1] == req[1]) ? Res::OK : Res::BAD;
    return r;
}

// fn 0x03 = read holding registers, 0x04 = read input registers (same frame layout)
Reply readRegs(uint16_t addr, uint8_t count, uint8_t fn = 0x03) {
    uint8_t f[8] = {SLAVE, fn, (uint8_t)(addr >> 8), (uint8_t)addr, 0, count};
    const size_t n = finish(f, 6);
    Reply r = transact(f, n, 5 + 2 * count, addr);
    if(r.res == Res::OK && r.b[2] != 2 * count) r.res = Res::BAD;
    return r;
}

uint16_t regValue(const Reply& r, int i) { return (r.b[3 + 2 * i] << 8) | r.b[4 + 2 * i]; }

Reply write06(uint16_t addr, uint16_t v) {
    uint8_t f[8] = {SLAVE, 0x06, (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(v >> 8), (uint8_t)v};
    const size_t n = finish(f, 6);
    Reply r = transact(f, n, 8, addr);
    if(r.res == Res::OK && memcmp(r.b, f, 6) != 0) r.res = Res::BAD;   // must be an echo
    return r;
}

Reply write10(uint16_t addr, uint8_t count, const uint16_t* v) {
    uint8_t f[16] = {SLAVE, 0x10, (uint8_t)(addr >> 8), (uint8_t)addr, 0, count, (uint8_t)(2 * count)};
    for(int i = 0; i < count; i++) {
        f[7 + 2 * i] = v[i] >> 8;
        f[8 + 2 * i] = v[i] & 0xFF;
    }
    const size_t n = finish(f, 7 + 2 * count);
    Reply r = transact(f, n, 8, addr);
    if(r.res == Res::OK && memcmp(r.b, f, 6) != 0) r.res = Res::BAD;
    return r;
}

// ================================================================ naming ====

// What an address probably is, in the drive's own terms
void regName(uint16_t a, char* out, size_t n) {
    if(a >= 0x2000 && a <= 0x2FFF) {
        const uint8_t g = (a >> 8) & 0xF, i = a & 0xFF;
        if((i >> 4) < 10 && (i & 0xF) < 10) snprintf(out, n, "P%02X-%02X", g, i);
        else snprintf(out, n, "P%02X-(0x%02X)", g, i);
    } else if(a < 1000) {
        snprintf(out, n, "P%02u-%02u dec", a / 100, a % 100);
    } else if(a >= 2100 && a <= 2199) {
        snprintf(out, n, "d%02u dec", a - 2100);
    } else if(a < 0x0A00 && (a & 0xFF) < 100) {
        snprintf(out, n, "P%02u-%02u bin?", a >> 8, a & 0xFF);   // 0x0GII binary: P05-10 = 0x050A
    } else {
        snprintf(out, n, "obj %04X", a);
    }
}

void printReply(const char* tag, uint16_t addr, uint8_t regs, const Reply& r, const char* note = nullptr) {
    char name[20];
    regName(addr, name, sizeof(name));
    out.printf("%-5s 0x%04X %5u %-14s %ur  ", tag, addr, addr, name, regs);
    switch(r.res) {
        case Res::OK:
            if(r.b[1] == 0x03 || r.b[1] == 0x04) {
                for(int i = 0; i < regs; i++) {
                    const uint16_t v = regValue(r, i);
                    out.printf("= %d (0x%04X)  ", (int16_t)v, v);
                }
                if(regs == 2) out.printf("i32 %ld  ", (long)(int32_t)((regValue(r, 0) << 16) | regValue(r, 1)));
            } else {
                out.print("accepted  ");
            }
            out.printf("[%u ms]", r.ms);
            break;
        case Res::EXC: out.printf("EXC %02X %s", r.exc, excName(r.exc)); break;
        case Res::SILENT: out.print("silent"); break;
        case Res::BAD:
            out.print("BAD");
            for(int i = 0; i < r.len; i++) out.printf(" %02X", r.b[i]);
            break;
        default: out.print(resName(r.res)); break;
    }
    if(note) out.printf("   %s", note);
    out.println();
}

// ================================================================ display ====

lv_obj_t* titleLbl;
lv_obj_t* stateLbl;
lv_obj_t* progressLbl;
lv_obj_t* countsLbl;
lv_obj_t* hintLbl;
lv_obj_t* barTrack;
lv_obj_t* barFill;
constexpr lv_coord_t BAR_W = LCD_WIDTH - 60;

lv_obj_t* centred(const lv_font_t* font, lv_coord_t y, lv_color_t color) {
    lv_obj_t* l = lv_label_create(lv_scr_act());
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    const lv_coord_t h = lv_font_get_line_height(font);
    const lv_coord_t side = max<lv_coord_t>(10, ui_row_inset(y, h) + 4);   // rounded corners
    lv_obj_set_width(l, LCD_WIDTH - 2 * side);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    lv_label_set_text(l, "");
    return l;
}

void uiInit() {
    lcd_init();
    lv_obj_t* scr = lv_obj_create(nullptr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);   // no LVGL theme: screens are transparent by default
    lv_scr_load(scr);

    // Everything centred, the first and last lines well clear of the rounded corners
    titleLbl = centred(&lv_font_montserrat_24, 22, lv_color_white());
    lv_label_set_text(titleLbl, "JMC probe");
    stateLbl = centred(&lv_font_montserrat_16, 62, lv_palette_main(LV_PALETTE_CYAN));
    progressLbl = centred(&lv_font_montserrat_20, 100, lv_color_white());
    barTrack = lv_obj_create(scr);
    lv_obj_remove_style_all(barTrack);
    lv_obj_set_size(barTrack, BAR_W, 6);
    lv_obj_align(barTrack, LV_ALIGN_TOP_MID, 0, 132);
    lv_obj_set_style_bg_color(barTrack, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_opa(barTrack, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(barTrack, 3, 0);
    barFill = lv_obj_create(barTrack);
    lv_obj_remove_style_all(barFill);
    lv_obj_set_size(barFill, 0, 6);
    lv_obj_set_style_bg_color(barFill, lv_color_hex(0x4AFF4A), 0);
    lv_obj_set_style_bg_opa(barFill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(barFill, 3, 0);
    countsLbl = centred(&lv_font_montserrat_14, 148, lv_color_hex(0xC8C8C8));
    hintLbl = centred(&lv_font_montserrat_14, 190, lv_palette_main(LV_PALETTE_YELLOW));

    lv_refr_now(nullptr);
    lcd_backlight(200);
}

void showState(const char* state, const char* hint) {
    lv_label_set_text(stateLbl, state);
    lv_label_set_text(hintLbl, hint);
}

void showProgress(uint32_t done, uint32_t total, const char* what) {
    lv_label_set_text_fmt(progressLbl, "%s %lu / %lu", what, (unsigned long)done, (unsigned long)total);
    lv_obj_set_width(barFill, total ? (lv_coord_t)((uint64_t)BAR_W * done / total) : 0);
}

void showCounts(uint32_t ok, uint32_t exc, uint32_t silent, uint32_t bad) {
    lv_label_set_text_fmt(countsLbl, "answered %lu   refused %lu\nsilent %lu   damaged %lu   late %lu",
                          (unsigned long)ok, (unsigned long)exc, (unsigned long)silent, (unsigned long)bad,
                          (unsigned long)lateCount);
}

// ================================================================ input ====

volatile bool stopRequested = false;
bool running = false;
char pendingCmd = 0;

// START: event on release (external pull-up and RC filter on the board)
bool startReleased() {
    static bool down = false;
    static uint32_t since = 0;
    const bool now = digitalRead(PIN_BTN) == LOW;
    if(now && !down) { down = true; since = millis(); }
    if(!now && down) {
        down = false;
        return millis() - since > 30;
    }
    return false;
}

void uiPump() {
    static uint32_t lastUi = 0;
    if(millis() - lastUi >= 30) {
        lastUi = millis();
        lv_timer_handler();
        // START LED: blinks while a probe runs, on while waiting for a start
        digitalWrite(PIN_BTN_LED, running ? ((millis() / 250) % 2) : HIGH);
    }
    while(Serial.available()) {
        const char c = tolower(Serial.read());
        if(c == '\r' || c == '\n' || c == ' ') continue;
        if(running) {
            if(c == 'x') { stopRequested = true; out.println("# stop requested"); }
        } else {
            pendingCmd = c;
        }
    }
    if(startReleased()) {
        if(running) { stopRequested = true; out.println("# stop requested (START)"); }
        else pendingCmd = 's';
    }
}

// ================================================================ saved results ====

// Written to a temporary file first, so a power loss never leaves half a file
void saveHits() {
    if(!fsOk) return;
    File f = LittleFS.open("/hits.tmp", FILE_WRITE);
    if(!f) return;
    const int32_t n = hitCount;
    f.write((const uint8_t*)&n, sizeof(n));
    f.write((const uint8_t*)hits, sizeof(Hit) * hitCount);
    f.close();
    LittleFS.remove(HITS_PATH);
    LittleFS.rename("/hits.tmp", HITS_PATH);
}

bool loadHits() {
    if(!fsOk) return false;
    File f = LittleFS.open(HITS_PATH, FILE_READ);
    if(!f) return false;
    int32_t n = 0;
    bool ok = f.read((uint8_t*)&n, sizeof(n)) == sizeof(n) && n > 0 && n <= MAX_HITS &&
              f.size() == sizeof(n) + sizeof(Hit) * (size_t)n;
    if(ok) ok = f.read((uint8_t*)hits, sizeof(Hit) * n) == sizeof(Hit) * (size_t)n;
    f.close();
    if(ok) hitCount = n;
    return ok;
}

size_t savedLogSize() {
    if(!fsOk || !LittleFS.exists(LOG_PATH)) return 0;
    File f = LittleFS.open(LOG_PATH, FILE_READ);
    const size_t n = f ? f.size() : 0;
    f.close();
    return n;
}

// 'd': the saved log of all runs, as it went out over serial
void dumpLog() {
    File f = fsOk ? LittleFS.open(LOG_PATH, FILE_READ) : File();
    if(!f) { Serial.println("# no saved log yet"); return; }
    Serial.printf("\n----- SAVED LOG BEGIN (%u bytes) -----\n", (unsigned)f.size());
    uint8_t buf[256];
    while(f.available()) {
        const size_t n = f.read(buf, sizeof(buf));
        Serial.write(buf, n);
        lv_timer_handler();
    }
    f.close();
    Serial.println("\n----- SAVED LOG END -----");
}

void eraseSaved() {
    if(fsOk) {
        LittleFS.remove(LOG_PATH);
        LittleFS.remove(HITS_PATH);
    }
    hitCount = 0;
    Serial.println("# saved log and results erased");
}

// ================================================================ probes ====

void printSettings() {
    out.printf("# bus: %lu baud %s, slave %u, reply timeout %u ms, gap %u ms\n",
                  (unsigned long)BAUDS[baudIdx], FRAMINGS[framingIdx].name, SLAVE, timeoutMs(), gapMs());
}

// Is a drive there at all? Status word, three tries.
bool driveAnswers() {
    for(int i = 0; i < 3; i++) {
        const Reply r = readRegs(0x6041, 1);
        if(r.res == Res::OK || r.res == Res::EXC) return true;
        delay(200);
    }
    // the app's connect request: control word 1 (shutdown), answered with an echo
    return write06(0x6040, 1).res == Res::OK;
}

uint32_t rangeTotal(const Range* ranges, int n) {
    uint32_t total = 0;
    for(int i = 0; i < n; i++) total += ranges[i].to - ranges[i].from + 1;
    return total;
}

int findHit(uint16_t a) {
    for(int i = 0; i < hitCount; i++) if(hits[i].addr == a) return i;
    return -1;
}

void addHit(uint16_t a, uint8_t regs, const Reply& r) {
    if(findHit(a) >= 0) return;   // the LATE re-check may find one again
    if(hitCount >= MAX_HITS) {
        if(!hitsFullWarned) out.printf("!! more than %d addresses answered: later ones are only in the log\n", MAX_HITS);
        hitsFullWarned = true;
        return;
    }
    Hit& h = hits[hitCount++];
    h.addr = a;
    h.regs = regs;
    h.v[0] = regValue(r, 0);
    h.v[1] = regs == 2 ? regValue(r, 1) : 0;
    h.w06 = h.w10 = h.f04 = 0xFF;
    h.wExc = h.f04Exc = 0;
    h.v04 = 0;
}

// One address: function 03, 1 register; a 2-register read as well where a 32-bit object may hide
Res scanAddress(uint16_t a, const char* tag) {
    Reply r = readRegs(a, 1);
    uint8_t regs = 1;
    if(r.res == Res::EXC || (ciaObject(a) && r.res == Res::SILENT)) {
        const Reply r2 = readRegs(a, 2);
        if(r2.res == Res::OK) {
            if(r.res == Res::EXC) printReply(tag, a, 1, r, "(1 register refused)");
            r = r2;
            regs = 2;
        }
    }
    if(r.res == Res::OK) addHit(a, regs, r);
    if(r.res != Res::SILENT || verbose) printReply(tag, a, regs, r);
    return r.res;
}

// Per-address worst case (silent): request on the wire + reply timeout + gap
uint32_t silentCostUs() { return charUs() * 8 + (timeoutMs() + gapMs()) * 1000UL; }

void scanRanges(const Range* ranges, int nRanges, const char* title) {
    const uint32_t total = rangeTotal(ranges, nRanges);
    hitCount = 0;
    hitsFullWarned = false;
    lateCount = 0;
    lateAddrCount = 0;
    uint32_t done = 0, nOk = 0, nExc = 0, nSilent = 0, nBad = 0;
    const uint32_t worstMin = (uint32_t)((uint64_t)total * silentCostUs() / 60000000ULL) + 1;
    out.printf("\n# ==== %s: %lu addresses, one at a time (at most ~%lu min) ====\n", title,
                  (unsigned long)total, (unsigned long)worstMin);
    printSettings();
    out.println("# columns: READ  hex  decimal  name  registers  result");
    showState("Reading registers", "START = stop");

    for(int ri = 0; ri < nRanges && !stopRequested; ri++) {
        const Range& rg = ranges[ri];
        out.printf("\n# --- 0x%04X..0x%04X (%u..%u): %s ---\n", rg.from, rg.to, rg.from, rg.to, rg.what);
        uint32_t bOk = 0, bExc = 0, bSilent = 0, bBad = 0;
        for(uint32_t a = rg.from; a <= rg.to && !stopRequested; a++) {
            switch(scanAddress(a, "READ")) {
                case Res::OK: nOk++; bOk++; break;
                case Res::EXC: nExc++; bExc++; break;
                case Res::BAD: nBad++; bBad++; break;
                default: nSilent++; bSilent++; break;
            }
            done++;
            if(done % 8 == 0 || a == rg.to) {
                showProgress(done, total, "read");
                showCounts(nOk, nExc, nSilent, nBad);
            }
            uiPump();
            // block summary every 256 addresses
            if((a - rg.from) % 256 == 255 || a == rg.to) {
                out.printf("# 0x%04X..0x%04X  answered %lu  refused %lu  silent %lu  damaged %lu\n",
                              (unsigned)(a - ((a - rg.from) % 256)), (unsigned)a, (unsigned long)bOk,
                              (unsigned long)bExc, (unsigned long)bSilent, (unsigned long)bBad);
                bOk = bExc = bSilent = bBad = 0;
                saveHits();   // a power loss or a stop keeps everything up to here
                flushLog();
            }
        }
    }
    // A late reply to the very last request: wait for it, it would go unnoticed otherwise
    const uint32_t w0 = millis();
    while(millis() - w0 < LATE_RECHECK_MS) uiPump();
    checkLate();
    saveHits();
    out.printf("\n# %s %s: %lu addresses, answered %lu, refused %lu, silent %lu, damaged %lu, late %lu\n", title,
                  stopRequested ? "STOPPED" : "DONE", (unsigned long)done, (unsigned long)nOk, (unsigned long)nExc,
                  (unsigned long)nSilent, (unsigned long)nBad, (unsigned long)lateCount);
    out.printf("# %d addresses with a value saved to flash (for 'w')\n", hitCount);
}

void readScan() {
    scanRanges(READ_RANGES, sizeof(READ_RANGES) / sizeof(READ_RANGES[0]), "READ SCAN");
}

// Addresses that answered after the short timeout, again with a long one
void lateRecheck() {
    if(lateAddrCount == 0) {
        out.println("\n# no late replies: the short timeout was long enough");
        return;
    }
    timeoutOverride = LATE_RECHECK_MS;
    gapOverride = GAP_MS;
    out.printf("\n# ==== LATE RE-CHECK: %d addresses answered after %u ms, read again with %u ms ====\n",
               lateAddrCount, ALL_TIMEOUT_MS, LATE_RECHECK_MS);
    showState("Re-reading late addresses", "START = stop");
    for(int i = 0; i < lateAddrCount && !stopRequested; i++) {
        scanAddress(lateAddrs[i], "RLATE");
        showProgress(i + 1, lateAddrCount, "late");
        uiPump();
    }
    if(lateAddrCount >= MAX_LATE)
        out.printf("!! more than %d late addresses: the rest were not re-checked (raise ALL_TIMEOUT_MS)\n", MAX_LATE);
    saveHits();
}

// Function 04 (read input registers): every address that answered 03, plus the key registers
// (silent ones too: a register that is silent on 03 but answers 04 is exactly what we look for)
void fn04Pass() {
    timeoutOverride = 0;   // the normal timeout ('t'): only a few hundred requests
    gapOverride = 0;
    const int keyCount = sizeof(KEYS) / sizeof(KEYS[0]);
    out.printf("\n# ==== FUNCTION 04 (read input registers): %d addresses that answered 03, + key registers ====\n",
               hitCount);
    printSettings();
    out.println("# columns: F04  hex  decimal  name  registers  result   (03 value for comparison)");
    showState("Function 04", "START = stop");
    uint32_t ok = 0, exc = 0, silent = 0, bad = 0, differs = 0, only04 = 0;
    auto count = [&](Res res) {
        if(res == Res::OK) ok++;
        else if(res == Res::EXC) exc++;
        else if(res == Res::BAD) bad++;
        else silent++;
    };
    const int total = hitCount + keyCount + 1;
    for(int i = 0; i < hitCount && !stopRequested; i++) {
        Hit& h = hits[i];
        const Reply r = readRegs(h.addr, h.regs, 0x04);
        h.f04 = (uint8_t)r.res;
        if(r.res == Res::EXC) h.f04Exc = r.exc;
        char note[40] = "";
        if(r.res == Res::OK) {
            h.v04 = regValue(r, 0);
            const bool same = h.v04 == h.v[0] && (h.regs == 1 || regValue(r, 1) == h.v[1]);
            if(!same) differs++;
            snprintf(note, sizeof(note), "(03: %d%s)", (int16_t)h.v[0], same ? "" : ", DIFFERS");
        }
        printReply("F04", h.addr, h.regs, r, note[0] ? note : nullptr);
        count(r.res);
        if(i % 25 == 24) { saveHits(); flushLog(); }
        showProgress(i + 1, total, "fn 04");
        showCounts(ok, exc, silent, bad);
        uiPump();
    }
    // Key registers, and P00-24 (silent on 03 but writable on the JMC): only those 03 didn't answer
    for(int i = 0; i <= keyCount && !stopRequested; i++) {
        const uint16_t a = i < keyCount ? KEYS[i].addr : 0x2024;
        const uint8_t regs = i < keyCount ? KEYS[i].regs : 1;
        const char* what = i < keyCount ? KEYS[i].what : "P00-24 comm settings";
        if(findHit(a) >= 0) continue;
        const Reply r = readRegs(a, regs, 0x04);
        char note[64];
        snprintf(note, sizeof(note), "%s (03: no value)%s", what, r.res == Res::OK ? "  << ONLY ON 04" : "");
        printReply("F04", a, regs, r, note);
        count(r.res);
        if(r.res == Res::OK) only04++;
        showProgress(hitCount + i + 1, total, "fn 04");
        showCounts(ok, exc, silent, bad);
        uiPump();
    }
    saveHits();
    out.printf("\n# FUNCTION 04 %s: answered %lu (value differs from 03: %lu, only on 04: %lu), refused %lu, silent %lu, damaged %lu\n",
               stopRequested ? "STOPPED" : "DONE", (unsigned long)ok, (unsigned long)differs, (unsigned long)only04,
               (unsigned long)exc, (unsigned long)silent, (unsigned long)bad);
}

// 'a': every address 0x0000..0xFFFF (function 03), late ones again, then function 04. Reads only.
void allScan() {
    timeoutOverride = ALL_TIMEOUT_MS;
    gapOverride = ALL_GAP_MS;
    collectLate = true;
    scanRanges(ALL_RANGES, sizeof(ALL_RANGES) / sizeof(ALL_RANGES[0]), "EVERYTHING SCAN");
    collectLate = false;
    if(!stopRequested) lateRecheck();
    if(!stopRequested) fn04Pass();
    timeoutOverride = gapOverride = 0;
    if(!stopRequested) out.println("# nothing was written. 'w' runs the write-back test on these results, 'c' prints the table");
}

// Drive state from the status word: never write while the servo is enabled
bool servoEnabled(bool* fault) {
    const Reply r = readRegs(0x6041, 1);
    if(r.res != Res::OK) { *fault = false; return false; }
    const uint16_t sw = regValue(r, 0);
    *fault = sw & 0x0008;
    return (sw & 0x006F) == 0x0027;
}

void writeScan() {
    if(hitCount == 0 && !loadHits()) {
        out.println("# no read results yet: run the read scan first ('r' or 's')");
        return;
    }
    bool fault = false;
    if(servoEnabled(&fault)) {
        out.println("# servo is ENABLED (motor powered): write test refused. Restart the drive (off, wait 15-20 s, on) and try again.");
        return;
    }
    out.printf("\n# ==== WRITE-BACK TEST: %d addresses, each written with the value it returned ====\n", hitCount);
    printSettings();
    out.println("# W06 = write single register (function 06), W10 = write multiple (function 0x10)");
    out.println("# never written: 0x6040 control word, 0x1010/0x1011 save/restore");
    showState("Writing values back (unchanged)", "START = stop");
    uint32_t nOk = 0, nExc = 0, nSilent = 0, nBad = 0;
    lateCount = 0;

    for(int i = 0; i < hitCount && !stopRequested; i++) {
        Hit& h = hits[i];
        if(neverWrite(h.addr)) {
            h.w06 = h.w10 = (uint8_t)Res::SKIP;
            continue;
        }
        Res best = Res::SILENT;
        if(h.regs == 1) {
            const Reply r = write06(h.addr, h.v[0]);
            h.w06 = (uint8_t)r.res;
            if(r.res == Res::EXC) h.wExc = r.exc;
            printReply("W06", h.addr, 1, r);
            best = r.res;
            delay(WRITE_PAUSE_MS);
        } else {
            h.w06 = (uint8_t)Res::SKIP;
        }
        {
            const Reply r = write10(h.addr, h.regs, h.v);
            h.w10 = (uint8_t)r.res;
            if(r.res == Res::EXC) h.wExc = r.exc;
            printReply("W10", h.addr, h.regs, r);
            if(r.res == Res::OK) best = Res::OK;
            else if(best != Res::OK && r.res == Res::EXC) best = Res::EXC;
            delay(WRITE_PAUSE_MS);
        }
        switch(best) {
            case Res::OK: nOk++; break;
            case Res::EXC: nExc++; break;
            case Res::BAD: nBad++; break;
            default: nSilent++; break;
        }

        // Read back: the value must not have changed
        const Reply rb = readRegs(h.addr, h.regs);
        if(rb.res == Res::OK) {
            const bool same = regValue(rb, 0) == h.v[0] && (h.regs == 1 || regValue(rb, 1) == h.v[1]);
            if(!same) {
                out.printf("!! 0x%04X reads %u now, was %u (a live value, or the write changed it)\n",
                              h.addr, regValue(rb, 0), h.v[0]);
            }
        }

        // Every 25 addresses: save, and is the drive still happy?
        if(i % 25 == 24) {
            saveHits();
            flushLog();
            if(servoEnabled(&fault)) { out.println("!! servo became enabled: write test stopped"); break; }
            if(fault) {
                out.println("!! drive reports a FAULT (status word bit 3): write test stopped.");
                out.println("!! Note the alarm on the drive's display (AL.xxx), restart the drive (off, wait 15-20 s, on).");
                break;
            }
        }
        showProgress(i + 1, hitCount, "write");
        showCounts(nOk, nExc, nSilent, nBad);
        uiPump();
    }
    saveHits();
    out.printf("\n# WRITE-BACK %s: accepted %lu, refused %lu, silent %lu, damaged %lu, late %lu\n",
                  stopRequested ? "STOPPED" : "DONE", (unsigned long)nOk, (unsigned long)nExc,
                  (unsigned long)nSilent, (unsigned long)nBad, (unsigned long)lateCount);
}

void printCsv() {
    if(hitCount == 0 && !loadHits()) {
        out.println("# no results to print");
        return;
    }
    out.println("\n----- CSV BEGIN -----");
    out.println("addr_hex,addr_dec,name,regs,value,value_hex,i32,write06,write10,write_exc,read04,read04_value,read04_exc");
    for(int i = 0; i < hitCount; i++) {
        const Hit& h = hits[i];
        char name[20];
        regName(h.addr, name, sizeof(name));
        char i32[16] = "";
        if(h.regs == 2) snprintf(i32, sizeof(i32), "%ld", (long)(int32_t)(((uint32_t)h.v[0] << 16) | h.v[1]));
        auto wr = [](uint8_t w) { return w == 0xFF ? "-" : resName((Res)w); };
        char v04[8] = "";
        if(h.f04 == (uint8_t)Res::OK) snprintf(v04, sizeof(v04), "%d", (int16_t)h.v04);
        out.printf("0x%04X,%u,%s,%u,%d,0x%04X,%s,%s,%s,%02X,%s,%s,%02X\n", h.addr, h.addr, name, h.regs, (int16_t)h.v[0],
                      h.v[0], i32, wr(h.w06), wr(h.w10), h.wExc, wr(h.f04), v04, h.f04Exc);
    }
    out.println("----- CSV END -----");
}

void quickProbe() {
    const uint8_t savedFraming = framingIdx;
    out.println("\n# ==== QUICK PROBE: key registers, current framing and 8N2 ====");
    showState("Quick probe", "START = stop");
    const uint8_t framings[] = {savedFraming, 1};   // 1 = 8N2
    const int passes = savedFraming == 1 ? 1 : 2;
    const int keyCount = sizeof(KEYS) / sizeof(KEYS[0]);
    for(int p = 0; p < passes && !stopRequested; p++) {
        framingIdx = framings[p];
        busBegin();
        out.println();
        printSettings();
        uint32_t ok = 0, exc = 0, silent = 0, bad = 0;
        for(int i = 0; i < keyCount && !stopRequested; i++) {
            const Key& k = KEYS[i];
            const Reply r = readRegs(k.addr, k.regs);
            printReply("READ", k.addr, k.regs, r, k.what);
            if(r.res == Res::OK) ok++;
            else if(r.res == Res::EXC) exc++;
            else if(r.res == Res::BAD) bad++;
            else silent++;
            if(k.addr == 0x1010 && r.res == Res::OK) {
                const bool save = regValue(r, 0) == 0x6576 && regValue(r, 1) == 0x6173;
                out.printf("      0x1010 %s\n", save ? "reads back the 'Save' text: the app's first-use check works"
                                                       : "does NOT read back 'Save': the app re-saves the setup to EEPROM on every connect");
            }
            showProgress(p * keyCount + i + 1, passes * keyCount, FRAMINGS[framingIdx].name);
            showCounts(ok, exc, silent, bad);
            uiPump();
        }
        out.printf("# %s: answered %lu, refused %lu, silent %lu, damaged %lu\n", FRAMINGS[framingIdx].name,
                      (unsigned long)ok, (unsigned long)exc, (unsigned long)silent, (unsigned long)bad);
    }
    framingIdx = savedFraming;
    busBegin();
    out.println("# QUICK PROBE DONE");
}

void help() {
    out.println();
    out.println("# JMC probe - commands (type the letter in the serial monitor):");
    out.println("#   s  full probe: read scan, then write-back test  (START button does the same)");
    out.println("#   q  quick probe: ~50 key registers, with 8N1 and 8N2 (1 minute)");
    out.println("#   r  read scan only        w  write-back test only (uses the saved read results)");
    out.println("#   a  everything scan: every address 0x0000..0xFFFF, then function 04 (~70 min, reads only)");
    out.println("#   c  print results as CSV  v  verbose on/off (also list silent addresses)");
    out.println("#   f  next framing (8N1/8N2/8E1/8O1)   b  next baud   t  next reply timeout");
    out.println("#   d  print the saved log again (everything earlier runs printed, also after a reboot)");
    out.println("#   e  erase the saved log and results (type it twice)");
    out.println("#   x  stop a running probe (or press START)   h  this help");
    printSettings();
}

void run(char c) {
    stopRequested = false;
    running = true;
    const uint32_t t0 = millis();
    if(fsOk) {
        logFile = LittleFS.open(LOG_PATH, FILE_APPEND);
        out.full = false;
    }
    out.printf("\n# ===== run '%c', %lu s after power-on =====\n", c, (unsigned long)(millis() / 1000));
    if(c == 's' || c == 'r' || c == 'q' || c == 'w' || c == 'a') {
        showState("Looking for the drive...", "START = stop");
        out.println("\n# looking for the drive...");
        if(!driveAnswers()) {
            out.println("# NO ANSWER from the drive (status word 0x6041, control word 0x6040).");
            out.println("# Check: drive on, RS485 cable plugged in, bus settings ('f', 'b').");
            showState("No answer from the drive", "Check cable/power.\nSTART = try again");
            running = false;
            if(logFile) logFile.close();
            return;
        }
        out.println("# drive answers");
    }
    switch(c) {
        case 's': readScan(); if(!stopRequested) writeScan(); if(!stopRequested) printCsv(); break;
        case 'r': readScan(); break;
        case 'w': writeScan(); break;
        case 'q': quickProbe(); break;
        case 'a': allScan(); break;
        default: break;
    }
    running = false;
    const uint32_t min = (millis() - t0) / 60000;
    out.printf("# took %lu min %lu s\n", (unsigned long)min, (unsigned long)((millis() - t0) / 1000 % 60));
    if(logFile) logFile.close();
    if(stopRequested) showState("Stopped", "START or 's' = start again");
    else showState("Done - results saved on the board", "Get them: pio run -e\ntool-jmc-probe-v1 -t fetch");
}

}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BTN, INPUT);   // external pull-up
    pinMode(PIN_BTN_LED, OUTPUT);
    digitalWrite(PIN_BTN_LED, HIGH);
    uiInit();
    showState("Ready", "Press START\nor type 's' in the serial monitor");
    busBegin();
    fsOk = LittleFS.begin(true, "/littlefs", 4, "spiffs");   // formats the partition on first use
    loadHits();
    delay(500);
    help();
    if(!fsOk) out.println("!! flash storage not available: results are only on serial this time");
    else if(savedLogSize() > 0) {
        out.printf("# saved from earlier runs: log %u KB, %d addresses with a value ('d' = print the log, 'c' = table)\n",
                   (unsigned)(savedLogSize() / 1024), hitCount);
    }
}

void loop() {
    static uint32_t lastPrompt = 0;
    uiPump();
    if(millis() - lastPrompt > 10000) {
        lastPrompt = millis();
        Serial.println("# press START or type 's' in the serial monitor to start the probe  ('h' = help, 'q' = quick probe)");
    }
    if(!pendingCmd) return;
    const char c = pendingCmd;
    pendingCmd = 0;
    switch(c) {
        case 's': case 'r': case 'w': case 'q': case 'a': run(c); lastPrompt = millis(); break;
        case 'c': printCsv(); break;
        case 'd': dumpLog(); break;
        case 'e': {
            static uint32_t askedAt = 0;
            if(askedAt && millis() - askedAt < 5000) { eraseSaved(); askedAt = 0; }
            else { askedAt = millis(); Serial.println("# type 'e' again within 5 s to erase the saved log and results"); }
            break;
        }
        case 'v': verbose = !verbose; out.printf("# verbose %s\n", verbose ? "on" : "off"); break;
        case 'f': framingIdx = (framingIdx + 1) % FRAMING_COUNT; busBegin(); printSettings(); break;
        case 'b': baudIdx = (baudIdx + 1) % BAUD_COUNT; busBegin(); printSettings(); break;
        case 't': timeoutIdx = (timeoutIdx + 1) % TIMEOUT_COUNT; printSettings(); break;
        case 'h': help(); break;
        default: out.printf("# unknown command '%c' ('h' = help)\n", c); break;
    }
}
