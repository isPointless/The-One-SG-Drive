// Drive recovery - see drive_recovery.h.
//
// Flow (blocking; seconds for a drive on 115200, about 15 s to search everything):
//  1. Search: every baud rate (and for JMC every framing) gets READS only - nothing is written
//     until the drive is found. A valid reply OR a valid exception frame means "the drive is here".
//  2. Decide: already 9600 + no parity = nothing to fix. Otherwise work out the value for 9600.
//  3. Write it, then look where the drive answers: at 9600 (took effect at once, as the manual
//     says P00-24 does), still at the old rate (takes effect at the drive's restart), or nowhere
//     (it went to a third rate: the table was wrong - search again and correct, up to 3 rounds).
//     JMC: store it (0x1010 "Save") wherever it answers: Modbus writes are RAM-only otherwise -
//     also when P00-24 can't be read back there (a write without the store did not survive the
//     drive's restart in a v1.1.2 field report). P00-24 not readable: DanielC's table (0x0303).
//     A later run learns the real table from where our last written value took the drive.
//  4. Show what it found / wrote, ask for a drive restart (proves the stored value), wait for a
//     press, restart the controller. A note in NVS carries the last write over to a next run.
// Tested on the host against a simulated drive (manual / DanielC / other tables, immediate or
// restart-effective, refused writes, failing store, parity); not yet on a real JMC.
//
// JMC P00-24 encoding. The JAND-P28 manual: P00-24.0 = baud (0 2400, 1 4800, 2 9600, 3 19200,
// 4 38400, 5 57600, 6 115200, 7 256000), P00-24.1 = framing (0 = no parity 2 stop bits = factory default,
// 1 even, 2 odd, 3 no parity 1 stop bit). Sub-digits are 4-bit nibbles, not bytes: P00-44 and
// P00-46 have four sub-digits (.0-.3) in one register. Yaskawa-style, .0 is most likely the lowest
// nibble, so the factory value is 0x0002. DanielC's tool writes 0x0303 for "9600", 0x0404 for
// "19200" and so on: with the manual's table that is actually 19200 / 38400 / ... (.0 = 3, and a
// copy in .2). Neither the nibble order nor which table is right is tested (no drive here), so
// the drive tells us: the nibble that holds the code of the baud it answers on is the baud digit,
// and only that nibble is changed (see recoverJmc).
#include "drive_recovery.h"
#include <lvgl.h>
#include <Preferences.h>
#include <limits.h>
#include "../main.h"
#include "../boards/board.h"
#include "../pdata.h"
#include "../ui_safe.h"

namespace {

// ---------------------------------------------------------------- registers ----

constexpr uint16_t JMC_REG_COMM = 0x2024;        // P00-24, hex address scheme (as all 0x2GII writes)
constexpr uint16_t JMC_REG_COMM_DEC = 24;        // P00-24, decimal scheme (DanielC's fallback read)
constexpr uint16_t JMC_REG_STATUS = 0x6041;      // status word: only used to see if the drive is there
constexpr uint16_t JMC_REG_STORE = 0x1010;       // CiA store parameters: "Save" = 0x6576 0x6173
// When P00-24 can't tell the table (not readable, or a value that doesn't match the rate the drive
// answers on): DanielC's. The drives this is for were set by his tool, which talks to them at his
// table's rates; a field report: answers at 115200 with n.0707 on the panel (manual: 7 = 25600).
// v1.1.2 wrote the manual's 0x0002 here and the drive stayed at 115200: not again.
constexpr int DEFAULT_OFFSET = 1;
constexpr uint16_t TSE_REG_BAUD = 72;            // PA72 = baud / 100 (EEPROM address, not 72 + 0x80)
constexpr uint16_t TSE_BAUD_9600 = 96;

constexpr uint32_t TARGET_BAUD = 9600;
// Users report 0x0707 on the panel after DanielC's "115200". His own probe only scans
// 9600..115200 8N1, so a drive his firmware kept working with is on one of those: 115200 first.
// Option 7 is 256000 in the manual (one page says 25600): both are tried, last.
constexpr uint32_t JMC_BAUDS[] = {9600, 115200, 19200, 38400, 57600, 4800, 2400, 256000, 25600};
constexpr uint32_t TSE_BAUDS[] = {9600, 19200, 38400, 57600, 115200};   // DanielC's TSE choices

struct Framing { uint32_t config; const char* name; bool parity; };
// 8N1 first: what DanielC's firmware (and the normal JMC link) runs at every rate - his baud tool
// changed these drives at 115200 8N1. 8N2 (the drive's factory framing, P00-24.1 = 0) after it.
constexpr Framing JMC_FRAMINGS[] = {{SERIAL_8N1, "8N1", false}, {SERIAL_8N2, "8N2", false},
                                    {SERIAL_8E1, "8E1", true}, {SERIAL_8O1, "8O1", true}};
constexpr Framing TSE_FRAMINGS[] = {{SERIAL_8N2, "8N2", false}};   // PA73 is not touched by DanielC

// Manual table index of a baud rate, -1 if not in it
int manualCode(uint32_t baud) {
    switch(baud) {
        case 2400: return 0;
        case 4800: return 1;
        case 9600: return 2;
        case 19200: return 3;
        case 38400: return 4;
        case 57600: return 5;
        case 115200: return 6;
        case 256000:
        case 25600: return 7;
        default: return -1;
    }
}

// ---------------------------------------------------------------- screen ----

lv_obj_t* scr = nullptr;
lv_obj_t* titleL = nullptr;
lv_obj_t* bodyL = nullptr;
lv_obj_t* detailL = nullptr;
lv_obj_t* track = nullptr;
lv_obj_t* fill = nullptr;
lv_obj_t* hintL = nullptr;
lv_coord_t trackW = 0;

void pump() {
    feedLoopWDT();
    lv_timer_handler();
}

void pumpFor(uint32_t ms) {
    const uint32_t start = millis();
    do {
        pump();
        delay(2);
    } while(millis() - start < ms);
}

// Label as wide as the (rounded) panel allows between y and y + h
lv_obj_t* row(const lv_font_t* font, lv_color_t color, lv_coord_t y, lv_coord_t h) {
    lv_obj_t* l = lv_label_create(scr);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    const lv_coord_t side = max<lv_coord_t>(10, ui_row_inset(y, h) + 4);
    lv_obj_set_width(l, LCD_WIDTH - 2 * side);
    lv_obj_set_pos(l, side, y);
    lv_label_set_text(l, "");
    return l;
}

void uiInit(const char* title) {
    scr = lv_obj_create(nullptr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    const lv_coord_t top = LCD_CORNER_R > 0 ? 14 : 6;
    titleL = row(&lv_font_montserrat_20, lv_color_white(), top, 24);
    lv_label_set_text(titleL, title);
    bodyL = row(&lv_font_montserrat_16, lv_color_white(), top + 32, LCD_HEIGHT / 2);
    detailL = row(&lv_font_montserrat_12, lv_color_hex(0xC8C8C8), 0, 20);   // up to 4 lines

    const lv_coord_t hintH = lv_font_get_line_height(&lv_font_montserrat_12);
    const lv_coord_t hintY = LCD_HEIGHT - (LCD_CORNER_R > 0 ? 14 : 4) - hintH;
    hintL = row(&lv_font_montserrat_12, lv_color_hex(0x9A9A9A), hintY, hintH);

    const lv_coord_t barY = hintY - 14;
    const lv_coord_t barSide = max<lv_coord_t>(30, ui_row_inset(barY, 6) + 10);
    trackW = LCD_WIDTH - 2 * barSide;
    track = lv_obj_create(scr);
    lv_obj_remove_style_all(track);
    lv_obj_set_pos(track, barSide, barY);
    lv_obj_set_size(track, trackW, 6);
    lv_obj_set_style_bg_color(track, lv_color_hex(0x303030), 0);
    lv_obj_set_style_bg_opa(track, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(track, 3, 0);
    fill = lv_obj_create(track);
    lv_obj_remove_style_all(fill);
    lv_obj_set_size(fill, 0, 6);
    lv_obj_set_style_bg_color(fill, lv_color_hex(0x4AFF4A), 0);
    lv_obj_set_style_bg_opa(fill, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(fill, 3, 0);

    lv_scr_load(scr);
    pump();
}

// Body text, with the grey detail line right below it
void show(const char* body, const char* detail = "") {
    lv_label_set_text(bodyL, body);
    lv_label_set_text(detailL, detail);
    lv_obj_update_layout(bodyL);
    lv_obj_set_y(detailL, lv_obj_get_y(bodyL) + lv_obj_get_height(bodyL) + 6);
    pump();
}

void progress(int done, int total) {
    lv_obj_set_width(fill, total > 0 ? (lv_coord_t)((int32_t)trackW * done / total) : 0);
    pump();
}

// ---------------------------------------------------------------- bus ----

enum Answer { NONE, VALUE, EXCEPTION };

void openBus(uint32_t baud, uint32_t config, uint16_t timeoutMs = 150) {
    // Short reply timeout: a drive answers within a few ms; the scan has many silent steps
    modbus_init({baud, config, timeoutMs, 10, 0, 0});
    pumpFor(30);   // line settles after the UART restart
}

// One request, wait for its end. VALUE = valid reply (value in lastRead), EXCEPTION = valid
// error frame (the drive is there but did not like it), NONE = silence or a damaged frame.
Answer transact(uint8_t kind, uint16_t reg, uint16_t v1 = 0, uint16_t v2 = 0, uint16_t count = 1) {
    const uint32_t start = millis();
    for(;;) {   // the bus is free after the inter-frame gap
        bool sent = false;
        if(kind == 0) sent = readRegister(reg, count);
        else if(kind == 1) sent = writeSingleRegister(reg, v1);
        else sent = writeMultipleRegisters(reg, 2, v1, v2);
        if(sent) break;
        if(millis() - start > 1000) return NONE;
        pump();
        delay(1);
    }
    for(;;) {
        const int16_t r = receive();
        if(r == MODBUS_EXCEPTION) return EXCEPTION;
        if(r != 0) return r == (int16_t)reg ? VALUE : NONE;
        if(!modbus_busy()) return NONE;   // timed out, or a damaged frame was dropped
        pump();
        delay(1);
    }
}

Answer readReg(uint16_t reg, uint16_t count = 1) { return transact(0, reg, 0, 0, count); }
Answer writeReg(uint16_t reg, uint16_t value) { return transact(1, reg, value); }

// ---------------------------------------------------------------- recovery ----

enum Outcome { NOT_FOUND, ALREADY_OK, RECOVERED, POWER_CYCLE, REFUSED, LOST,
               STUCK,   // same rate as after the last run's write and restart: it did not take
               MOVED };   // internal: after the write it answers at neither 9600 nor the old rate

struct Found {
    bool found = false;
    uint32_t baud = 0;
    Framing framing = {SERIAL_8N1, "8N1", false};
    bool rawValid = false;
    uint16_t raw = 0;          // comm setting as read
    uint16_t reg = 0;          // register that holds it (JMC: hex or decimal scheme)
};

// JMC at one setting, reads only (nothing is written while searching, so a bad line or a wrong
// rate can never change the drive): the comm register, else the status word, else the store
// register (DanielC's probe reads 0x6041 and 0x1010 too; its last resort, a 0x6040 control word
// write, is left out). Some JMC registers stay silent instead of sending an exception, so one
// silent read doesn't mean the drive isn't there.
bool probeJmc(Found& f) {
    f.reg = JMC_REG_COMM;
    const Answer a = readReg(JMC_REG_COMM);
    if(a == VALUE) {
        f.found = f.rawValid = true;
        f.raw = lastRead[0];
        return true;
    }
    if(a == NONE && readReg(JMC_REG_STATUS) == NONE && readReg(JMC_REG_STORE, 2) == NONE) return false;
    f.found = true;
    // The first request after a rate switch can get lost (the drive just heard us at another rate,
    // a v1.1.2 field report: "unreadable" at 115200 while the status word answered): once more
    if(readReg(JMC_REG_COMM) == VALUE) {
        f.rawValid = true;
        f.raw = lastRead[0];
        return true;
    }
    if(readReg(JMC_REG_COMM_DEC) == VALUE) {   // decimal address scheme (DanielC reads it as a fallback)
        f.rawValid = true;
        f.raw = lastRead[0];
        f.reg = JMC_REG_COMM_DEC;
    }
    return true;
}

// Saving. The manual: "parameter writing is not saved when power is off" - a Modbus write only
// lives in RAM until the CiA store command (0x1010 = "Save", as drive_jmc's connect sends it;
// DanielC's connect sends it too, which is how 0x0707 got stored). Without it the drive is back
// on the old rate after its next power-up. TSE: PA72 is written at its EEPROM address, no store.
enum StoreState { STORE_NA, STORE_OK, STORE_FAIL };
StoreState storeState = STORE_NA;

void jmcStore(uint32_t baud, uint32_t config) {
    openBus(baud, config, 1000);   // writing the EEPROM can take a while before the reply
    storeState = STORE_FAIL;
    for(int i = 0; i < 3 && storeState != STORE_OK; i++) {
        if(transact(2, JMC_REG_STORE, 0x6576, 0x6173) == VALUE) storeState = STORE_OK;
        else pumpFor(300);
    }
    Serial.printf("recovery: store (0x1010) at %lu: %s\n", (unsigned long)baud, storeState == STORE_OK ? "ok" : "FAILED");
}

bool probeTse(Found& f) {
    const Answer a = readReg(TSE_REG_BAUD);
    if(a == NONE) return false;
    f.found = true;
    f.reg = TSE_REG_BAUD;
    if(a == VALUE) {
        f.rawValid = true;
        f.raw = lastRead[0];
    }
    return true;
}

Found scan(bool jmc) {
    const Framing* framings = jmc ? JMC_FRAMINGS : TSE_FRAMINGS;
    const int nFramings = jmc ? (int)(sizeof(JMC_FRAMINGS) / sizeof(Framing)) : (int)(sizeof(TSE_FRAMINGS) / sizeof(Framing));
    const uint32_t* bauds = jmc ? JMC_BAUDS : TSE_BAUDS;
    const int nBauds = jmc ? (int)(sizeof(JMC_BAUDS) / sizeof(uint32_t)) : (int)(sizeof(TSE_BAUDS) / sizeof(uint32_t));
    const int total = nFramings * nBauds;
    int step = 0;

    for(int fi = 0; fi < nFramings; fi++) {
        for(int bi = 0; bi < nBauds; bi++) {
            char detail[64];
            snprintf(detail, sizeof(detail), "Trying %lu baud %s%s", (unsigned long)bauds[bi], framings[fi].name,
                     modbus_lines_swapped() ? ", RS485 lines swapped" : "");
            show("Searching for the drive...", detail);
            progress(step++, total);
            Found f;
            f.baud = bauds[bi];
            f.framing = framings[fi];
            openBus(f.baud, f.framing.config);
            if(jmc ? probeJmc(f) : probeTse(f)) {
                progress(total, total);
                Serial.printf("recovery: drive found at %lu %s, comm reg %u %s 0x%04X\n", (unsigned long)f.baud,
                              f.framing.name, f.reg, f.rawValid ? "=" : "unreadable", f.raw);
                return f;
            }
        }
    }
    return Found();
}

// What was written, for the result screen
enum WriteState { NOT_WRITTEN, WRITTEN, ALREADY_IN };
WriteState writeState = NOT_WRITTEN;
Answer writeAck = NONE;   // the drive's answer to the (last) setting write

// Write the 9600 setting, find out where the drive answers, store it there (JMC).
// P00-24 takes effect at once per the manual, but DanielC's tool says "power cycle the drive",
// so both are handled. Either way the user restarts the drive afterwards: that is the proof
// the stored value is the right one (the normal app then connects at 9600 by itself).
// Is the drive at the rate the bus is open at? Any valid answer counts; the first request after a
// rate switch may get lost, so twice. JMC: the status word (P00-24 itself may not answer).
bool present(bool jmc, uint16_t reg) {
    for(int i = 0; i < 2; i++) {
        if(jmc ? readReg(JMC_REG_STATUS) != NONE : readReg(reg) != NONE) return true;
    }
    return false;
}

// P00-24 / PA72 at the open rate: VALUE / EXCEPTION / NONE, a lost first request tolerated
Answer readSetting(uint16_t reg) {
    const Answer a = readReg(reg);
    return a != NONE ? a : readReg(reg);
}

Outcome apply(bool jmc, const Found& f, uint16_t target) {
    const Framing normal = jmc ? JMC_FRAMINGS[0] : TSE_FRAMINGS[0];
    char detail[48];
    snprintf(detail, sizeof(detail), "Register %u: 0x%04X -> 0x%04X", f.reg, f.raw, target);
    show("Setting the drive to 9600 baud...", detail);

    // The bus at the drive's rate and framing, in step (a first request after a switch can get lost)
    openBus(f.baud, f.framing.config);
    present(jmc, f.reg);
    writeState = WRITTEN;
    const Answer w = writeReg(f.reg, target);
    writeAck = w;
    Serial.printf("recovery: write %u = 0x%04X: %s\n", f.reg, target, w == VALUE ? "ack" : w == EXCEPTION ? "exception" : "no reply");
    if(w == EXCEPTION) return REFUSED;
    // No reply is no verdict: the drive may have switched before answering (immediate effect),
    // or it ignores the write in silence like other refused JMC writes. Look where it answers,
    // both rates in turn for up to 3 s (an EEPROM write can keep it busy for a moment).
    show("Checking the drive...", detail);
    const uint32_t start = millis();
    bool oldException = false;
    do {
        pumpFor(100);
        for(int fi = 0; fi < (jmc ? 2 : 1); fi++) {   // JMC: 8N2, 8N1
            const Framing& fr = jmc ? JMC_FRAMINGS[fi] : normal;
            openBus(TARGET_BAUD, fr.config);
            if(present(jmc, f.reg)) {
                Serial.printf("recovery: answers at 9600 %s now\n", fr.name);
                if(jmc) jmcStore(TARGET_BAUD, fr.config);
                return RECOVERED;
            }
        }
        openBus(f.baud, f.framing.config);
        const Answer r = readSetting(f.reg);
        if(r == VALUE) {
            Serial.printf("recovery: still at the old rate, readback 0x%04X\n", lastRead[0]);
            // Unchanged = refused (in silence). Changed = accepted, active at the drive's
            // restart; not necessarily == target (the drive may drop digits P00-24 doesn't use).
            if(f.rawValid && lastRead[0] == f.raw) return REFUSED;
            if(jmc) jmcStore(f.baud, f.framing.config);
            return POWER_CYCLE;
        }
        if(r == EXCEPTION) oldException = true;
        if(jmc && present(true, f.reg)) {
            // Still here, the setting can't be read back: no verdict. Store it anyway - a write
            // without a store did not survive the drive's restart (v1.1.2 field report).
            Serial.printf("recovery: still at the old rate, P00-24 not readable: storing unverified\n");
            jmcStore(f.baud, f.framing.config);
            return POWER_CYCLE;
        }
    } while(millis() - start < 3000);

    // Answers at the old rate but the register can't be read back there: can't verify it
    if(oldException && !f.rawValid) {
        if(jmc) jmcStore(f.baud, f.framing.config);
        return POWER_CYCLE;
    }
    return MOVED;   // switched, but not to 9600: the value follows another table
}

// ---- JMC baud table ----
// code = position in the baud list (manualCode) + offset. The manual's table is offset 0,
// DanielC's is offset 1 (his 0x0303 = "9600"). The first guess is whichever of the two has a
// digit holding the rate the drive answers on; if the drive then lands on a third rate, that
// rate and the digit written give the real offset.
constexpr int MAX_ROUNDS = 3;   // write attempts within one run (each with a fresh search)

// Mask of the 4-bit digits of raw that equal code (0 = none)
uint16_t nibbleMask(uint16_t raw, int code) {
    uint16_t mask = 0;
    if(code < 0 || code > 0xF) return 0;
    for(int shift = 0; shift < 16; shift += 4)
        if(((raw >> shift) & 0xF) == (uint16_t)code) mask |= 0xF << shift;
    return mask;
}

// Where the baud digit holding `code` sits. .0 is the lowest digit: the panel shows the word
// Yaskawa-style ("n.0707", .0 rightmost), and DanielC mirrors it into .2, which then changes along.
// Only if .0 doesn't hold it, any other non-zero digit (in case the order is the other way round;
// zero digits are left out, they would "match" 2400 = code 0 everywhere).
uint16_t baudMask(uint16_t raw, int code) {
    if(code < 0 || code > 0xF) return 0;
    if((raw & 0xF) == (uint16_t)code) return 0x000F | (((raw >> 8) & 0xF) == (uint16_t)code ? 0x0F00 : 0);
    return code == 0 ? 0 : nibbleMask(raw, code);
}

uint16_t setNibbles(uint16_t raw, uint16_t mask, int code) {
    uint16_t out = raw & ~mask;
    for(int shift = 0; shift < 16; shift += 4)
        if(mask & (0xF << shift)) out |= (uint16_t)(code & 0xF) << shift;
    return out;
}

int firstNibble(uint16_t raw, uint16_t mask) {
    for(int shift = 0; shift < 16; shift += 4)
        if(mask & (0xF << shift)) return (raw >> shift) & 0xF;
    return -1;
}

// Offset that makes the baud digit (at mask) of raw mean `baud`; INT_MIN if it can't
int learnOffset(uint16_t raw, uint16_t mask, uint32_t baud) {
    const int d = firstNibble(raw, mask), idx = manualCode(baud);
    if(d < 0 || idx < 0) return INT_MIN;
    const int offset = d - idx;
    // 9600 must have a code in 0..15 with that offset; a wild offset means the digit is not the baud
    return (offset >= -2 && offset <= 8) ? offset : INT_MIN;
}

// Across runs (a drive that only switches at its restart): what was written last, at which rate
// the drive was then, and where the baud digit sits. Kept in NVS; small and harmless if stale.
// NOTE_VERSION: notes of earlier firmware (v1.1.2 wrote 0x0002 by the manual's table) are ignored.
constexpr uint16_t NOTE_VERSION = 2;
struct Note { bool valid; uint16_t value; uint16_t mask; uint32_t baud; };

Note loadNote() {
    Preferences p;
    Note n = {false, 0, 0, 0};
    if(!p.begin("drvrecov", true)) return n;
    n.valid = p.getBool("valid", false) && p.getUShort("version", 0) == NOTE_VERSION;
    n.value = p.getUShort("value", 0);
    n.mask = p.getUShort("mask", 0);
    n.baud = p.getULong("baud", 0);
    p.end();
    return n;
}

void saveNote(uint16_t value, uint16_t mask, uint32_t baud) {
    Preferences p;
    if(!p.begin("drvrecov", false)) return;
    p.putBool("valid", true);
    p.putUShort("version", NOTE_VERSION);
    p.putUShort("value", value);
    p.putUShort("mask", mask);
    p.putULong("baud", baud);
    p.end();
}

// Before touching P00-24, what DanielC's connect (and ours) sends first: control word 1 (servo off)
// and the "Save" word. His baud tool wrote the same 0x0303 to the same 0x2024 at 115200 8N1 after
// these and it took; v1.1.3 wrote it without them and it did not survive the restart. Either the
// Save word arms storing for the writes after it (cleared at power-off), or the control word opens
// parameter access over Modbus - both are covered.
constexpr uint16_t JMC_REG_CONTROL = 0x6040;
Answer prepCw = NONE, prepSave = NONE;

void prepareJmc(const Found& f) {
    openBus(f.baud, f.framing.config, 1000);   // storing can take a while before the reply
    present(true, 0);
    prepCw = writeReg(JMC_REG_CONTROL, 1);
    prepSave = transact(2, JMC_REG_STORE, 0x6576, 0x6173);
    Serial.printf("recovery: control word 1: %s, Save: %s\n", prepCw == VALUE ? "ack" : "no ack",
                  prepSave == VALUE ? "ack" : "no ack");
}

// Diagnosis on the result screen (no serial needed): at the rate the drive was found, a P01 parameter
// and P00-24, read with 2 and with 1 stop bit. Shows whether parameter reads fail at that rate in
// general, only P00-24, or only with one framing.
constexpr uint16_t JMC_REG_P0101 = 0x2101;
struct DiagRow { const char* framing = ""; uint32_t config = 0; int p0101 = -1, p0024 = -1; };   // -1 none, -2 error frame
struct Diag { int rows = 0; DiagRow row[2]; } diag;

int diagRead(uint16_t reg) {
    const Answer a = readSetting(reg);
    return a == VALUE ? (int)lastRead[0] : a == EXCEPTION ? -2 : -1;
}

void runDiag(const Found& f) {
    diag = Diag();
    const Framing* list = f.framing.parity ? &f.framing : JMC_FRAMINGS;   // parity: that framing only
    const int n = f.framing.parity ? 1 : 2;
    for(int i = 0; i < n; i++) {
        DiagRow& r = diag.row[diag.rows++];
        r.framing = list[i].name;
        r.config = list[i].config;
        openBus(f.baud, list[i].config);
        present(true, 0);
        r.p0101 = diagRead(JMC_REG_P0101);
        r.p0024 = diagRead(JMC_REG_COMM);
        Serial.printf("recovery: diag %lu %s: P01-01 %d, P00-24 %d\n", (unsigned long)f.baud, r.framing, r.p0101, r.p0024);
    }
}

Outcome recoverJmc(Found& first, uint16_t& target) {
    first = scan(true);
    if(!first.found) return NOT_FOUND;
    if(first.baud == TARGET_BAUD && !first.framing.parity) return ALREADY_OK;

    Found f = first;
    prepareJmc(f);
    runDiag(f);   // after the preparation: P00-24 may answer now
    if(!f.rawValid) {   // P00-24 answers with the other framing: use that one from here on
        for(int i = 0; i < diag.rows; i++) {
            if(diag.row[i].p0024 < 0) continue;
            f.rawValid = first.rawValid = true;
            f.raw = first.raw = (uint16_t)diag.row[i].p0024;
            f.reg = first.reg = JMC_REG_COMM;
            for(const Framing& fr : JMC_FRAMINGS) if(fr.config == diag.row[i].config) f.framing = first.framing = fr;
            Serial.printf("recovery: P00-24 = 0x%04X with %s\n", f.raw, f.framing.name);
            break;
        }
    }
    uint16_t base = f.raw;   // the word whose baud digit(s) get the 9600 code
    uint16_t mask = 0x000F;
    int offset = DEFAULT_OFFSET;
    const Note note = loadNote();
    // The last run wrote at this same rate and the drive is still here, not showing that value:
    // after the restart it asked for, the change did not take (or the drive wasn't restarted)
    bool repeat = note.valid && note.baud == f.baud && (!f.rawValid || f.raw != note.value);
    int learned = INT_MIN;

    if(note.valid && f.baud != note.baud && (!f.rawValid || f.raw == note.value) &&
       (learned = learnOffset(note.value, note.mask, f.baud)) != INT_MIN) {
        // Our earlier write took effect (at the restart) and the drive landed here: that rate and
        // the digit written give the real table, readable or not
        offset = learned;
        mask = note.mask;
        base = note.value;
        Serial.printf("recovery: earlier value 0x%04X landed on %lu baud: table offset %d\n", note.value,
                      (unsigned long)f.baud, offset);
    } else if(f.rawValid && note.valid && f.raw == note.value && f.baud == note.baud) {
        // Our own value from an earlier run, still at the rate it was written at: it waits for
        // the drive's restart. Store it (again) and have the drive restarted.
        target = f.raw;
        writeState = ALREADY_IN;
        Serial.printf("recovery: P00-24 = 0x%04X written by an earlier run, waiting for a drive restart\n", f.raw);
        jmcStore(f.baud, f.framing.config);
        return POWER_CYCLE;
    } else if(!f.rawValid) {
        // Not readable: DanielC's table, his own "9600" word (0x0303)
        base = 0x0000;
        mask = 0x0F0F;
        Serial.printf("recovery: P00-24 unreadable: DanielC's table\n");
    } else if((mask = baudMask(f.raw, manualCode(f.baud))) != 0) {
        offset = 0;   // the manual's table
    } else if((mask = baudMask(f.raw, manualCode(f.baud) + 1)) != 0) {
        offset = 1;   // DanielC's table
    } else if((learned = learnOffset(f.raw, 0x000F, f.baud)) != INT_MIN) {
        offset = learned;   // no known table fits: .0 is the baud digit, its offset is what it is
        mask = 0x000F;
    } else {
        // The value doesn't match the rate it answers on (something else wrote one that waits for
        // a restart). Don't keep it: the baud digit by DanielC's table, its mirror in .2 along.
        mask = 0x000F | (((f.raw >> 8) & 0xF) == (f.raw & 0xF) ? 0x0F00 : 0);
        Serial.printf("recovery: P00-24 = 0x%04X does not match %lu baud: DanielC's table\n", f.raw, (unsigned long)f.baud);
    }

    for(int round = 0; round < MAX_ROUNDS; round++) {
        target = setNibbles(base, mask, manualCode(TARGET_BAUD) + offset);
        if(f.framing.parity) target &= ~0x00F0;   // .1 = 0: no parity (DanielC never sets parity)
        Serial.printf("recovery: round %d: P00-24 = %s0x%04X at %lu baud, offset %d -> 0x%04X%s\n", round + 1,
                      f.rawValid ? "" : "(unreadable) ", f.raw, (unsigned long)f.baud, offset, target,
                      repeat ? " (again: last run's change did not take)" : "");
        saveNote(target, mask, f.baud);
        const Outcome o = apply(true, f, target);
        if(o == POWER_CYCLE && repeat) return STUCK;
        if(o != MOVED) return o;

        // Switched, but to a third rate: find it. Where it went tells the real table.
        Serial.printf("recovery: no answer at 9600 or %lu after the write: searching again\n", (unsigned long)f.baud);
        const uint16_t written = target;
        const uint16_t writtenMask = mask;
        f = scan(true);
        if(!f.found) return LOST;
        if(f.baud == TARGET_BAUD && !f.framing.parity) {
            jmcStore(TARGET_BAUD, f.framing.config);
            return RECOVERED;
        }
        Serial.printf("recovery: it went to %lu baud %s\n", (unsigned long)f.baud, f.framing.name);
        prepareJmc(f);
        offset = learnOffset(written, writtenMask, f.baud);   // the digit we wrote took it there
        if(offset == INT_MIN) return LOST;
        mask = writtenMask;
        base = written;
        repeat = false;
    }
    return LOST;
}

Outcome recoverTse(Found& first, uint16_t& target) {
    target = TSE_BAUD_9600;
    first = scan(false);
    if(!first.found) return NOT_FOUND;
    if(first.baud == TARGET_BAUD) return ALREADY_OK;
    if(first.rawValid && first.raw == TSE_BAUD_9600) {   // written, drive not restarted yet
        writeState = ALREADY_IN;
        return POWER_CYCLE;
    }
    const Outcome o = apply(false, first, target);
    if(o != MOVED) return o;
    // PA72 = baud / 100 leaves no room for another table: it should be at 9600
    const Found g = scan(false);
    if(g.found && g.baud == TARGET_BAUD) return RECOVERED;
    return LOST;
}

void waitForPress() {
    auto pressed = []() { return digitalRead(PIN_ENC_BTN) == LOW || digitalRead(PIN_BTN) == LOW; };
    uint32_t releasedAt = millis();
    for(;;) {   // released for a moment first (the press that started the recovery)
        if(pressed()) releasedAt = millis();
        else if(millis() - releasedAt > 50) break;
        pump();
        delay(5);
    }
    uint32_t pressedAt = 0;
    for(;;) {
        if(!pressed()) pressedAt = 0;
        else if(pressedAt == 0) pressedAt = millis();
        else if(millis() - pressedAt > 30) return;
        pump();
        delay(5);
    }
}

}

// ---------------------------------------------------------------- drive reset ----
// Writes the backend's DEFAULTS (hardcoded original values) back: each read first and only written
// when different, then read back. Then the bus is shut and the screen stays: no write follows, and
// the controller does not restart (a restart would connect and set the drive up again).
void drive_reset_run() {
    const DriveBackend& d = drive();
    motorOff();               // stopped and servo off, the normal way (blocking)
    modbus_wait_idle();
    uiInit("Drive reset");
    lv_label_set_text(hintL, "Please wait...");
    show("Writing the drive's original settings back...");
    openBus(d.bus.baud, d.bus.serialConfig, 1000);   // stored writes can take a while to answer
    Serial.printf("drive reset: %s, %u settings\n", d.name, d.defaultCount);

    int changed = 0, same = 0, failed = 0;
    char failedNames[64] = "";
    for(uint8_t i = 0; i < d.defaultCount; i++) {
        const DriveDefault& def = d.defaults[i];
        progress(i, d.defaultCount);
        auto matches = [&def]() { return lastRead[0] == def.value[0] && (def.count < 2 || lastRead[1] == def.value[1]); };
        if(def.readable && readReg(def.reg, def.count) == VALUE) {
            if(matches()) {
                same++;
                Serial.printf("  %-28s %6d  original\n", def.name, (int16_t)def.value[0]);
                continue;
            }
            Serial.printf("  %-28s %6d -> %d", def.name, (int16_t)lastRead[0], (int16_t)def.value[0]);
        } else {
            Serial.printf("  %-28s     ? -> %d", def.name, (int16_t)def.value[0]);
        }
        Answer w = NONE;
        for(int attempt = 0; attempt < 3 && w != VALUE; attempt++) {
            w = def.count == 2 ? transact(2, def.reg, def.value[0], def.value[1]) : writeReg(def.reg, def.value[0]);
            if(w != VALUE) pumpFor(200);
        }
        // Refused, or read back as something else = failed. Not readable (silent) after an acked write: ok.
        bool ok = w == VALUE;
        if(ok && def.readable) {
            const Answer back = readReg(def.reg, def.count);
            ok = back == NONE || (back == VALUE && matches());
        }
        Serial.println(ok ? "  written" : "  FAILED");
        if(ok) changed++;
        else {
            failed++;
            if(failed <= 2) {   // names on screen, the rest on serial
                const size_t n = strlen(failedNames);
                snprintf(failedNames + n, sizeof(failedNames) - n, "%s%.24s", n ? ", " : "", def.name);
            }
        }
    }
    progress(d.defaultCount, d.defaultCount);
    modbus_end();   // from here on nothing goes to the drive
    Serial.printf("drive reset: %d written, %d already original, %d failed\n", changed, same, failed);

    lv_obj_add_flag(track, LV_OBJ_FLAG_HIDDEN);
    char detail[128];
    int n = snprintf(detail, sizeof(detail), "Written: %d, already original: %d", changed, same);
    if(failed) snprintf(detail + n, sizeof(detail) - n, "\nFailed: %d (%s%s)", failed, failedNames, failed > 2 ? ", ..." : "");
    lv_label_set_text(titleL, failed ? "Not all reset" : "Drive reset done");
    lv_obj_set_style_text_color(titleL, failed ? lv_color_hex(0xFFD54A) : lv_color_hex(0x4AFF4A), 0);
    show(failed ? "Some settings were refused. Switch the grinder off now."
                : "The drive has its original settings. Switch the grinder off now.",
         detail);
    lv_label_set_text(hintL, "Next start with this controller sets the drive up again");
    for(;;) {   // stays here until the power goes: no restart, no drive communication
        pump();
        delay(20);
    }
}

bool drive_reset_supported(DriveType type) {
    return drive_backend(type).defaultCount > 0;
}

bool drive_recovery_supported(DriveType type) {
    return type == DRIVE_JMC || type == DRIVE_TSE;
}

void drive_recovery_run() {
    const bool jmc = drive_type() == DRIVE_JMC;
    motor_setRPM = 0;
    modbus_wait_idle();
    uiInit("Drive recovery");
    diag = Diag();
    writeAck = NONE;
    prepCw = prepSave = NONE;
    lv_label_set_text(hintL, "Please wait...");
    const char* lines = !drive_link_swap_supported(drive_type()) ? ""
                        : modbus_lines_swapped()                  ? ", RS485 lines swapped"
                                                                  : ", RS485 lines normal";
    Serial.printf("recovery: %s drive%s\n", jmc ? "JMC" : "TSE", lines);

    Found f;
    uint16_t target = 0;
    const Outcome o = jmc ? recoverJmc(f, target) : recoverTse(f, target);
    modbus_end();

    const lv_color_t green = lv_color_hex(0x4AFF4A), yellow = lv_color_hex(0xFFD54A), red = lv_color_hex(0xFF5A5A);
    const char* title = "";
    const char* body = "";
    lv_color_t color = lv_color_white();
    switch(o) {
        // Two lines at most on the 320 x 170 panel: three detail lines go below
        case NOT_FOUND:
            title = "Drive not found"; color = red;
            body = "No answer at any baud rate. Check the cable and that the drive is on.";
            break;
        case ALREADY_OK:
            title = "Baud rate is fine"; color = yellow;
            body = "The drive answers at 9600. The problem is something else.";
            break;
        case RECOVERED:   // switched at once and stored; the drive restart proves the stored value
            title = "Drive recovered"; color = green;
            body = "Saved. Turn off the drive for 15 s, then on again to confirm.";
            break;
        case POWER_CYCLE:
            title = "Almost done"; color = green;
            body = "Saved. Turn off the drive for 15 s, then on again: it uses 9600 then.";
            break;
        case REFUSED:
            title = "Drive refused it"; color = red;
            body = jmc ? "Unlock on the drive panel (F13.unL = 2) and run this again."
                       : "Set PA72 to 96 on the drive's panel.";
            break;
        case STUCK:   // written and stored again; the last run's change did not survive the restart
            title = "Change did not stick"; color = yellow;
            body = "Turn the drive off for 15 s, then on. Still no connection: set F13.unL = 2 on its panel, run again.";
            break;
        case LOST:
        case MOVED:
            title = "Drive went quiet"; color = yellow;
            body = "Turn off the drive for 15 s, then on again. No connection? Run this again.";
            break;
    }
    const bool notSaved = jmc && storeState == STORE_FAIL && (o == RECOVERED || o == POWER_CYCLE);
    if(notSaved) {   // set in RAM only: a drive restart may bring back the old rate
        title = "Not saved"; color = yellow;
        body = "Turn off the drive for 15 s, then on again. No connection? Run this again.";
    }

    // What it found and what it did: the baud it answered on, the comm setting it had, the
    // value written (JMC: P00-24 as the panel shows it, hex; TSE: PA72 = baud / 100, decimal)
    const char* regName = jmc ? "P00-24" : "PA72";
    auto fmtValue = [jmc](char* buf, size_t n, uint16_t v) {
        if(jmc) snprintf(buf, n, "0x%04X", v);
        else snprintf(buf, n, "%u", v);
    };
    char was[16] = "unreadable", wrote[16] = "";
    if(f.rawValid) fmtValue(was, sizeof(was), f.raw);
    fmtValue(wrote, sizeof(wrote), target);
    // The write's own answer and the Save's, each on its own (TSE: PA72 is at its EEPROM address,
    // no Save). Then the JMC stop-bit diagnosis, one line per framing.
    const char* ack = writeAck == VALUE ? "ack" : writeAck == EXCEPTION ? "refused" : "no reply";
    const char* save = !jmc ? "" : storeState == STORE_OK ? ", Save: ok" : storeState == STORE_FAIL ? ", Save: FAILED" : ", Save: -";
    char detail[200] = "";
    int n = 0;
    auto add = [&](const char* fmt, auto... v) {
        if(n >= 0 && n < (int)sizeof(detail)) n += snprintf(detail + n, sizeof(detail) - n, fmt, v...);
    };
    if(f.found) {
        add("Found: %lu %s, %s was %s", (unsigned long)f.baud, f.framing.name, regName, was);
        if(!jmc && f.rawValid) add(" (= %lu baud)", (unsigned long)f.raw * 100);   // PA72 = baud / 100
        auto okv = [](Answer a) { return a == VALUE ? "ok" : a == EXCEPTION ? "err" : "-"; };
        if(writeState == NOT_WRITTEN) add("\nNothing written");
        else if(writeState == ALREADY_IN) add("\nWaiting for drive restart%s", save);
        else if(jmc) add("\nCW %s, Save %s, %s %s, Save %s", okv(prepCw), okv(prepSave), wrote, okv(writeAck),
                         storeState == STORE_OK ? "ok" : storeState == STORE_FAIL ? "-" : "n/a");
        else add("\nWrote %s: %s", wrote, ack);
        auto val = [](char* buf, size_t len, int v) {
            if(v == -1) snprintf(buf, len, "-");
            else if(v == -2) snprintf(buf, len, "err");
            else snprintf(buf, len, "0x%04X", v);
        };
        for(int i = 0; i < (jmc ? diag.rows : 0); i++) {
            char a1[8], a2[8];
            val(a1, sizeof(a1), diag.row[i].p0101);
            val(a2, sizeof(a2), diag.row[i].p0024);
            add("\n%s: P01-01 %s, P00-24 %s", diag.row[i].framing, a1, a2);
        }
    }
    // TSE on the V2 board: the cable may have A and B swapped. Always say which lines this run used,
    // and when nothing answered, point at the other setting (its link test searches every rate too).
    if(drive_link_swap_supported(drive_type())) {
        const bool swapped = modbus_lines_swapped();
        if(n > 0) add("\n");
        if(o == NOT_FOUND)
            add(swapped ? "Searched with RS485 lines = Swapped. A straight\ncable needs Advanced > RS485 lines = Normal."
                        : "Searched with RS485 lines = Normal. A cable with\nA and B swapped needs RS485 lines = Swapped.");
        else add("RS485 lines: %s", swapped ? "Swapped" : "Normal");
    }
    Serial.printf("recovery: result: %s\n%s\n", title, detail);

    lv_obj_add_flag(track, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(titleL, title);
    lv_obj_set_style_text_color(titleL, color, 0);
    show(body, detail);
    // A power cycle restarts drive and controller together: the normal app then connects at 9600.
    // Restarting only the controller would leave the drive on the old rate.
    lv_label_set_text(hintL, notSaved ? "Drive off 15 s, then on again"
                             : o == RECOVERED || o == POWER_CYCLE || o == LOST || o == STUCK ? "Drive off 15 s, then on: it connects by itself"
                                                                               : "Press = restart controller");
    pump();

    waitForPress();
    ESP.restart();
    for(;;) {}
}

// ---------------------------------------------------------------- RS485 link test ----
// Advanced > RS485 lines = Swapped (V2 board, TSE). With the lines swapped every bit is inverted at
// the transceiver; the UART inverts RX and TX back (modbus.cpp). Whether that gives a link good
// enough to run a servo on is measured here, on the drive itself:
//  1. quiet line, LINK_IDLE_MS, nothing sent: not a single byte may come in. The idle level now
//     rests on the drive's bias alone; a weak or missing bias shows up here as noise.
//  2. find the drive, swapped, at every rate it may be on (TSE_BAUDS: other firmware may have
//     changed PA72, see the recovery): it must answer, and as the selected drive (identify).
//  3. LINK_TEST_READS reads at that rate, short (the probe, 2 words) and long (10 words) in turn, all
//     of static settings: every one answered, intact (CRC), never refused, the same values each
//     time. No byte may come in outside a reply.
//  4. the quiet line once more, at that rate, after all that traffic.
// Pass = all of it, perfect (also when the drive is not on 9600: the screen then sends the user to
// Drive recovery, which runs with the lines swapped). The setting is the user's: Swapped stays
// stored whatever the outcome; the outcome is stored next to it (LINK_TEST_FLAG), the menu shows it
// and the result screen says what to do. Not found swapped: the same search with normal lines tells
// whether the cable is simply not swapped. Reads only: nothing is written to the drive.
#if BOARD_RS485_SWAP
namespace {
constexpr int LINK_TEST_READS = 300;      // about 15 s at 9600 8N2, less at a higher rate
constexpr uint32_t LINK_IDLE_MS = 1000;
constexpr int LINK_LONG_WORDS = 10;

struct LinkResult {
    bool found = false;            // the drive answered with the lines swapped ...
    uint32_t baud = 0;             // ... at this rate
    bool rightDrive = false;       // ... as the selected drive
    uint32_t normalBaud = 0;       // not found swapped: rate it answers at with normal lines (0 = none)
    int ok = 0, refused = 0, mismatched = 0;
    uint32_t lost = 0, damaged = 0, stray = 0, echo = 0;
    uint32_t idleNoise = 0;        // bytes on the quiet line, before and after
    uint32_t maxReplyMs = 0;
    bool noisy() const { return idleNoise + stray > 0; }
    bool pass() const {
        return found && rightDrive && ok == LINK_TEST_READS && refused == 0 && mismatched == 0 && lost == 0 &&
               damaged == 0 && !noisy();
    }
};

uint32_t listenQuiet() {
    modbus_stats_reset();
    pumpFor(LINK_IDLE_MS);
    return modbus_stats().strayBytes;
}

// Every rate the TSE may be on, the drive's probe read a few times at each. Returns the first
// answer (VALUE: values in lastRead; EXCEPTION: something answered) and its rate in baud.
Answer searchDrive(const DriveBackend& d, const Request& probe, bool swapped, uint32_t& baud) {
    modbus_set_lines_swapped(swapped);
    const int n = sizeof(TSE_BAUDS) / sizeof(TSE_BAUDS[0]);
    for(int i = 0; i < n; i++) {
        char detail[48];
        snprintf(detail, sizeof(detail), "%s lines, trying %lu baud", swapped ? "Swapped" : "Normal",
                 (unsigned long)TSE_BAUDS[i]);
        show(swapped ? "Looking for the drive with the RS485 lines swapped..."
                     : "No answer swapped. Trying normal lines...", detail);
        progress(i, n);
        openBus(TSE_BAUDS[i], d.bus.serialConfig);   // short reply timeout while searching
        for(int attempt = 0; attempt < 3; attempt++) {
            const Answer a = readReg(probe.reg, probe.count);
            if(a != NONE) {
                baud = TSE_BAUDS[i];
                return a;
            }
        }
    }
    return NONE;
}

void runLinkTest(const DriveBackend& d, LinkResult& res) {
    const Request probe = d.probe(0);
    uint16_t refShort[LINK_LONG_WORDS], refLong[LINK_LONG_WORDS];
    bool refLongValid = false;

    modbus_set_lines_swapped(true);
    openBus(d.bus.baud, d.bus.serialConfig);
    show("Listening to the quiet line (swapped)...");
    res.idleNoise = listenQuiet();
    Serial.printf("link test: %s, lines swapped, quiet line: %lu bytes\n", d.name, (unsigned long)res.idleNoise);

    const Answer a = searchDrive(d, probe, true, res.baud);
    res.found = a != NONE;
    if(!res.found) {
        if(searchDrive(d, probe, false, res.normalBaud) == NONE) res.normalBaud = 0;
        Serial.printf("link test: no answer swapped; normal lines: %s %lu\n", res.normalBaud ? "answers at" : "no answer",
                      (unsigned long)res.normalBaud);
        return;
    }
    res.rightDrive = a == VALUE && d.identify(probe) == Ident::FOUND;
    Serial.printf("link test: answers swapped at %lu baud: 0x%04X 0x%04X (%s)\n", (unsigned long)res.baud, lastRead[0],
                  lastRead[1], res.rightDrive ? d.name : "not this drive type");
    if(!res.rightDrive) return;
    memcpy(refShort, lastRead, probe.count * 2);

    char detail[48];
    snprintf(detail, sizeof(detail), "Found at %lu baud, %d reads", (unsigned long)res.baud, LINK_TEST_READS);
    show("Reading the drive over and over.\nNothing is written to it.", detail);
    openBus(res.baud, d.bus.serialConfig, d.bus.responseTimeoutMs);   // the normal reply timeout
    modbus_stats_reset();
    for(int i = 0; i < LINK_TEST_READS; i++) {
        const bool isLong = i & 1;
        const uint16_t count = isLong ? LINK_LONG_WORDS : probe.count;
        const uint32_t t0 = millis();
        const Answer r = readReg(probe.reg, count);
        const uint32_t ms = millis() - t0;
        if(r == VALUE) {
            res.ok++;
            if(ms > res.maxReplyMs) res.maxReplyMs = ms;
            if(isLong && !refLongValid) {
                memcpy(refLong, lastRead, count * 2);
                refLongValid = true;
            } else if(memcmp(isLong ? refLong : refShort, lastRead, count * 2) != 0) {
                res.mismatched++;
            }
        } else if(r == EXCEPTION) {
            res.refused++;
        }
        if(i % 10 == 0) progress(i, LINK_TEST_READS);
    }
    progress(LINK_TEST_READS, LINK_TEST_READS);
    const ModbusStats st = modbus_stats();
    res.lost = st.timeouts;
    res.damaged = st.badFrames;
    res.stray = st.strayBytes;
    res.echo = st.echoBytes;
    show("Listening to the quiet line again...", detail);
    res.idleNoise += listenQuiet();
    Serial.printf("link test: %d/%d ok, %lu lost, %lu damaged, %d refused, %d values changed, %lu stray bytes, "
                  "%lu echo bytes dropped (%lu requests), slowest %lu ms, quiet line: %lu bytes in total\n",
                  res.ok, LINK_TEST_READS, (unsigned long)res.lost, (unsigned long)res.damaged, res.refused,
                  res.mismatched, (unsigned long)res.stray, (unsigned long)res.echo, (unsigned long)st.requests,
                  (unsigned long)res.maxReplyMs, (unsigned long)res.idleNoise);
}
}

void drive_link_test_run() {
    const DriveBackend& d = drive();
    if(commStatus == COMM_CONNECTED) motorOff();   // stopped and servo off, the normal way (blocking)
    motor_setRPM = 0;
    modbus_wait_idle();
    uiInit("RS485 link test");
    lv_label_set_text(hintL, "Please wait, up to 30 s. The motor stays off.");

    LinkResult res;
    runLinkTest(d, res);
    modbus_end();

    // The setting is the user's: Swapped stays whatever the test says (stored before the test, see
    // io.cpp). The outcome is stored next to it, the menu shows it; the screen says what to do.
    const bool pass = res.pass();
    const LinkTest outcome = pass ? (res.baud == d.bus.baud ? LINK_OK : LINK_OK_BAUD)
                             : !res.found       ? (res.normalBaud ? LINK_NOT_SWAPPED : LINK_NO_ANSWER)
                             : !res.rightDrive  ? LINK_WRONG_DRIVE
                                                : LINK_UNSTABLE;
    pdata_set_flag(LINK_TEST_FLAG, outcome);
    Serial.printf("link test: %s (%s), RS485 lines: Swapped\n", pass ? "PASS" : "FAIL", link_test_text(outcome));

    // Result: title, what happened (body, 2 lines), then what it means and what to do, with the
    // numbers (detail, up to 4 short lines)
    const lv_color_t green = lv_color_hex(0x4AFF4A), yellow = lv_color_hex(0xFFD54A), red = lv_color_hex(0xFF5A5A);
    const char* title = "";
    const char* body = "";
    char detail[220] = "";
    lv_color_t color = red;
    int n = 0;
    auto add = [&](const char* fmt, auto... v) {
        if(n >= 0 && n < (int)sizeof(detail)) n += snprintf(detail + n, sizeof(detail) - n, fmt, v...);
    };
    switch(outcome) {
        case LINK_OK:
            title = "Link OK"; color = green;
            body = "Swapped lines work without a single error.";
            add("%d/%d replies intact, no noise on the line.\n", res.ok, LINK_TEST_READS);
            add("After the restart the drive connects as usual.");
            break;
        case LINK_OK_BAUD:
            title = "Link OK"; color = green;
            body = "Swapped lines work without a single error.";
            add("%d/%d replies intact, no noise on the line.\n", res.ok, LINK_TEST_READS);
            add("The drive is set to %lu baud, this controller\n", (unsigned long)res.baud);
            add("needs %lu: after the restart, run\nAdvanced > Drive recovery once.", (unsigned long)d.bus.baud);
            break;
        case LINK_NOT_SWAPPED:
            title = "Lines are not swapped"; color = yellow;
            body = "The drive only answers with normal lines: this cable is straight.";
            add("Set Advanced > RS485 lines back to Normal.\n");
            if(res.normalBaud != d.bus.baud)
                add("Then run Drive recovery: the drive is set\nto %lu baud.", (unsigned long)res.normalBaud);
            break;
        case LINK_NO_ANSWER:
            title = "No answer";
            body = "No drive answers, swapped or normal, at any baud rate.";
            add("Check that the drive is switched on and the\ncable is plugged in at both ends.\n");
            if(res.idleNoise) add("Noise on the quiet line: %lu bytes.\n", (unsigned long)res.idleNoise);
            add("Choose Swapped again to test once more.");
            break;
        case LINK_WRONG_DRIVE:
            title = "Wrong drive";
            body = "A drive answers with swapped lines, but not as a TSE.";
            add("Check Advanced > Drive type: the controller\nonly sets up the drive type selected there.");
            break;
        default:   // LINK_UNSTABLE
            title = "Link not stable";
            body = "Errors with the lines swapped: not safe to run the motor.";
            // The main cause first, in words
            if(res.noisy()) add("Noise: the drive's bias can't hold swapped\nlines quiet (%lu bytes).\n",
                                (unsigned long)(res.idleNoise + res.stray));
            else if(res.lost) add("The drive did not answer every read.\n");
            else if(res.damaged) add("Replies arrived damaged (bad checksum).\n");
            else if(res.mismatched) add("Replies came back with changed values.\n");
            else add("The drive refused some reads.\n");
            add("%d/%d ok, %lu lost, %lu damaged, %d changed\n", res.ok, LINK_TEST_READS, (unsigned long)res.lost,
                (unsigned long)res.damaged, res.mismatched);
            add("Check the cable, or set RS485 lines back to Normal.");
            break;
    }
    Serial.printf("link test: %s: %s\n%s\n", title, body, detail);

    lv_obj_add_flag(track, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(titleL, title);
    lv_obj_set_style_text_color(titleL, color, 0);
    show(body, detail);
    // Always clear what the setting is now
    lv_label_set_text(hintL, pass ? "Saved: Swapped.  Press = restart" : "Still saved: Swapped.  Press = restart");
    pump();

    waitForPress();
    ESP.restart();
    for(;;) {}
}
#endif  // BOARD_RS485_SWAP
