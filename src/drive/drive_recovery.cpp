// Drive recovery - see drive_recovery.h.
//
// Flow (blocking; seconds for a drive on 115200, about 15 s to search everything):
//  1. Search: every baud rate (and for JMC every framing) gets READS only - nothing is written
//     until the drive is found. A valid reply OR a valid exception frame means "the drive is here".
//  2. Decide: already 9600 + no parity = nothing to fix. Otherwise work out the value for 9600.
//  3. Write it, then look where the drive answers: at 9600 (took effect at once, as the manual
//     says P00-24 does), still at the old rate (takes effect at the drive's restart), or nowhere
//     (it went to a third rate: the table was wrong - search again and correct, up to 3 rounds).
//     JMC: store it (0x1010 "Save") wherever it answers: Modbus writes are RAM-only otherwise.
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
#include "../ui_safe.h"

namespace {

// ---------------------------------------------------------------- registers ----

constexpr uint16_t JMC_REG_COMM = 0x2024;        // P00-24, hex address scheme (as all 0x2GII writes)
constexpr uint16_t JMC_REG_COMM_DEC = 24;        // P00-24, decimal scheme (DanielC's fallback read)
constexpr uint16_t JMC_REG_STATUS = 0x6041;      // status word: only used to see if the drive is there
constexpr uint16_t JMC_REG_STORE = 0x1010;       // CiA store parameters: "Save" = 0x6576 0x6173
constexpr uint16_t JMC_COMM_MANUAL_9600 = 0x0002;   // manual table: 9600, no parity (factory value)
constexpr uint16_t TSE_REG_BAUD = 72;            // PA72 = baud / 100 (EEPROM address, not 72 + 0x80)
constexpr uint16_t TSE_BAUD_9600 = 96;

constexpr uint32_t TARGET_BAUD = 9600;
// Users report 0x0707 on the panel after DanielC's "115200". His own probe only scans
// 9600..115200 8N1, so a drive his firmware kept working with is on one of those: 115200 first.
// Option 7 is 256000 in the manual (one page says 25600): both are tried, last.
constexpr uint32_t JMC_BAUDS[] = {9600, 115200, 19200, 38400, 57600, 4800, 2400, 256000, 25600};
constexpr uint32_t TSE_BAUDS[] = {9600, 19200, 38400, 57600, 115200};   // DanielC's TSE choices

struct Framing { uint32_t config; const char* name; bool parity; };
// We send 1 stop bit: a drive set to 2 stop bits takes that fine (the normal JMC link does exactly
// this against the factory setting), so 8N1 covers both no-parity settings.
constexpr Framing JMC_FRAMINGS[] = {{SERIAL_8N1, "8N1", false}, {SERIAL_8E1, "8E1", true}, {SERIAL_8O1, "8O1", true}};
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
    detailL = row(&lv_font_montserrat_14, lv_color_hex(0xC8C8C8), 0, 20);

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
            char detail[40];
            snprintf(detail, sizeof(detail), "Trying %lu baud %s", (unsigned long)bauds[bi], framings[fi].name);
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

// Write the 9600 setting, find out where the drive answers, store it there (JMC).
// P00-24 takes effect at once per the manual, but DanielC's tool says "power cycle the drive",
// so both are handled. Either way the user restarts the drive afterwards: that is the proof
// the stored value is the right one (the normal app then connects at 9600 by itself).
Outcome apply(bool jmc, const Found& f, uint16_t target) {
    const Framing normal = jmc ? JMC_FRAMINGS[0] : TSE_FRAMINGS[0];
    char detail[48];
    snprintf(detail, sizeof(detail), "Register %u: 0x%04X -> 0x%04X", f.reg, f.raw, target);
    show("Setting the drive to 9600 baud...", detail);

    writeState = WRITTEN;
    const Answer w = writeReg(f.reg, target);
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
        openBus(TARGET_BAUD, normal.config);
        if(readReg(f.reg) == VALUE || (jmc && readReg(JMC_REG_STATUS) != NONE)) {
            Serial.printf("recovery: answers at 9600 now (readback 0x%04X)\n", lastRead[0]);
            if(jmc) jmcStore(TARGET_BAUD, normal.config);
            return RECOVERED;
        }
        openBus(f.baud, f.framing.config);
        const Answer r = readReg(f.reg);
        if(r == VALUE) {
            Serial.printf("recovery: still at the old rate, readback 0x%04X\n", lastRead[0]);
            // Unchanged = refused (in silence). Changed = accepted, active at the drive's
            // restart; not necessarily == target (the drive may drop digits P00-24 doesn't use).
            if(f.rawValid && lastRead[0] == f.raw) return REFUSED;
            if(jmc) jmcStore(f.baud, f.framing.config);
            return POWER_CYCLE;
        }
        if(r == EXCEPTION) oldException = true;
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
struct Note { bool valid; uint16_t value; uint16_t mask; uint32_t baud; };

Note loadNote() {
    Preferences p;
    Note n = {false, 0, 0, 0};
    if(!p.begin("drvrecov", true)) return n;
    n.valid = p.getBool("valid", false);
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
    p.putUShort("value", value);
    p.putUShort("mask", mask);
    p.putULong("baud", baud);
    p.end();
}

Outcome recoverJmc(Found& first, uint16_t& target) {
    first = scan(true);
    if(!first.found) return NOT_FOUND;
    if(first.baud == TARGET_BAUD && !first.framing.parity) return ALREADY_OK;

    Found f = first;
    uint16_t mask = 0x000F;
    int offset = 0;
    const Note note = loadNote();
    if(!f.rawValid) {
        Serial.printf("recovery: P00-24 unreadable: factory value\n");
    } else if(note.valid && f.raw == note.value && f.baud == note.baud) {
        // Our own value from an earlier run, still at the rate it was written at: it waits for
        // the drive's restart. Store it (again) and have the drive restarted.
        target = f.raw;
        writeState = ALREADY_IN;
        Serial.printf("recovery: P00-24 = 0x%04X written by an earlier run, waiting for a drive restart\n", f.raw);
        jmcStore(f.baud, f.framing.config);
        return POWER_CYCLE;
    } else if(note.valid && f.raw == note.value && (offset = learnOffset(f.raw, note.mask, f.baud)) != INT_MIN) {
        // Our own value, but the drive restarted onto another rate than 9600: wrong table
        mask = note.mask;
        Serial.printf("recovery: earlier value 0x%04X landed on %lu baud: table offset %d\n", f.raw, (unsigned long)f.baud, offset);
    } else if((mask = baudMask(f.raw, manualCode(f.baud))) != 0) {
        offset = 0;   // the manual's table
    } else if((mask = baudMask(f.raw, manualCode(f.baud) + 1)) != 0) {
        offset = 1;   // DanielC's table
    } else if((offset = learnOffset(f.raw, 0x000F, f.baud)) != INT_MIN) {
        mask = 0x000F;   // no known table fits: .0 is the baud digit, its offset is what it is
    } else {
        // Nothing fits at all: a value that waits for a restart (written by something else)
        target = f.raw;
        writeState = ALREADY_IN;
        Serial.printf("recovery: P00-24 = 0x%04X does not match %lu baud: pending value\n", f.raw, (unsigned long)f.baud);
        jmcStore(f.baud, f.framing.config);
        return POWER_CYCLE;
    }

    for(int round = 0; round < MAX_ROUNDS; round++) {
        if(!f.rawValid) target = JMC_COMM_MANUAL_9600;
        else {
            target = setNibbles(f.raw, mask, manualCode(TARGET_BAUD) + offset);
            if(f.framing.parity) target &= ~0x00F0;   // .1 = 0: no parity (DanielC never sets parity)
        }
        Serial.printf("recovery: round %d: P00-24 = 0x%04X at %lu baud, offset %d -> 0x%04X\n", round + 1, f.raw,
                      (unsigned long)f.baud, offset, target);
        saveNote(target, mask, f.baud);
        const Outcome o = apply(true, f, target);
        if(o != MOVED) return o;

        // Switched, but to a third rate: find it. Where it went tells the real table.
        Serial.printf("recovery: no answer at 9600 or %lu after the write: searching again\n", (unsigned long)f.baud);
        const uint16_t written = target;
        const uint16_t writtenMask = mask;
        f = scan(true);
        if(!f.found) return LOST;
        if(f.baud == TARGET_BAUD && !f.framing.parity) {
            jmcStore(TARGET_BAUD, JMC_FRAMINGS[0].config);
            return RECOVERED;
        }
        Serial.printf("recovery: it went to %lu baud %s\n", (unsigned long)f.baud, f.framing.name);
        if(!f.rawValid) return LOST;
        offset = learnOffset(written, writtenMask, f.baud);   // the digit we wrote took it there
        if(offset == INT_MIN) return LOST;
        mask = writtenMask;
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
    lv_label_set_text(hintL, "Please wait...");
    Serial.printf("recovery: %s drive\n", jmc ? "JMC" : "TSE");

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
    // TSE: PA72 is written at its EEPROM address, so a write that took is saved
    const char* saved = !jmc || storeState == STORE_OK ? "saved" : "NOT saved";
    char detail[160] = "";
    if(f.found) {
        int n = snprintf(detail, sizeof(detail), "Found at: %lu baud, %s\n%s was: %s",
                         (unsigned long)f.baud, f.framing.name, regName, was);
        char* rest = detail + n;
        const size_t left = sizeof(detail) - n;
        if(writeState == NOT_WRITTEN) snprintf(rest, left, "\nNothing written");
        else if(writeState == ALREADY_IN) snprintf(rest, left, "\nWaiting for drive restart, %s", saved);
        else if(o == REFUSED) snprintf(rest, left, "\nTried: %s (refused)", wrote);
        else if(o == LOST) snprintf(rest, left, "\nWritten: %s, no answer after", wrote);
        else snprintf(rest, left, "\nWritten: %s (9600 baud), %s", wrote, saved);
    }
    Serial.printf("recovery: result: %s\n%s\n", title, detail);

    lv_obj_add_flag(track, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(titleL, title);
    lv_obj_set_style_text_color(titleL, color, 0);
    show(body, detail);
    // A power cycle restarts drive and controller together: the normal app then connects at 9600.
    // Restarting only the controller would leave the drive on the old rate.
    lv_label_set_text(hintL, notSaved ? "Drive off 15 s, then on again"
                             : o == RECOVERED || o == POWER_CYCLE || o == LOST ? "Drive off 15 s, then on: it connects by itself"
                                                                               : "Press = restart controller");
    pump();

    waitForPress();
    ESP.restart();
    for(;;) {}
}
