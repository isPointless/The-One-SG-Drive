// PCB self-test - see selftest.h.
//
// Operator flow (about 3 minutes): every step says on screen what to do. Yes/no questions are
// answered with an encoder press (YES) and START (NO); each step times out as a fail,
// so a dead button cannot hang the test. Everything is also logged on USB serial ("ST:").
#include "selftest.h"
#include <Arduino.h>
#include "encoder.h"
#include <Preferences.h>
#include <driver/gpio.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <lvgl.h>
#include "boards/board.h"
#if BOARD_SELFTEST   // boards without a factory self-test don't build any of this
#include "definitions.h"
#include "lcd.h"
#include "ui_safe.h"
#include "rs485_pair.h"
#include "build_id.h"

namespace {

// ---------------------------------------------------------------- results / NVS ----

constexpr const char* NVS_NS = "selftest";

// Status saved in NVS ("passed"): what the last completed run said about this board
constexpr uint8_t STATUS_NONE = 0;       // never run, or the last run failed: test at boot
constexpr uint8_t STATUS_PASSED = 1;
constexpr uint8_t STATUS_ACCEPTED = 2;   // operator override: counts as passed

// Re-run requested from the app menu: survives the software restart (not power-off)
constexpr uint32_t RERUN_MAGIC = 0x5E1F7E57;
RTC_NOINIT_ATTR uint32_t rerunRequest;
constexpr uint8_t MAX_RESULTS = 12;

struct Result {
    const char* name;
    bool pass;
    bool skipped;      // operator skipped it: not a failure, but shown as such in the summary
    char detail[56];
};
Result results[MAX_RESULTS];
uint8_t resultCount = 0;

void showResult(const Result& r);

void record(const char* name, bool pass, const char* fmt, ...) {
    if(resultCount >= MAX_RESULTS) return;
    Result& r = results[resultCount++];
    r.name = name;
    r.pass = pass;
    r.skipped = false;
    va_list args;
    va_start(args, fmt);
    vsnprintf(r.detail, sizeof(r.detail), fmt, args);
    va_end(args);
    Serial.printf("ST: %-10s %s  %s\n", name, pass ? "PASS" : "FAIL", r.detail);
    showResult(r);
}

uint8_t nvsGet(const char* key) {
    Preferences p;
    if(!p.begin(NVS_NS, true)) return 0;   // namespace does not exist yet
    const uint8_t v = p.getUChar(key, 0);
    p.end();
    return v;
}

void nvsSet(const char* key, uint8_t value) {
    Preferences p;
    p.begin(NVS_NS, false);
    p.putUChar(key, value);
    p.end();
}

// One line per check, for the About screen: "ok Display", "FAIL Encoder: ...", "skip RS485"
String resultsText() {
    String text;
    for(uint8_t i = 0; i < resultCount; i++) {
        text += results[i].skipped ? "skip " : results[i].pass ? "ok " : "FAIL ";
        text += results[i].name;
        if(!results[i].pass || results[i].skipped) { text += ": "; text += results[i].detail; }
        text += "\n";
    }
    return text;
}

void saveOutcome(uint8_t status, const String& extra = "") {
    Preferences p;
    p.begin(NVS_NS, false);
    p.putUChar("passed", status);
    p.putString("summary", resultsText() + extra);
    p.putString("fw", FW_BUILD_ID);
    p.end();
    Serial.printf("ST: saved status %u\n", status);
}

// ---------------------------------------------------------------- display ----

lv_obj_t* screen = nullptr;
lv_obj_t* titleLabel = nullptr;
lv_obj_t* textLabel = nullptr;
lv_obj_t* infoLabel = nullptr;
lv_obj_t* frame = nullptr;
lv_obj_t* timeLabel = nullptr;   // top right: countdown of the current wait
lv_obj_t* summaryBox = nullptr;  // summary screen: details + instructions, right-hand side
lv_obj_t* boxDetail = nullptr;
lv_obj_t* boxInfo = nullptr;
lv_obj_t* activeInfo = nullptr;  // where info() writes: infoLabel, or boxInfo on the summary
lv_obj_t* hintLabel = nullptr;

// Test counter shown in every title: "3/9  START button"
constexpr uint8_t TEST_COUNT = 8;   // = number of begin() calls in selftest_run()
uint8_t testNo = 0;                 // 0 = not inside a test (intro, summary)
const char* testName = "";

// Countdown for whatever the test is waiting for, so a wait never looks like a hang
uint32_t deadline = 0;   // millis() at timeout, 0 = no countdown
int32_t shownSeconds = -2;

void refreshTime() {
    if(!timeLabel) return;
    const int32_t left = deadline ? ((int32_t)(deadline - millis()) + 999) / 1000 : -1;
    const int32_t secs = left < 0 && deadline ? 0 : left;
    if(secs == shownSeconds) return;
    shownSeconds = secs;
    if(secs < 0) lv_label_set_text(timeLabel, "");
    else lv_label_set_text_fmt(timeLabel, LV_SYMBOL_REFRESH " %ld s", (long)secs);
}

void setDeadline(uint32_t ms) {
    deadline = ms ? millis() + ms : 0;
    if(deadline == 0 && ms) deadline = 1;
    refreshTime();
}

void setTitle(const char* title) {
    if(testNo) lv_label_set_text_fmt(titleLabel, "%u/%u  %s", testNo, TEST_COUNT, title);
    else lv_label_set_text(titleLabel, title);
}

void begin(const char* name) {
    testNo++;
    testName = name;
    setDeadline(0);
    Serial.printf("ST: ---- test %u/%u: %s ----\n", testNo, TEST_COUNT, name);
}

void checkOverride();

void pump(uint32_t ms = 0) {
    const uint32_t end = millis() + ms;
    do {
        checkOverride();
        refreshTime();
        lv_timer_handler();
        delay(5);
    } while((int32_t)(millis() - end) < 0);
}

void uiInit() {
    lcd_init();
    screen = lv_obj_create(nullptr);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(screen, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);   // no LVGL theme: screens are transparent by default
    lv_obj_set_style_text_color(screen, lv_color_white(), 0);

    titleLabel = lv_label_create(screen);
    lv_obj_set_style_text_font(titleLabel, &lv_font_montserrat_20, 0);
    // Top row: clear of the rounded corners (LCD_CORNER_R)
    const lv_coord_t topSide = max<lv_coord_t>(8, ui_row_inset(6, 24) + 3);
    lv_obj_align(titleLabel, LV_ALIGN_TOP_LEFT, topSide, 6);

    textLabel = lv_label_create(screen);
    lv_obj_set_style_text_font(textLabel, &lv_font_montserrat_16, 0);
    lv_label_set_long_mode(textLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(textLabel, LCD_WIDTH - 16);
    lv_obj_align(textLabel, LV_ALIGN_TOP_LEFT, 8, 36);

    infoLabel = lv_label_create(screen);
    lv_obj_set_style_text_font(infoLabel, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(infoLabel, lv_palette_main(LV_PALETTE_YELLOW), 0);
    lv_label_set_long_mode(infoLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(infoLabel, LCD_WIDTH - 16);
    // placed above the hint below, once the hint's height is known

    timeLabel = lv_label_create(screen);
    lv_obj_set_style_text_font(timeLabel, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(timeLabel, lv_palette_main(LV_PALETTE_CYAN), 0);
    lv_label_set_text(timeLabel, "");
    lv_obj_align(timeLabel, LV_ALIGN_TOP_RIGHT, -topSide, 8);

    // 1 px white frame on the outermost pixels: checks panel offset/orientation
    frame = lv_obj_create(screen);
    lv_obj_remove_style_all(frame);
    lv_obj_set_size(frame, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_border_width(frame, 1, 0);
    lv_obj_set_style_border_color(frame, lv_color_white(), 0);
    lv_obj_set_style_border_opa(frame, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(frame, LCD_CORNER_R, 0);   // follows the panel's rounded corners
    lv_obj_add_flag(frame, LV_OBJ_FLAG_HIDDEN);

    // Always visible: how to get out without finishing
    hintLabel = lv_label_create(screen);
    lv_obj_set_style_text_font(hintLabel, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(hintLabel, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_label_set_text(hintLabel, "Hold START + encoder press 3 s = accept board, skip test");
    {
        // Centred, as wide as the rounded corners allow at the bottom; wraps if it must
        const lv_coord_t h = lv_font_get_line_height(&lv_font_montserrat_12);
        const lv_coord_t side = max<lv_coord_t>(8, ui_row_inset(LCD_HEIGHT - 4 - h, h) + 3);
        lv_label_set_long_mode(hintLabel, LV_LABEL_LONG_WRAP);
        lv_obj_set_width(hintLabel, LCD_WIDTH - 2 * side);
        lv_obj_set_style_text_align(hintLabel, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(hintLabel, LV_ALIGN_BOTTOM_MID, 0, -4);
        lv_obj_update_layout(hintLabel);
        const lv_coord_t hintH = lv_obj_get_height(hintLabel);
        lv_obj_align(infoLabel, LV_ALIGN_BOTTOM_LEFT, 8, -(4 + hintH + 2));
    }

    // Summary screen only: failure details + yellow instructions in a box on the right
    summaryBox = lv_obj_create(screen);
    lv_obj_remove_style_all(summaryBox);
    lv_obj_clear_flag(summaryBox, LV_OBJ_FLAG_SCROLLABLE);
    // Right of the 140 px result list; its bottom corner stays inside the rounded panel corner
    const lv_coord_t boxBottom = max<lv_coord_t>(6, ui_edge_clearance(6));
    lv_obj_set_size(summaryBox, LCD_WIDTH - 160, LCD_HEIGHT - 32 - boxBottom);
    lv_obj_align(summaryBox, LV_ALIGN_TOP_RIGHT, -6, 32);
    lv_obj_set_style_border_width(summaryBox, 1, 0);
    lv_obj_set_style_border_color(summaryBox, lv_palette_main(LV_PALETTE_YELLOW), 0);
    lv_obj_set_style_border_opa(summaryBox, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(summaryBox, 4, 0);
    lv_obj_set_style_bg_color(summaryBox, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(summaryBox, LV_OPA_50, 0);
    lv_obj_set_style_pad_all(summaryBox, 5, 0);
    boxDetail = lv_label_create(summaryBox);
    lv_obj_set_style_text_font(boxDetail, &lv_font_montserrat_12, 0);
    lv_label_set_long_mode(boxDetail, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(boxDetail, LCD_WIDTH - 172);
    lv_obj_align(boxDetail, LV_ALIGN_TOP_LEFT, 0, 0);
    boxInfo = lv_label_create(summaryBox);
    lv_obj_set_style_text_font(boxInfo, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(boxInfo, lv_palette_main(LV_PALETTE_YELLOW), 0);
    lv_label_set_long_mode(boxInfo, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(boxInfo, LCD_WIDTH - 172);
    lv_obj_align(boxInfo, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_obj_add_flag(summaryBox, LV_OBJ_FLAG_HIDDEN);

    lv_scr_load(screen);
    lv_refr_now(nullptr);
    lcd_backlight(200);
}

void ui(const char* title, const char* text) {
    setTitle(title);
    lv_label_set_text(textLabel, text);
    lv_label_set_text(infoLabel, "");
    pump();
}

void info(const char* fmt, ...) {
    char buf[96];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    lv_label_set_text(activeInfo ? activeInfo : infoLabel, buf);
}

// After each check: PASS/FAIL on screen for a moment, so the operator sees what happened
void showResult(const Result& r) {
    if(!screen) return;
    setDeadline(0);
    lv_obj_set_style_text_color(infoLabel, lv_palette_main(r.pass ? LV_PALETTE_GREEN : LV_PALETTE_RED), 0);
    lv_label_set_text_fmt(infoLabel, "%s %s %s: %s", r.pass ? LV_SYMBOL_OK : LV_SYMBOL_CLOSE, r.name,
                          r.pass ? "PASS" : "FAIL", r.detail);
    pump(r.pass ? 1200 : 2500);
    lv_obj_set_style_text_color(infoLabel, lv_palette_main(LV_PALETTE_YELLOW), 0);
    lv_label_set_text(infoLabel, "");
}

// START + encoder press held together for 3 s, anywhere in the test: accept the board as it is.
// Armed only after both buttons were released once (they may be held to start the test).
bool overrideArmed = false;

[[noreturn]] void acceptBoard(const char* why) {
    Serial.printf("ST: board accepted by operator (%s)\n", why);
    nvsSet("stress", 0);   // an override during the load run is not a crash
    saveOutcome(STATUS_ACCEPTED, String("accepted by operator: ") + why + "\n");
    lv_obj_set_style_bg_color(screen, lv_color_make(90, 60, 0), 0);
    lv_obj_add_flag(summaryBox, LV_OBJ_FLAG_HIDDEN);
    activeInfo = nullptr;
    lv_obj_set_style_text_font(textLabel, &lv_font_montserrat_16, 0);
    lv_label_set_recolor(textLabel, false);
    lv_obj_set_width(textLabel, LCD_WIDTH - 16);
    lv_obj_align(textLabel, LV_ALIGN_TOP_LEFT, 8, 36);
    testNo = 0;
    lv_label_set_text(titleLabel, "BOARD ACCEPTED");
    lv_label_set_text(textLabel, "Saved as accepted (operator override).\nThe test will not run again at boot.\n"
                                 "Re-run it any time from Menu > About.");
    lv_label_set_text(infoLabel, "Starting the grinder app...");
    for(int i = 0; i < 60; i++) { lv_timer_handler(); delay(50); }
    ESP.restart();
    for(;;) {}
}

void checkOverride() {
    static uint32_t heldSince = 0;
    const bool both = !digitalRead(PIN_BTN) && !digitalRead(PIN_ENC_BTN);
    if(!both) { heldSince = 0; overrideArmed = true; return; }
    if(!overrideArmed) return;
    if(heldSince == 0) heldSince = millis();
    else if(millis() - heldSince > 3000) acceptBoard("skipped");
}

void setBackground(lv_color_t c) {
    lv_obj_set_style_bg_color(screen, c, 0);
}

// ---------------------------------------------------------------- buttons (answers) ----

// Simple polled debouncer for answers and the press test (25 ms, like the app's JC_Button).
struct Debounced {
    uint8_t pin;
    bool stable;      // true = released (high)
    bool last;
    uint32_t changedAt;
};

bool releasedEvent(Debounced& b) {
    const bool level = digitalRead(b.pin);
    if(level != b.last) { b.last = level; b.changedAt = millis(); }
    if(level != b.stable && millis() - b.changedAt >= 25) {
        b.stable = level;
        return level;    // went high again = released after a press
    }
    return false;
}

Debounced encPress = {PIN_ENC_BTN, true, true, 0};
Debounced startBtn = {PIN_BTN, true, true, 0};

void resetAnswers() {
    encPress.stable = encPress.last = digitalRead(PIN_ENC_BTN);
    startBtn.stable = startBtn.last = digitalRead(PIN_BTN);
}

// 1 = encoder press (yes), 0 = START (no), -1 = timeout
int8_t askYesNo(uint32_t timeoutMs) {
    resetAnswers();
    setDeadline(timeoutMs);
    int8_t answer = -1;
    const uint32_t start = millis();
    while(millis() - start < timeoutMs) {
        if(releasedEvent(encPress)) { answer = 1; break; }
        if(releasedEvent(startBtn)) { answer = 0; break; }
        pump();
    }
    setDeadline(0);
    return answer;
}

bool waitEncoderPress(uint32_t timeoutMs) {
    resetAnswers();
    const uint32_t start = millis();
    while(millis() - start < timeoutMs) {
        if(releasedEvent(encPress)) return true;
        pump();
    }
    return false;
}

// ---------------------------------------------------------------- steps ----

void stepSystem() {
    begin("System");
    ui("System", "Checking chip, flash and the previous run...");
    const esp_reset_reason_t reason = esp_reset_reason();
    Serial.printf("ST: chip %s rev %d, %d cores, %lu MHz, flash %lu MB, heap %lu, reset %d\n",
                  ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(),
                  (unsigned long)ESP.getCpuFreqMHz(), (unsigned long)(ESP.getFlashChipSize() >> 20),
                  (unsigned long)ESP.getFreeHeap(), (int)reason);
    const bool flashOk = ESP.getFlashChipSize() >= 8UL * 1024 * 1024;
    record("Flash", flashOk, "%lu MB (need 8)", (unsigned long)(ESP.getFlashChipSize() >> 20));

    // A reset during the previous full-load run (brownout, crash) is a power/hardware problem
    if(nvsGet("stress")) {
        nvsSet("stress", 0);
        record("Prev. run", false, "reset during load test (reason %d)", (int)reason);
    } else if(reason == ESP_RST_BROWNOUT) {
        record("Prev. run", false, "brownout reset");
    }
}

// External pull-up present: a high line must stay high against the internal ~45k pull-down
// (10k to 3.3 V against 45k to GND still reads high; a missing pull-up reads low).
// What this catches: line shorted to GND or switch stuck closed (low at rest), missing/open
// pull-up (pulled low by the internal pull-down). A line shorted to 3V3 looks the same as a
// good pull-up at rest - the press test (stepButtons) catches that: it never goes low.
enum class Pull : uint8_t { Holds, Weak, Changed };

Pull pullupCheck(uint8_t pin) {
#if !BOARD_STRONG_PULLUPS
    // Pull-ups behind series resistors (V1): the internal pull-down would pull the line low on a
    // good board, so only check that the line rests high (not shorted to GND, switch open).
    return digitalRead(pin) ? Pull::Holds : Pull::Changed;
#else
    const bool before = digitalRead(pin);
    gpio_pulldown_en((gpio_num_t)pin);
    delay(3);
    const bool during = digitalRead(pin);
    gpio_pulldown_dis((gpio_num_t)pin);
    delay(1);
    const bool after = digitalRead(pin);
    if(!before || !after) return Pull::Changed;   // line went low on its own (switch closed)
    return during ? Pull::Holds : Pull::Weak;
#endif
}

void stepPullups() {
    begin("Pull-ups");
    ui("Pull-ups", "Checking the button pull-ups. Do not press the buttons.");
    pump(300);
    char fails[56] = "";
    bool ok = true;
    auto fail = [&](const char* name, const char* what) {
        ok = false;
        strlcat(fails, name, sizeof(fails));
        strlcat(fails, what, sizeof(fails));
    };

    // Buttons rest released (open), so their lines must be high right now
    const uint8_t buttons[] = {PIN_BTN, PIN_ENC_BTN};
    const char* buttonNames[] = {"START", "ENC PRESS"};
    for(uint8_t i = 0; i < 2; i++) {
        pinMode(buttons[i], INPUT);   // no internal pulls, as in the app
        const Pull r = pullupCheck(buttons[i]);
        Serial.printf("ST: pull-up %s: %s\n", buttonNames[i],
                      r == Pull::Holds ? "ok" : r == Pull::Weak ? "WEAK" : "LOW");
        if(r == Pull::Weak) fail(buttonNames[i], " weak ");
        else if(r == Pull::Changed) fail(buttonNames[i], " low/pressed ");
    }

    // Encoder contacts may rest open or closed depending on type and position, so each line
    // is checked whenever it happens to be high; the operator turns the knob if needed.
    const uint8_t encPins[] = {PIN_ENC_A, PIN_ENC_B};
    const char* encNames[] = {"ENC A", "ENC B"};
    Pull encResult[2] = {Pull::Changed, Pull::Changed};   // Changed = not measured yet
    pinMode(PIN_ENC_A, INPUT);
    pinMode(PIN_ENC_B, INPUT);
    const uint32_t start = millis();
    setDeadline(20000);
    while(millis() - start < 20000) {
        for(uint8_t i = 0; i < 2; i++) {
            if(encResult[i] == Pull::Changed && digitalRead(encPins[i])) encResult[i] = pullupCheck(encPins[i]);
        }
        if(encResult[0] != Pull::Changed && encResult[1] != Pull::Changed) break;
        if(millis() - start > 300) {
            lv_label_set_text(textLabel, "Turn the knob slowly, a few clicks either way.");
            info("Waiting for %s%s to go high", encResult[0] == Pull::Changed ? "A " : "",
                 encResult[1] == Pull::Changed ? "B" : "");
        }
        pump(5);
    }
    for(uint8_t i = 0; i < 2; i++) {
        Serial.printf("ST: pull-up %s: %s\n", encNames[i],
                      encResult[i] == Pull::Holds ? "ok" : encResult[i] == Pull::Weak ? "WEAK" : "never high");
        if(encResult[i] == Pull::Weak) fail(encNames[i], " weak ");
        else if(encResult[i] == Pull::Changed) fail(encNames[i], " never high ");
    }
    record("Pull-ups", ok, ok ? "all 4 inputs pulled up" : "%s", fails);
}

void stepDisplay() {
    struct { lv_color_t c; const char* name; } colours[] = {
        {lv_color_make(255, 0, 0), "RED"},
        {lv_color_make(0, 255, 0), "GREEN"},
        {lv_color_make(0, 0, 255), "BLUE"},
        {lv_color_white(), "WHITE"},
        {lv_color_black(), "BLACK"},
    };
    begin("Display");
    ui("Display", "Watch the screen colours.");
    for(auto& col : colours) {
        setBackground(col.c);
        char t[32];
        snprintf(t, sizeof(t), "Display: %s", col.name);
        setTitle(t);
        lv_obj_set_style_text_color(screen, col.c.full == lv_color_white().full ? lv_color_black() : lv_color_white(), 0);
        pump(800);
    }
    setBackground(lv_color_black());
    lv_obj_set_style_text_color(screen, lv_color_white(), 0);
    lv_obj_clear_flag(frame, LV_OBJ_FLAG_HIDDEN);
    ui("Display",
       "Were the colours RED, GREEN, BLUE, WHITE, BLACK, and is the thin white frame "
       "visible all the way round, corners included?\nEncoder press = YES   START = NO");
    const int8_t answer = askYesNo(60000);
    lv_obj_add_flag(frame, LV_OBJ_FLAG_HIDDEN);
    record("Display", answer == 1, answer == 1 ? "colours and edges OK" : answer == 0 ? "operator: NOT OK" : "no answer");
}

// Each button pressed once: proves the switch, its line and the input work (and catches a line
// shorted to 3V3, which the pull-up test cannot see). No edge counting: the RC filters are
// verified with a scope (button ~1.5 ms, encoder ~250 us) and the app debounces anyway.
bool waitPress(Debounced& b, uint32_t timeoutMs) {
    b.stable = b.last = digitalRead(b.pin);
    setDeadline(timeoutMs);
    bool pressed = false, released = false;
    const uint32_t start = millis();
    while(millis() - start < timeoutMs) {
        const bool level = digitalRead(b.pin);
        if(level != b.last) { b.last = level; b.changedAt = millis(); }
        if(level != b.stable && millis() - b.changedAt >= 25) {
            b.stable = level;
            if(!level) { pressed = true; info("Pressed - now release"); }
            else if(pressed) { released = true; break; }
        }
        pump(5);
    }
    setDeadline(0);
    return pressed && released;
}

void stepButtons() {
    begin("Buttons");
    ui("Buttons", "Press and release START once.");
    const bool startOk = waitPress(startBtn, 30000);
    record("START", startOk, startOk ? "press and release seen" : "no press seen (timeout)");

    ui("Buttons", "Press and release the ENCODER once (push the knob in).");
    const bool encOk = waitPress(encPress, 30000);
    record("Enc. press", encOk, encOk ? "press and release seen" : "no press seen (timeout)");
}

void stepEncoder() {
    QuadEncoder enc;
    enc.begin(PIN_ENC_A, PIN_ENC_B);

    // Same conversion as the app (io.cpp): positive = increase
    auto clicks = [&]() {
        return (int32_t)(-(int64_t)enc.count() * ENC_DIRECTION) / ENC_COUNTS_PER_DETENT;
    };

    bool ok = true;
    char why[56] = "";

    // a) Exactly one click: proves direction and counts per detent, whatever the rest state
    //    of the contacts (one detent = one full quadrature cycle = 4 counts from any phase).
    begin("Encoder");
    ui("Encoder", "Turn the knob ONE click CLOCKWISE.");
    uint32_t start = millis();
    setDeadline(60000);
    int64_t lastRaw = 0;
    uint32_t stableSince = 0;
    bool moved = false;
    while(millis() - start < 60000) {
        const int64_t raw = (int64_t)enc.count();
        if(raw != lastRaw) { lastRaw = raw; stableSince = millis(); }
        if(raw != 0 && millis() - stableSince >= 500) { moved = true; break; }   // settled in a detent
        info("raw count %lld", raw);
        pump(10);
    }
    const int64_t rawOne = (int64_t)enc.count();
    const int64_t expectedOne = -(int64_t)ENC_COUNTS_PER_DETENT * ENC_DIRECTION;   // app: +1 click
    if(!moved) { ok = false; strlcpy(why, "no movement (timeout)", sizeof(why)); }
    else if(rawOne == -expectedOne) { ok = false; strlcpy(why, "reversed: flip ENC_DIRECTION", sizeof(why)); }
    else if(rawOne != expectedOne) {
        ok = false;
        snprintf(why, sizeof(why), "1 click = %lld counts, expected %lld", rawOne, expectedOne);
    }

    // b) Many clicks and back to the start: no lost or extra steps
    bool clicked = false;
    if(ok) {
        ui("Encoder", "Now turn CLOCKWISE 10 clicks or more (any amount), then press the encoder.");
        start = millis();
        setDeadline(60000);
        resetAnswers();
    }
    while(ok && millis() - start < 60000) {
        info("Clicks: %ld   (raw %lld)", (long)clicks(), (int64_t)enc.count());
        if(releasedEvent(encPress)) { clicked = true; break; }
        pump(20);
    }
    const int64_t rawCw = (int64_t)enc.count();
    const int32_t cw = clicks();
    if(!ok) {}   // part a) already failed, keep its reason
    else if(!clicked) { ok = false; strlcpy(why, "timeout", sizeof(why)); }
    else if(cw < 0) { ok = false; snprintf(why, sizeof(why), "reversed (%ld): flip ENC_DIRECTION", (long)cw); }
    else if(cw < 10) { ok = false; snprintf(why, sizeof(why), "only %ld clicks clockwise", (long)cw); }
    else if(rawCw % ENC_COUNTS_PER_DETENT != 0) {
        ok = false;
        snprintf(why, sizeof(why), "%lld counts: not %d per click", rawCw, ENC_COUNTS_PER_DETENT);
    }

    if(ok) {
        ui("Encoder", "Now turn COUNTER-CLOCKWISE until the screen shows 0, then press the encoder.");
        start = millis();
        setDeadline(60000);
        clicked = false;
        resetAnswers();
        while(millis() - start < 60000) {
            info("Clicks: %ld   (raw %lld)", (long)clicks(), (int64_t)enc.count());
            if(releasedEvent(encPress)) { clicked = true; break; }
            pump(20);
        }
        if(!clicked) { ok = false; strlcpy(why, "timeout", sizeof(why)); }
        else if((int64_t)enc.count() != 0) {
            ok = false;
            snprintf(why, sizeof(why), "back at %lld counts, not 0 (lost steps)", (int64_t)enc.count());
        }
    }

    enc.end();
    Serial.printf("ST: encoder %ld clicks cw, raw %lld\n", (long)cw, rawCw);
    if(ok) record("Encoder", true, "%ld clicks there and back, no steps lost", (long)cw);
    else record("Encoder", false, "%s", why);
}

void stepLed() {
    begin("Button LED");
    ui("Button LED", "Watch the START button LED: it fades up and down twice, then blinks 3 times.");
    ledcAttach(PIN_BTN_LED, 2000, 10);
    for(int rep = 0; rep < 2; rep++) {
        for(int v = 0; v <= 1023; v += 16) { ledcWrite(PIN_BTN_LED, v); pump(8); }
        for(int v = 1023; v >= 0; v -= 16) { ledcWrite(PIN_BTN_LED, v); pump(8); }
    }
    for(int i = 0; i < 3; i++) {
        ledcWrite(PIN_BTN_LED, 1023); pump(250);
        ledcWrite(PIN_BTN_LED, 0); pump(250);
    }
    ledcWrite(PIN_BTN_LED, 200);
    ui("Button LED", "Did the LED fade smoothly and blink 3 times?\nEncoder press = YES   START = NO");
    const int8_t answer = askYesNo(60000);
    ledcWrite(PIN_BTN_LED, 0);
    record("Button LED", answer == 1, answer == 1 ? "fade and blink OK" : answer == 0 ? "operator: NOT OK" : "no answer");
}

// ---- RS485 against a partner board ----

void stepRs485() {
    begin("RS485");
    ui("RS485",
       "Connect the RS485 port to the RS485 station (tool-rs485-station-v2) or to "
       "a board that is also in this step.\nSTART = skip this test");
    pair_begin();
    resetAnswers();
    const uint32_t start = millis();
    uint32_t lastUi = 0;
    setDeadline(120000);
    PairState state = PairState::Searching;
    bool skipped = false;
    for(;;) {
        state = pair_poll();
        checkOverride();
        if(state == PairState::Pass || state == PairState::Fail) break;
        if(state == PairState::Searching) {
            if(releasedEvent(startBtn)) { skipped = true; break; }
            if(millis() - start > 120000) break;   // nobody there and nobody pressed skip
        }
        if(millis() - lastUi > 100) {   // keep the bus loop tight; the screen is secondary
            lastUi = millis();
            const PairStats& s = pair_stats();
            if(state == PairState::Searching)
                info("Looking for a partner...  START = skip\ntx %lu  rx %lu bytes / %lu frames",
                     (unsigned long)s.txFrames, (unsigned long)s.rxBytes, (unsigned long)s.rxFrames);
            else if(s.master) info("ping %u/%u  ok %u  lost %u  bad %u  crc %lu", s.sent, PAIR_PINGS,
                                    s.ok, s.lost, s.corrupted, (unsigned long)s.crcErrors);
            else info("answered %u/%u  crc errors %lu", s.answered, PAIR_PINGS, (unsigned long)s.crcErrors);
            if(state != PairState::Searching) setDeadline(0);   // partner found: the timeout no longer applies
            refreshTime();
            lv_timer_handler();
        }
        delay(1);
    }
    pair_end();

    const PairStats& s = pair_stats();
    if(skipped) {
        record("RS485", true, "skipped by operator");
        results[resultCount - 1].skipped = true;
    } else if(state == PairState::Searching) {
        record("RS485", false, "no partner found (START = skip)");
    } else if(state == PairState::Fail) {
        record("RS485", false, "%s (%s)", pair_fail_reason(), s.master ? "master" : "responder");
    } else if(s.master) {
        record("RS485", true, "%u/%u ok, rtt %lu us", s.ok, PAIR_PINGS, (unsigned long)s.rttAvgUs);
    } else {
        record("RS485", true, "%u answered, partner %u/%u ok", s.answered, s.peerOk, PAIR_PINGS);
    }
}

// ---- full-load run ----

constexpr uint32_t STRESS_MS = 15000;
constexpr uint8_t SEEDS = 16;
float reference[SEEDS];

float workload(uint32_t seed) {
    float x = 0.37f + seed * 0.013f;
    float acc = 0.0f;
    for(int i = 0; i < 1500; i++) {
        x = sinf(x) * 1.3f + cosf(x * 0.7f) + sqrtf(fabsf(x) + 1.0f);
        acc += x * 0.5f - acc * 0.001f;
    }
    return acc;
}

struct CoreStats {
    volatile uint32_t runs;
    volatile uint32_t mismatches;
};
CoreStats core0 = {}, core1 = {};
volatile bool stressRunning = false;

bool checkRun(uint32_t i, CoreStats& s) {
    const float r = workload(i % SEEDS);
    const bool same = memcmp(&r, &reference[i % SEEDS], sizeof(float)) == 0;
    if(!same) s.mismatches++;
    s.runs++;
    return same;
}

void core0Task(void*) {
    uint32_t i = 0;
    while(stressRunning) {
        checkRun(i++, core0);
        if((i & 7) == 0) vTaskDelay(1);   // let the idle task feed the task watchdog
    }
    vTaskDelete(nullptr);
}

void stepStress() {
    begin("Full load");
    ui("Full load", "15 s: both cores at full load, display redrawn continuously, LED on.\nDo not switch off.");
    for(uint8_t s = 0; s < SEEDS; s++) reference[s] = workload(s);
    nvsSet("stress", 1);   // a reset during the run is reported on the next boot

    memset((void*)&core0, 0, sizeof(core0));
    memset((void*)&core1, 0, sizeof(core1));
    stressRunning = true;
    xTaskCreatePinnedToCore(core0Task, "stress0", 4096, nullptr, 1, nullptr, 0);
    ledcAttach(PIN_BTN_LED, 2000, 10);
    ledcWrite(PIN_BTN_LED, 1023);

    const uint32_t heapStart = ESP.getFreeHeap();
    float tMin = 200, tMax = -50;
    uint32_t frames = 0, i = 0, lastFrame = 0;
    const uint32_t start = millis();
    setDeadline(STRESS_MS);
    while(millis() - start < STRESS_MS) {
        checkRun(i++, core1);
        checkOverride();
        if(millis() - lastFrame >= 40) {   // full-screen redraw: whole frame over SPI DMA
            lastFrame = millis();
            setBackground(lv_color_hsv_to_rgb((frames * 7) % 360, 100, 60));
            const float t = temperatureRead();
            if(t < tMin) tMin = t;
            if(t > tMax) tMax = t;
            info("%lus  core0 %lu  core1 %lu runs  %.0f C  errors %lu",
                 (unsigned long)((millis() - start) / 1000), (unsigned long)core0.runs,
                 (unsigned long)core1.runs, t, (unsigned long)(core0.mismatches + core1.mismatches));
            refreshTime();
            lv_timer_handler();
            frames++;
        }
    }
    stressRunning = false;
    delay(50);
    ledcWrite(PIN_BTN_LED, 0);
    setBackground(lv_color_black());
    nvsSet("stress", 0);

    const uint32_t errors = core0.mismatches + core1.mismatches;
    const uint32_t heapDrop = heapStart > ESP.getFreeHeap() ? heapStart - ESP.getFreeHeap() : 0;
    const bool ok = errors == 0 && tMax < 85.0f && heapDrop < 4096 && core0.runs > 0 && core1.runs > 0;
    Serial.printf("ST: load %lu+%lu runs (%.1f/s per core), %lu frames, %.0f..%.0f C, heap -%lu, errors %lu\n",
                  (unsigned long)core0.runs, (unsigned long)core1.runs, core1.runs * 1000.0f / STRESS_MS,
                  (unsigned long)frames, tMin, tMax, (unsigned long)heapDrop, (unsigned long)errors);
    record("Full load", ok, "%lu errors, %.0f-%.0f C, %lu frames",
           (unsigned long)errors, tMin, tMax, (unsigned long)frames);
}

// ---------------------------------------------------------------- summary ----

// Summary: left = one short coloured line per check, right = box with the reasons for any
// FAIL/skip and the (yellow) instructions, so nothing overlaps.
bool showSummary() {
    bool allPass = true;
    for(uint8_t i = 0; i < resultCount; i++) allPass &= results[i].pass;
    String list, details;
    for(uint8_t i = 0; i < resultCount; i++) {
        const Result& r = results[i];
        if(r.skipped) list += "#B0B0B0 - ";
        else if(r.pass) list += "#40FF40 " LV_SYMBOL_OK " ";
        else list += "#FF5050 " LV_SYMBOL_CLOSE " ";
        list += r.name;
        list += "#\n";
        if(!r.pass || r.skipped) {
            details += r.name;
            details += ": ";
            details += r.detail;
            details += "\n";
        }
    }
    if(!details.length()) details = "All checks passed.";
    testNo = 0;
    setDeadline(0);
    lv_obj_add_flag(hintLabel, LV_OBJ_FLAG_HIDDEN);   // the summary has its own instructions
    lv_obj_set_style_text_font(textLabel, &lv_font_montserrat_12, 0);
    lv_label_set_recolor(textLabel, true);
    lv_obj_set_width(textLabel, 140);
    lv_obj_align(textLabel, LV_ALIGN_TOP_LEFT, 8, 32);
    ui(allPass ? "SELF-TEST PASSED" : "SELF-TEST FAILED", list.c_str());
    lv_label_set_text(boxDetail, details.c_str());
    lv_label_set_text(boxInfo, "");
    lv_obj_clear_flag(summaryBox, LV_OBJ_FLAG_HIDDEN);
    activeInfo = boxInfo;
    setBackground(allPass ? lv_color_make(0, 70, 0) : lv_color_make(90, 0, 0));
    Serial.printf("ST: ==== %s ====\n", allPass ? "PASSED" : "FAILED");
    return allPass;
}

}  // namespace

// ---------------------------------------------------------------- public ----

bool selftest_passed() {
    return nvsGet("passed") != STATUS_NONE;
}

SelftestRecord selftest_load() {
    SelftestRecord r = {STATUS_NONE, "", ""};
    Preferences p;
    if(!p.begin(NVS_NS, true)) return r;
    r.status = p.getUChar("passed", STATUS_NONE);
    r.summary = p.getString("summary", "");
    r.fw = p.getString("fw", "");
    p.end();
    return r;
}

void selftest_store(const SelftestRecord& r) {
    Preferences p;
    p.begin(NVS_NS, false);
    p.putUChar("passed", r.status);
    p.putString("summary", r.summary);
    p.putString("fw", r.fw);
    p.end();
}

String selftest_about_text() {
    const SelftestRecord r = selftest_load();
    String text = "Self-test: ";
    if(r.status == STATUS_PASSED) text += "PASSED";
    else if(r.status == STATUS_ACCEPTED) text += "ACCEPTED (override)";
    else text += r.summary.length() ? "FAILED" : "not run";
    if(r.fw.length()) text += "  (fw " + r.fw + ")";
    // Compact: failed/skipped/override lines in full, passed checks on one line
    String okNames, other;
    int from = 0;
    while(from < (int)r.summary.length()) {
        int end = r.summary.indexOf('\n', from);
        if(end < 0) end = r.summary.length();
        const String line = r.summary.substring(from, end);
        from = end + 1;
        if(line.startsWith("ok ")) okNames += (okNames.length() ? ", " : "") + line.substring(3);
        else if(line.length()) other += "\n" + line;
    }
    if(okNames.length()) text += "\nok: " + okNames;
    text += other;
    return text;
}

void selftest_request_rerun() {
    rerunRequest = RERUN_MAGIC;
}

bool selftest_required() {
    if(rerunRequest == RERUN_MAGIC) {   // from Menu > About
        rerunRequest = 0;
        return true;
    }
#if defined(SELFTEST_ALWAYS) && SELFTEST_ALWAYS
    return true;
#else
    // A deep-sleep wake-up is the app coming back: never test then
    if(esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_UNDEFINED) return false;
    // Re-run on request: START and the encoder press both held for 1 s at power-on
    pinMode(PIN_BTN, INPUT);
    pinMode(PIN_ENC_BTN, INPUT);
    const uint32_t start = millis();
    bool bothHeld = true;
    while(millis() - start < 1000) {
        if(digitalRead(PIN_BTN) || digitalRead(PIN_ENC_BTN)) { bothHeld = false; break; }
        delay(10);
    }
    if(bothHeld) {
        Serial.println("ST: re-run requested (both buttons held)");
        return true;
    }
#if BOARD_SELFTEST_AUTO
    return !selftest_passed();
#else
    return false;   // this board only runs it on request (buttons held, Menu > About)
#endif
#endif
}

void selftest_run() {
    Serial.printf("ST: ==== PCB self-test, %s, fw %s ====\n", BOARD_PCB_VERSION, FW_BUILD_ID);
    // Claim the inputs as GPIO before anything reads them. selftest_required() only does this
    // on the "buttons held at power-on" path: the selftest builds and a re-run from the
    // menu skip it, and digitalRead() on an unclaimed pin floods the log with warnings.
    // No internal pulls: the board has external 10k pull-ups.
    for(uint8_t pin : {PIN_BTN, PIN_ENC_BTN, PIN_ENC_A, PIN_ENC_B}) pinMode(pin, INPUT);
    uiInit();
    ui("PCB SELF-TEST", "Release all buttons.\n\nTo accept this board without testing: hold START and the encoder pressed "
                        "together for 3 s at any time.");
    const uint32_t releaseStart = millis();   // a stuck/low line is reported by the pull-up step
    while((!digitalRead(PIN_BTN) || !digitalRead(PIN_ENC_BTN)) && millis() - releaseStart < 5000) pump(20);
    pump(2500);

    for(;;) {
        resultCount = 0;
        testNo = 0;
        lv_obj_clear_flag(hintLabel, LV_OBJ_FLAG_HIDDEN);
        stepSystem();
        stepPullups();
        stepDisplay();
        stepButtons();
        stepEncoder();
        stepLed();
        stepRs485();
        stepStress();

        if(showSummary()) {
            saveOutcome(STATUS_PASSED);
#if defined(SELFTEST_ALWAYS) && SELFTEST_ALWAYS
            info("Test build: encoder press = run again");
            waitEncoderPress(UINT32_MAX);
#else
            info("Saved. Encoder press = start the grinder app");
            waitEncoderPress(UINT32_MAX);
            ESP.restart();
#endif
        } else {
            // Saved as failed: the test runs again at the next boot, unless accepted here.
            saveOutcome(STATUS_NONE);
            info("Encoder press = run again\nHold START 3 s = accept board anyway (saved, no retest)");
            resetAnswers();
            uint32_t startHeldSince = 0;
            for(;;) {
                if(releasedEvent(encPress)) break;
                if(!digitalRead(PIN_BTN) && digitalRead(PIN_ENC_BTN)) {
                    if(startHeldSince == 0) startHeldSince = millis();
                    if(millis() - startHeldSince > 3000) acceptBoard("after a failed test");
                } else {
                    startHeldSince = 0;
                }
                pump(20);
            }
        }
        // back to the normal test layout
        lv_obj_add_flag(summaryBox, LV_OBJ_FLAG_HIDDEN);
        activeInfo = nullptr;
        lv_obj_set_style_text_font(textLabel, &lv_font_montserrat_16, 0);
        lv_label_set_recolor(textLabel, false);
        lv_obj_set_width(textLabel, LCD_WIDTH - 16);
        lv_obj_align(textLabel, LV_ALIGN_TOP_LEFT, 8, 36);
        setBackground(lv_color_black());
    }
}

#endif  // BOARD_SELFTEST
