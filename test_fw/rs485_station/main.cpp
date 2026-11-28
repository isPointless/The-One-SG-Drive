// TOOL - RS485 station (env: tool-rs485-station-v2). Separate firmware, never part of the grinder build.
//
// Flash this onto a known-good SG64/98 drive PCB and leave it powered. It listens all the time
// and follows whatever board talks to it: a board in its self-test RS485 step is the master,
// fires PINGs (text + bit pattern) and this station echoes them back. Both directions of both
// transceivers are used. After a run it keeps listening, so the next board under test can be
// plugged in straight away - no reset needed. Two stations connected together test each other
// continuously (lower MAC = master, a new round 2 s after each one), with running totals.
//
// No screen needed:
//   - USB serial monitor (115200): live log of everything that happens + commands
//   - START button LED:  slow blink = listening   fast blink = testing
//                        on = last run PASS        triple blink = last run FAIL
// The display, if fitted, shows the same as before.
//
// Serial commands (letter + Enter):
//   h  help                    s  status + counters now
//   v  frame log on/off (every frame sent/received, CRC errors, junk bytes)
//   r  run again (as master: start a new round; as responder: ask the master)
//   q  quiet: heartbeat line every 2 s on/off
//
//   115200 baud 8N1, hardware RS485 half-duplex (UART1 RTS drives DE/RE#, as in the app)
//   500 round trips, PASS = every one answered with an intact echo
#include <Arduino.h>
#include <lvgl.h>
#include "boards/board.h"
#include "lcd.h"
#include "rs485_pair.h"

#ifndef BOARD_SG_DRIVE
#error "The RS485 station is for the SG PCB V2 only (env: tool-rs485-station-v2)"
#endif

namespace {

bool frameLog = false;
bool heartbeat = true;
uint32_t totalPass = 0, totalFail = 0;

// ---------------------------------------------------------------- display (optional) ----

lv_obj_t* titleLabel;
lv_obj_t* roleLabel;
lv_obj_t* statsLabel;
lv_obj_t* msgLabel;

void uiInit() {
    lcd_init();   // harmless without a display connected
    lv_obj_t* scr = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);   // no LVGL theme: screens are transparent by default
    lv_obj_set_style_text_color(scr, lv_color_white(), 0);
    titleLabel = lv_label_create(scr);
    lv_obj_set_style_text_font(titleLabel, &lv_font_montserrat_24, 0);
    lv_label_set_long_mode(titleLabel, LV_LABEL_LONG_DOT);   // never runs off the screen
    lv_obj_set_width(titleLabel, LCD_WIDTH - 16);
    lv_obj_align(titleLabel, LV_ALIGN_TOP_LEFT, 8, 4);
    roleLabel = lv_label_create(scr);
    lv_obj_set_style_text_font(roleLabel, &lv_font_montserrat_14, 0);
    lv_label_set_long_mode(roleLabel, LV_LABEL_LONG_DOT);
    lv_obj_set_width(roleLabel, LCD_WIDTH - 16);
    lv_obj_align(roleLabel, LV_ALIGN_TOP_LEFT, 8, 36);
    statsLabel = lv_label_create(scr);
    lv_obj_set_style_text_font(statsLabel, &lv_font_montserrat_16, 0);
    lv_label_set_long_mode(statsLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(statsLabel, LCD_WIDTH - 16);
    lv_obj_align(statsLabel, LV_ALIGN_TOP_LEFT, 8, 58);
    msgLabel = lv_label_create(scr);
    lv_obj_set_style_text_font(msgLabel, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(msgLabel, lv_palette_main(LV_PALETTE_YELLOW), 0);
    lv_label_set_long_mode(msgLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(msgLabel, LCD_WIDTH - 16);
    lv_obj_align(msgLabel, LV_ALIGN_BOTTOM_LEFT, 8, -6);
    lv_scr_load(scr);
    lcd_backlight(200);
}

void render(PairState state) {
    const PairStats& s = pair_stats();
    char text[140];
    snprintf(text, sizeof(text), "me %06llX   peer %06llX   %s",
             s.myMac & 0xFFFFFF, s.peerMac & 0xFFFFFF,
             s.peerMac == 0 ? "-" : s.master ? "MASTER" : "RESPONDER");
    lv_label_set_text(roleLabel, text);

    lv_color_t bg = lv_color_black();
    const char* title = "RS485 station";
    switch(state) {
        case PairState::Searching:
            snprintf(text, sizeof(text), "Listening...  tx %lu  rx %lu B / %lu fr\n"
                     "Connect a board in its self-test RS485 step.",
                     (unsigned long)s.txFrames, (unsigned long)s.rxBytes, (unsigned long)s.rxFrames);
            lv_label_set_text(statsLabel, text);
            lv_label_set_text(msgLabel, "Swipe right on a differential pair.");
            break;
        case PairState::Testing:
            title = s.master ? "Testing" : "Answering";
            bg = lv_color_make(0, 0, 60);
            lv_label_set_text(msgLabel, "");
            break;
        case PairState::Pass:
            title = "RS485 PASS";
            bg = lv_color_make(0, 80, 0);
            lv_label_set_text(msgLabel, "We just clicked. Same baud, same vibe. Next board?");
            break;
        case PairState::Fail:
            title = "RS485 FAIL";
            bg = lv_color_make(100, 0, 0);
            snprintf(text, sizeof(text), "%s - still listening.", pair_fail_reason());
            lv_label_set_text(msgLabel, text);
            break;
    }
    char titleBuf[64];
    snprintf(titleBuf, sizeof(titleBuf), "%s #%u  %lu/%lu ok", title, s.runs, (unsigned long)totalPass,
             (unsigned long)(totalPass + totalFail));
    lv_label_set_text(titleLabel, state == PairState::Searching ? title : titleBuf);
    lv_obj_set_style_bg_color(lv_scr_act(), bg, 0);

    if(state == PairState::Searching) return;
    if(s.master) {
        snprintf(text, sizeof(text), "ping %u / %u\nok %u   lost %u   bad %u   crc %lu\nrtt avg %lu us  max %lu us",
                 s.sent, PAIR_PINGS, s.ok, s.lost, s.corrupted, (unsigned long)s.crcErrors,
                 (unsigned long)s.rttAvgUs, (unsigned long)s.rttMaxUs);
    } else if(state == PairState::Testing) {
        snprintf(text, sizeof(text), "answered %u / %u\ncrc errors %lu   junk bytes %lu",
                 s.answered, PAIR_PINGS, (unsigned long)s.crcErrors, (unsigned long)s.junkBytes);
    } else {
        snprintf(text, sizeof(text), "answered %u\ntheir score %u ok / %u lost / %u bad\nmy CRC errors %lu   rtt %lu us",
                 s.answered, s.peerOk, s.peerLost, s.peerBad, (unsigned long)s.crcErrors, (unsigned long)s.rttAvgUs);
    }
    lv_label_set_text(statsLabel, text);
}

// ---------------------------------------------------------------- LED ----

void ledUpdate(PairState state) {
    const uint32_t t = millis();
    bool on = false;
    switch(state) {
        case PairState::Searching: on = (t % 1000) < 120; break;          // slow blink
        case PairState::Testing: on = (t % 200) < 100; break;             // fast blink
        case PairState::Pass: on = true; break;                           // on
        case PairState::Fail: {                                           // triple blink
            const uint32_t p = t % 1500;
            on = p < 750 && (p % 250) < 120;
            break;
        }
    }
    ledcWrite(PIN_BTN_LED, on ? 600 : 0);
}

// ---------------------------------------------------------------- serial monitor ----

void printHelp() {
    Serial.println("\nPAIR: commands (letter + Enter):");
    Serial.println("PAIR:   h  this help             s  status + counters now");
    Serial.println("PAIR:   v  frame log on/off      q  heartbeat line every 2 s on/off");
    Serial.println("PAIR:   r  run again (master: new round, responder: ask the master)");
    Serial.println("PAIR: LED: slow blink = listening, fast = testing, on = PASS, triple blink = FAIL\n");
}

void printStatus(PairState state) {
    const PairStats& s = pair_stats();
    Serial.printf("PAIR: [%s] role %s  peer %s%06llX  runs %u  (total %lu pass / %lu fail)\n", pair_state_name(state),
                  s.peerMac == 0 ? "-" : s.master ? "MASTER" : "RESPONDER",
                  s.peerMac == 0 ? "none " : s.peerIsStation ? "station " : "board ", s.peerMac & 0xFFFFFF, s.runs,
                  (unsigned long)totalPass, (unsigned long)totalFail);
    Serial.printf("PAIR:   bus   tx %lu frames  rx %lu bytes / %lu frames  crc %lu  junk %lu bytes  task %s\n",
                  (unsigned long)s.txFrames, (unsigned long)s.rxBytes, (unsigned long)s.rxFrames,
                  (unsigned long)s.crcErrors, (unsigned long)s.junkBytes, s.taskOk ? "ok" : "FAILED (polling)");
    if(state == PairState::Searching) return;
    if(s.master)
        Serial.printf("PAIR:   run   ping %u/%u  ok %u  lost %u  bad %u  rtt avg %lu us max %lu us\n",
                      s.sent, PAIR_PINGS, s.ok, s.lost, s.corrupted, (unsigned long)s.rttAvgUs,
                      (unsigned long)s.rttMaxUs);
    else
        Serial.printf("PAIR:   run   answered %u/%u\n", s.answered, PAIR_PINGS);
}

void printResult(PairState state) {
    const PairStats& s = pair_stats();
    Serial.println("PAIR: ==================================================");
    Serial.printf("PAIR:  RUN #%u  %s%s%s\n", s.runs, state == PairState::Pass ? "PASS" : "FAIL",
                  state == PairState::Fail ? " - " : "", state == PairState::Fail ? pair_fail_reason() : "");
    Serial.printf("PAIR:  partner %s %06llX, this station was %s\n", s.peerIsStation ? "station" : "board",
                  s.peerMac & 0xFFFFFF, s.master ? "MASTER" : "RESPONDER");
    if(s.master) {
        Serial.printf("PAIR:  pings %u/%u ok, %u lost, %u corrupted, rtt avg %lu us max %lu us\n",
                      s.ok, PAIR_PINGS, s.lost, s.corrupted, (unsigned long)s.rttAvgUs, (unsigned long)s.rttMaxUs);
    } else {
        Serial.printf("PAIR:  answered %u/%u pings\n", s.answered, PAIR_PINGS);
        if(state == PairState::Pass || s.peerOk || s.peerLost || s.peerBad)
            Serial.printf("PAIR:  master's verdict: %u ok, %u lost, %u corrupted, rtt avg %lu us\n",
                          s.peerOk, s.peerLost, s.peerBad, (unsigned long)s.rttAvgUs);
    }
    Serial.printf("PAIR:  my side: %lu CRC errors, %lu junk bytes\n", (unsigned long)s.crcErrors,
                  (unsigned long)s.junkBytes);
    Serial.printf("PAIR:  TOTAL since power-on: %lu pass, %lu fail\n", (unsigned long)totalPass,
                  (unsigned long)totalFail);
    Serial.println("PAIR: ==================================================");
    Serial.println("PAIR: still listening for the next board...");
}

void printFrames() {
    PairEvent e;
    static uint32_t lastDropped = 0;
    while(pair_log_next(e)) {
        switch(e.dir) {
            case 'T': Serial.printf("  %8lu  -> %-6s seq %-4u len %u\n", (unsigned long)e.ms, pair_frame_name(e.type), e.seq, e.len); break;
            case 'R': Serial.printf("  %8lu  <- %-6s seq %-4u len %u\n", (unsigned long)e.ms, pair_frame_name(e.type), e.seq, e.len); break;
            case 'C': Serial.printf("  %8lu  <- CRC ERROR (type %u, seq %u, len %u)\n", (unsigned long)e.ms, e.type, e.seq, e.len); break;
            case 'J': Serial.printf("  %8lu  <- JUNK %u bytes (no valid frame)\n", (unsigned long)e.ms, e.len); break;
        }
    }
    if(pair_log_dropped() != lastDropped) {
        Serial.printf("  (%lu frame log entries dropped - serial too slow)\n",
                      (unsigned long)(pair_log_dropped() - lastDropped));
        lastDropped = pair_log_dropped();
    }
}

void handleSerial(PairState state) {
    while(Serial.available()) {
        const char c = Serial.read();
        switch(c) {
            case 'h': case '?': printHelp(); break;
            case 's': printStatus(state); break;
            case 'v':
                frameLog = !frameLog;
                pair_log_enable(frameLog);
                Serial.printf("PAIR: frame log %s\n", frameLog ? "ON" : "OFF");
                break;
            case 'q':
                heartbeat = !heartbeat;
                Serial.printf("PAIR: heartbeat %s\n", heartbeat ? "ON" : "OFF");
                break;
            case 'r':
                Serial.println("PAIR: run again requested");
                pair_rerun();
                break;
            case '\r': case '\n': case ' ': break;
            default: Serial.printf("PAIR: unknown command '%c' (h = help)\n", c);
        }
    }
}

bool startPressed() {   // debounced press (external pull-up, active low)
    static bool last = true, stable = true;
    static uint32_t changedAt = 0;
    const bool level = digitalRead(PIN_BTN);
    if(level != last) { last = level; changedAt = millis(); }
    if(level != stable && millis() - changedAt > 30) {
        stable = level;
        return !level;
    }
    return false;
}

}  // namespace

void setup() {
    Serial.begin(115200);
    const uint32_t t0 = millis();
    while(!Serial && millis() - t0 < 2000) delay(10);   // give a monitor a moment to attach
    pinMode(PIN_BTN, INPUT);       // board has external pull-ups
    pinMode(PIN_ENC_BTN, INPUT);
    ledcAttach(PIN_BTN_LED, 2000, 10);
    uiInit();
    Serial.println("\nPAIR: ==== TOOL: RS485 station ====");
    pair_begin(true);   // station: always listening, follows the other board
    printHelp();
}

void loop() {
    static PairState lastState = PairState::Searching;
    static uint32_t lastUi = 0, lastBeat = 0, lastProgress = 0;
    static uint16_t lastRuns = 0;
    const PairState state = pair_poll();
    const PairStats& s = pair_stats();

    if(frameLog) printFrames();

    // New round (also when the board under test restarts mid-run)
    if(s.runs != lastRuns) {
        lastRuns = s.runs;
        Serial.printf("PAIR: >>> run #%u started with %s %06llX, this station is %s\n", s.runs,
                      s.peerIsStation ? "station" : "board", s.peerMac & 0xFFFFFF, s.master ? "MASTER" : "RESPONDER");
    }
    if(state != lastState) {
        Serial.printf("PAIR: state %s -> %s\n", pair_state_name(lastState), pair_state_name(state));
        if(state == PairState::Pass) totalPass++;
        if(state == PairState::Fail) totalFail++;
        if(state == PairState::Pass || state == PairState::Fail) printResult(state);
        lastState = state;
    }
    // Progress during a run, once a second
    if(state == PairState::Testing && millis() - lastProgress >= 1000) {
        lastProgress = millis();
        if(s.master) Serial.printf("PAIR:   ping %u/%u  ok %u  lost %u  bad %u  crc %lu\n", s.sent, PAIR_PINGS,
                                   s.ok, s.lost, s.corrupted, (unsigned long)s.crcErrors);
        else Serial.printf("PAIR:   answered %u/%u  crc %lu  junk %lu\n", s.answered, PAIR_PINGS,
                           (unsigned long)s.crcErrors, (unsigned long)s.junkBytes);
    }
    // Heartbeat while idle: proves the station is alive and shows whether anything arrives
    if(heartbeat && state != PairState::Testing && millis() - lastBeat >= 2000) {
        lastBeat = millis();
        Serial.printf("PAIR: [%s] tx %lu  rx %lu bytes / %lu frames  crc %lu  junk %lu\n", pair_state_name(state),
                      (unsigned long)s.txFrames, (unsigned long)s.rxBytes, (unsigned long)s.rxFrames,
                      (unsigned long)s.crcErrors, (unsigned long)s.junkBytes);
    }

    handleSerial(state);
    if(startPressed()) {
        Serial.println("PAIR: START pressed: run again");
        pair_rerun();
    }
    ledUpdate(state);

    if(millis() - lastUi > 100) {
        lastUi = millis();
        render(state);
    }
    lv_timer_handler();
    delay(1);
}
