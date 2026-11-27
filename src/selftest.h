// PCB self-test (factory check of a freshly built SG64/98 drive PCB).
//
// Runs before the grinder app when the board has not passed it yet (flag in NVS), when
// START and the encoder button are both held at power-on, when re-run from Menu > About,
// or on every boot in the sg-drive-v2-selftest / sg-drive-v1-selftest builds. After a pass (or an operator override)
// the app starts as normal and the test is skipped from then on: the only cost for the app
// is one NVS read at boot.
//
// Checks: external pull-ups (buttons, encoder: shorts to GND, missing pull-ups), display
// (colours, edges), START and encoder press (each pressed once: switch + line work), encoder
// (direction, counts per detent, no lost steps there and back), button LED, RS485 against a partner board (skippable), and a 15 s
// full-load run (both cores floating point, full-screen DMA redraws, LED on).
//
// Operator override: hold START + encoder press for 3 s at any time, or START for 3 s on the FAIL
// screen. The board is then saved as "accepted" and not tested again at boot.
#pragma once
#include <Arduino.h>

struct SelftestRecord {
    uint8_t status;    // 0 = not passed (test at boot), 1 = passed, 2 = accepted (override)
    String summary;    // one line per check
    String fw;         // build ID of the firmware that ran the test
};

bool selftest_required();        // call early in setup(), before pdata_init()
void selftest_run();             // does not return (restarts into the app)
void selftest_request_rerun();   // run the test at the next (software) restart

bool selftest_passed();          // passed or accepted
SelftestRecord selftest_load();  // used to keep the record across a settings wipe
void selftest_store(const SelftestRecord& record);
String selftest_about_text();    // status + results, for Menu > About
