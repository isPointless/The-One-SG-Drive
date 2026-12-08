// Drive recovery: find a drive whose RS485 baud rate was changed by other firmware and set it
// back to the settings this firmware uses (9600 baud, no parity).
//
// Why: the "SG98-SG64" firmware (DanielC) has a baud rate tool that writes the drive's own
// communication setting, and the drive keeps it:
//  - JMC: P00-24 (register 0x2024) = 0x0303 / 0x0404 / 0x0505 / 0x0606 / 0x0707 for its
//    "9600 / 19200 / 38400 / 57600 / 115200" choices. Its connect sequence also writes the
//    CiA "Save" command (0x1010), so the setting is stored and survives a power cycle.
//  - TSE: PA72 (baud / 100) written to the EEPROM address (72, not the volatile 72 + 0x80).
// Everything else it writes (control mode, torque, rigidity, ...) is the same register set
// this firmware rewrites on every connect, so only the baud rate locks this firmware out.
//
// The recovery is a blocking mini app, only reachable from Advanced > Drive recovery while no
// drive is connected. It takes over the screen and the RS485 bus, and restarts the controller
// when done, so the normal (non-blocking) drive communication never sees any of it.
#pragma once
#include "drive.h"

bool drive_recovery_supported(DriveType type);   // drives that other firmware can re-baud
void drive_recovery_run();                       // does not return (restarts the controller)

// Drive reset (Advanced, only while connected): writes the settings this firmware stores on the drive
// back to their original, hardcoded values (DriveBackend::defaults), then stays on its result screen
// with the bus shut: no further write, no restart (that would set the drive up again). The user
// switches the grinder off. Same kind of blocking mini app as the recovery.
bool drive_reset_supported(DriveType type);      // drives with a defaults table (JMC, TSE)
void drive_reset_run();                          // does not return (waits for the power to go)

// RS485 link test (Advanced > RS485 lines = Swapped, V2 board + TSE): the bus with A/B swapped
// (RX/TX inverted), then a stability test against the drive. Runs every time Swapped is confirmed;
// Swapped stays stored whatever the outcome (the user's choice), the outcome is stored next to it
// (LINK_TEST_FLAG). Shows the result and what to do, restarts the controller on a press.
// Outcome of the last RS485 link test (drive_link_test_run), kept in NVS (pdata flag) for the menu
enum LinkTest : uint8_t { LINK_NOT_RUN, LINK_OK, LINK_OK_BAUD, LINK_NOT_SWAPPED, LINK_NO_ANSWER, LINK_WRONG_DRIVE,
                          LINK_UNSTABLE };
constexpr const char* LINK_TEST_FLAG = "rs485Test";
inline const char* link_test_text(uint8_t r) {
    switch(r) {
        case LINK_OK: return "passed";
        case LINK_OK_BAUD: return "passed, drive not at 9600";
        case LINK_NOT_SWAPPED: return "cable is not swapped";
        case LINK_NO_ANSWER: return "no answer";
        case LINK_WRONG_DRIVE: return "wrong drive type";
        case LINK_UNSTABLE: return "FAILED (not stable)";
        default: return "not run yet";
    }
}
inline bool link_test_passed(uint8_t r) { return r == LINK_OK || r == LINK_OK_BAUD; }
#if BOARD_RS485_SWAP
void drive_link_test_run();                      // does not return (restarts the controller)
#endif
