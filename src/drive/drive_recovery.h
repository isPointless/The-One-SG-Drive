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
