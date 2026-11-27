// Board selection.
//
// Every supported PCB gets one header in this folder with its pin map and hardware
// options. The board is chosen with a build flag in platformio.ini (-DBOARD_xxx=1).
//
// To add a board:
//   1. copy board_sg_drive.h to board_<name>.h and fill in the pins/options
//   2. add an #elif below
//   3. add an [env:<name>] in platformio.ini with -DBOARD_<NAME>=1
#pragma once

#if defined(BOARD_SG_DRIVE)
#include "board_sg_drive.h"     // SG PCB V2 (The One)
#elif defined(BOARD_SG_V1)
#include "board_sg_v1.h"        // SG98 remote PCB V1 (REV0A)
#else
#error "No board selected: add -DBOARD_SG_DRIVE=1 or -DBOARD_SG_V1=1 to build_flags"
#endif
