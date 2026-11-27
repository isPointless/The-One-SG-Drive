#pragma once
#include "definitions.h"

void io_init();
void do_io();
void io_ignore_held_buttons();   // a button held right now must not count when released

// 0 = off, 1 = on, 2 = flashing, 3 = fading, 4 = flashing fast, 5 = flashing fastest, 100..200 = 0..100 %
void ledAction(uint8_t type);
