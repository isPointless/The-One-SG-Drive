#pragma once
#include "definitions.h"

void pdata_init();
void pdata_read();
void pdata_normalize(bool persist = true);

// 0 = all settings (defaults, first boot)
// 1 = calibration array
// 2 = the setting being edited (from state + menuXSelected)
// 3 = setRPM or setWeight (from state)
// 4 = GbW learned values
// 5 = last idle state (normal / GbW)
// 6 = forget stored scale
// 7 = store connected scale
// 8 = invalidate settings version (everything resets on next boot)
// 9 = GbW starting values for the selected drive type (after gbw_apply_drive_defaults)
void pdata_write(uint8_t what);

// Calibration done for the drive type that is selected now (cleared when the drive type changes)
bool pdata_calibration_valid();
// GbW torque -> grams factor learned for the selected drive type (0 = none yet)
float pdata_gbw_k();
void pdata_set_gbw_k(float k);
void pdata_set_calibration_valid(bool valid);

extern int16_t storedSetRPM;
extern uint32_t storedSetWeight;
