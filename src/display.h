#pragma once
#include "definitions.h"

extern bool dimmed;                        // display dimmed after DIM_AFTER_MIN of no activity
extern volatile bool disp_updateRequired;  // something changed: refresh the values

void display_init();
bool display_starting();
void update_display();   // call every loop
void display_off();

// Perceptual brightness scale shared by the display and the button LED: level 0 = off,
// 1..10 = PWM 1..10, then each level multiplies the PWM by the same factor up to maxPwm at
// BRIGHTNESS_LEVELS (the eye sees brightness roughly logarithmically).
uint16_t perceptual_pwm(int level, uint16_t maxPwm);
int perceptual_level(int pwm, uint16_t maxPwm);   // inverse (settings migration)
uint8_t display_brightness_pwm(int level);        // display: 1..BRIGHTNESS_LEVELS -> PWM 1..255
