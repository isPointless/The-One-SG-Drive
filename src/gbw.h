#pragma once
#include "definitions.h"
#include <BLEScale.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

enum SCALE_STATUS { SCALE_DISCONNECTED, SCALE_CONNECTED, SCALE_CONNECTING, SCALE_LOST, INVALID_SCALE_STATUS };

extern BLEScale scale;
extern volatile int32_t currentWeight;     // mg
extern volatile SCALE_STATUS scaleStatus;

// Shared between the scale task and the main loop - take scaleMutex
extern SemaphoreHandle_t scaleMutex;
extern String scale_mac;            // currently connected scale
extern String scale_name;
extern String scale_connect_mac;    // stored scale to connect to ("" = any)
extern String scale_connect_name;

// Scale task (core 0)
void scales_init();
void gbwVitals();

// Main loop
void do_gbw();
void gbw_apply_drive_defaults();   // GbW starting values for the selected drive type (saved)
bool gbw_resume_pending();         // ran out of beans: START (same cup) grinds the rest; shown as error 108
void gbw_disconnect_for_sleep();
