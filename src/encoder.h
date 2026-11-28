// Quadrature rotary encoder on the ESP32-S3 pulse counter (ESP-IDF 5 pulse_cnt driver).
// Replaces the ESP32Encoder library, which is built on the legacy driver/pcnt.h that ESP-IDF 5
// deprecates. Full-quadrature (x4) counting, same count direction as ESP32Encoder::attachFullQuad,
// so ENC_DIRECTION and ENC_COUNTS_PER_DETENT in the board headers keep their meaning.
#pragma once
#include <stdint.h>
#include <driver/pulse_cnt.h>

class QuadEncoder {
public:
    // Inputs without internal pull-ups or pull-downs: every board has external pull-ups.
    bool begin(int pinA, int pinB);
    void end();
    int32_t count() const;   // raw count since begin()/clear()
    void clear();

private:
    pcnt_unit_handle_t unit = nullptr;
    pcnt_channel_handle_t chanA = nullptr;
    pcnt_channel_handle_t chanB = nullptr;
    bool running = false;
};
