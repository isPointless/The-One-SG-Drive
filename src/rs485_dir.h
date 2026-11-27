// RS485 direction control shared by the drive bus (drive/modbus.cpp) and the self-test pair test
// (rs485_pair.cpp). Both run UART1 in hardware RS485 half-duplex mode: its RTS output is high for
// exactly the duration of an outgoing frame and drives the transceiver's DE.
//   - DE and RE# tied together on the PCB (V2): nothing more to do.
//   - Separate RE# pin (V1): the same RTS signal is routed to that pin too, through the GPIO
//     matrix - electrically the same as a wire between DE and RE#.
#pragma once
#include <Arduino.h>
#include <esp_rom_gpio.h>
#include <soc/gpio_sig_map.h>
#include "boards/board.h"

// Call after the UART is in RS485 mode with RTS on PIN_RS485_DE.
inline void rs485_route_re() {
#if PIN_RS485_RE >= 0
    pinMode(PIN_RS485_RE, OUTPUT);
    esp_rom_gpio_connect_out_signal(PIN_RS485_RE, U1RTS_OUT_IDX, false, false);
#endif
}

// UART stopped: RE# back to a plain GPIO, receiver off (lowest power; held in deep sleep).
inline void rs485_release_re() {
#if PIN_RS485_RE >= 0
    pinMode(PIN_RS485_RE, OUTPUT);
    digitalWrite(PIN_RS485_RE, HIGH);
#endif
}
