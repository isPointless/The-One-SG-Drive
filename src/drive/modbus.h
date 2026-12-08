// Modbus RTU over RS485 (master side).
//
// Same API as the original comm.h so the drive backends read the same:
//  - writeSingleRegister / writeMultipleRegisters / readRegister send a request (non-blocking)
//  - receive() is polled; it returns the register address once a valid reply is in
//  - writeConfirm / writeMultipleConfirm / readReturn are the blocking variants
//
// The bus is reply-driven (standard Modbus RTU master behaviour), not timed:
//  - one request at a time; a new request is refused while a reply is still expected
//  - a reply is complete as soon as all its expected bytes are in, or - for exception and
//    damaged frames - after 3.5 characters of silence on the line
//  - the next request may start once the line has been quiet for the inter-frame gap
//    (at least 3.5 characters, the Modbus minimum, or the drive's minGapMs if larger)
//  - no reply within responseTimeoutMs after the request ends: the transaction is dropped
//  - stray bytes while idle (a late reply) keep the line "busy", so we never talk over them
//
// Each drive brings its own BusProfile (baud, framing, timing).
#pragma once
#include <Arduino.h>

#define SLAVE_ID 0x01
#define FUNC_READ_HOLDING_REGISTERS 0x03
#define FUNC_WRITE_SINGLE_REGISTER 0x06
#define FUNC_WRITE_MULTIPLE_REGISTERS 0x10
#define MODBUS_EXCEPTION 0x603F   // returned by receive() for an exception (error) frame; code in errorCode.
                                  // The bus layer sets no app error: the backend decides (error 3 or not)

struct BusProfile {
    uint32_t baud;
    uint32_t serialConfig;       // SERIAL_8N1, SERIAL_8N2, ...
    uint16_t responseTimeoutMs;  // no reply this long after the request ended = no reply
    uint16_t minGapMs;           // quiet line before the next request (never below 3.5 chars)
    uint16_t idleIntervalMs;     // telemetry poll interval while not running
    uint16_t activeIntervalMs;   // telemetry poll interval while running (0 = as fast as the bus allows)
};

// RS485 A/B swapped in the cable (some TSE cables: the drive end has A and B the other way round
// on the USB-C pair). Swapping A and B inverts the differential signal, so the UART inverts both
// RX and TX: data and idle level are right again, DE (RTS) stays as it is. Taken over by the next
// modbus_init(); false = the normal, unchanged behaviour. See modbus.cpp for what it changes.
void modbus_set_lines_swapped(bool swapped);
bool modbus_lines_swapped();

// Bus counters (since modbus_init or modbus_stats_reset): the link test reads them, serial logs them
struct ModbusStats {
    uint32_t requests;      // sent
    uint32_t timeouts;      // no byte at all within responseTimeoutMs
    uint32_t badFrames;     // a reply came in but was damaged (CRC, length, address, function)
    uint32_t strayBytes;    // bytes while no reply was expected (noise, late replies)
    uint32_t echoBytes;     // lines swapped: our own transmission's 0x00 dropped before a reply
};
const ModbusStats& modbus_stats();
void modbus_stats_reset();

void modbus_init(const BusProfile& profile);
void modbus_end();          // UART off, DE held low (receive); used before deep sleep
const BusProfile& modbus_profile();
bool modbus_busy();         // a request is out and its reply (or timeout) is still pending
bool modbus_ready();        // a new request may go out now (nothing pending, inter-frame gap over)
void modbus_wait_idle();    // block until the current transaction has finished; its reply is discarded

bool writeSingleRegister(uint16_t reg_addr, uint16_t value);
bool writeMultipleRegisters(uint16_t reg_addr_start, uint16_t reg_count,
                            uint16_t data1, uint16_t data2 = 0, uint16_t data3 = 0, uint16_t data4 = 0);
bool readRegister(uint16_t reg_addr, uint16_t reg_count);
int16_t receive();

bool writeConfirm(uint16_t reg_addr, uint16_t value);
bool writeMultipleConfirm(uint16_t reg_addr_start, uint16_t reg_count,
                          uint16_t data1, uint16_t data2 = 0, uint16_t data3 = 0, uint16_t data4 = 0);
bool readConfirm(uint16_t reg_addr, uint16_t reg_count);    // true = valid reply, values in lastRead
// First register, or 0xFFFF (-1) on failure - which is also a valid value: only for registers
// that can't hold 0xFFFF, use readConfirm() otherwise
int16_t readReturn(uint16_t reg_addr, uint16_t reg_count);

uint16_t modbus_crc16(const uint8_t* buf, int length);

extern uint16_t lastRead[];        // register values of the last reply
extern uint8_t lastRequestType;    // 0 = write single, 100+n = read n registers, 200+n = write n registers
extern uint16_t lastRegAddr;
extern uint16_t errorCode;         // exception code of the last error frame (shown with error 3)
extern int16_t commCounter;        // requests sent minus replies received
