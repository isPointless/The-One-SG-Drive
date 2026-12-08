#include "modbus.h"
#include <esp_task_wdt.h>
#include "../rs485_dir.h"
#include "../boards/board.h"
#include "../main.h"

uint16_t lastRead[20] = {0};
uint8_t lastRequestType = 0;
uint16_t lastRegAddr = 0;
uint16_t errorCode = 0;
int16_t commCounter = 0;

// Direction control is done by the UART itself (RS485 half-duplex mode), see rs485_dir.h.
//
// Lines swapped (modbus_set_lines_swapped): A and B change places, the transceiver sees every bit
// inverted, so the UART inverts RX and TX (the driver output, the receiver input). With that:
//   - idle: the drive's bias holds its A above its B = our B above our A. The receiver outputs
//     low, inverted = high = idle (mark) again. Without that bias (drive off, cable out) the
//     transceiver's own fail-safe gives high = a held break after the inversion: nothing comes in,
//     the requests time out as with no drive.
//   - transmit: the UART's TX idles low now, which drives our B above our A = the drive's A above
//     its B = mark. DE (RTS) is not inverted: it still frames the outgoing bytes exactly.
//   - our own frame: DE and RE# are tied (V2), so while we send the receiver is off and its output
//     floats to the pull-up (high). Normally that is idle; inverted it is a low line: one 0x00
//     (framing error / break) per request lands in the RX buffer before the reply. A Modbus reply
//     never starts with 0x00 (it starts with the slave id), so a 0x00 before the first reply byte is
//     dropped (counted as echoBytes). The UART keeps sending while its receiver sees that low:
//     the core's RS485 half-duplex mode sets "transmit while receiver busy" (rs485rxby_tx_en).
// Normal lines: none of this is active, everything runs exactly as before.

namespace {
HardwareSerial& bus = Serial1;   // UART1; USB-CDC (Serial) and UART0 are not touched
BusProfile profile = {9600, SERIAL_8N1, 200, 10, 1000, 60};

uint8_t request[20] = {0};
uint8_t response[32] = {0};     // bytes of the reply being received
uint8_t rxLen = 0;
uint16_t requestCrc = 0;

// Transaction state. Times are micros(); compare through elapsedUs() so wrap-around is harmless.
bool inFlight = false;          // request sent, reply not complete yet
bool frameReady = false;        // a complete reply sits in response[] for receive() to parse
uint32_t txEndUs = 0;           // when the request is completely on the wire (computed)
uint32_t lastRxUs = 0;          // last time a byte arrived
uint32_t idleSinceUs = 0;       // the line has been quiet since then
bool linesSwapped = false;      // RS485 A/B swapped: RX and TX inverted (from the next modbus_init)
ModbusStats stats = {};

int32_t elapsedUs(uint32_t since) {
    return (int32_t)(micros() - since);
}

// Bits per character on the wire: start + data + parity + stop (Arduino SerialConfig layout)
uint32_t bitsPerChar() {
    const uint32_t cfg = profile.serialConfig;
    const uint32_t dataBits = 5 + ((cfg >> 2) & 0x3);
    const uint32_t parityBits = (cfg & 0x2) ? 1 : 0;
    const uint32_t stopBits = ((cfg >> 4) & 0x3) == 0x3 ? 2 : 1;   // 1.5 counted as 1
    return 1 + dataBits + parityBits + stopBits;
}

uint32_t charsTimeUs(uint32_t chars) {
    return (chars * bitsPerChar() * 1000000UL + profile.baud - 1) / profile.baud;
}

// Modbus RTU frame boundary: 3.5 character times of silence (fixed 1.75 ms above 19200 baud)
uint32_t t35Us() {
    return profile.baud > 19200 ? 1750 : charsTimeUs(7) / 2;
}

uint32_t gapUs() {
    const uint32_t minGap = (uint32_t)profile.minGapMs * 1000UL;
    return minGap > t35Us() ? minGap : t35Us();
}

// Blocking waits feed the loop watchdog (only if the calling task is subscribed to it)
void keepAlive() {
    if(esp_task_wdt_status(nullptr) == ESP_OK) esp_task_wdt_reset();
}

uint8_t expectedReplyLength() {
    if(lastRequestType == 0 || lastRequestType > 200) return 8;
    if(lastRequestType > 100 && lastRequestType < 200) return 5 + (lastRequestType - 100) * 2;
    return 0;
}

// Collect incoming bytes and decide when the current transaction is over.
void pollRx() {
    while(bus.available()) {
        const uint8_t b = bus.read();
        if(linesSwapped && inFlight && rxLen == 0 && b == 0x00) {   // our own request, seen inverted
            stats.echoBytes++;
            continue;
        }
        if(!inFlight) stats.strayBytes++;
        lastRxUs = micros();
        idleSinceUs = lastRxUs;
        if(inFlight && rxLen < sizeof(response)) response[rxLen++] = b;
        // bytes while idle (late reply, noise) are dropped but keep the line "busy"
    }
    if(!inFlight) return;

    const uint8_t expected = expectedReplyLength();
    if(expected > 0 && rxLen >= expected) {                         // complete: no waiting
        inFlight = false;
        frameReady = true;
    } else if(rxLen > 0 && elapsedUs(lastRxUs) >= (int32_t)t35Us()) {  // short frame ended
        inFlight = false;                                            // (exception or damaged)
        frameReady = true;
    } else if(rxLen == 0 && elapsedUs(txEndUs) >= (int32_t)profile.responseTimeoutMs * 1000) {
        inFlight = false;                                            // no reply at all
        idleSinceUs = micros();
        stats.timeouts++;
    }
}

bool sendAllowed() {
    pollRx();
    return !inFlight && elapsedUs(idleSinceUs) >= (int32_t)gapUs();
}

// Wait until a new request may go out; an unclaimed reply of an earlier request is dropped.
void waitSendAllowed() {
    while(!sendAllowed()) {
        keepAlive();
        delay(1);
    }
}

void send(const uint8_t* data, size_t length, uint8_t requestType) {
#ifdef DEBUG_COMM
    Serial.print("tx: ");
    for(size_t i = 0; i < length; i++) Serial.printf("%02X ", data[i]);
    Serial.println();
#endif
    lastRequestType = requestType;
    rxLen = 0;
    frameReady = false;   // an unclaimed earlier reply is stale now
    // Non-blocking: the UART raises DE, sends, and drops DE after the last stop bit.
    txEndUs = micros() + charsTimeUs(length);
    idleSinceUs = txEndUs;
    inFlight = true;
    bus.write(data, length);
    commCounter++;
    stats.requests++;
}

int16_t handleException() {
    if(response[1] < 0x80 || response[1] > 0x90) return 0;
    const uint16_t crc = response[3] | (response[4] << 8);
    if(crc != modbus_crc16(response, 3)) return 0;
    errorCode = response[2];   // what to make of it is up to the drive backend (some expect them)
    if(commCounter > 0) commCounter--;
    DBG("modbus exception %u\n", errorCode);
    return MODBUS_EXCEPTION;
}

int16_t parseReply();   // below receive()

// Called right after a send: returns the receive() result, or 0 once the transaction
// ended without a valid reply (timeout or damaged frame).
int16_t waitForReply() {
    for(;;) {
        const int16_t received = receive();
        if(received != 0) return received;
        if(!inFlight && !frameReady) return 0;
        keepAlive();
        delay(1);
    }
}
}

void modbus_init(const BusProfile& p) {
    profile = p;
    bus.end();
    pinMode(PIN_RS485_DE, OUTPUT);       // receive until the UART owns the pin
    digitalWrite(PIN_RS485_DE, LOW);
    // invert = RX and TX inverted (lines swapped); false switches an earlier inversion off again
    bus.begin(profile.baud, profile.serialConfig, PIN_RS485_RX, PIN_RS485_TX, linesSwapped);
    bool hwOk = bus.setPins(-1, -1, -1, PIN_RS485_DE);   // DE = UART RTS
    hwOk = hwOk && bus.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
    hwOk = hwOk && bus.setMode(UART_MODE_RS485_HALF_DUPLEX);
    if(!hwOk) {
        // Never seen on this core; without direction control nothing can be sent, so the
        // drive backend reports "not connected" (error 1) after its normal timeout.
        DBG("modbus: RS485 half-duplex mode failed\n");
        modbus_end();
        return;
    }
    rs485_route_re();   // boards with a separate RE# pin: RE# follows DE
    while(bus.available()) bus.read();
    inFlight = false;
    frameReady = false;
    rxLen = 0;
    idleSinceUs = micros() - gapUs();
    lastRequestType = 0;
    commCounter = 0;
    stats = {};
}

void modbus_set_lines_swapped(bool swapped) {
    linesSwapped = swapped;
}

bool modbus_lines_swapped() {
    return linesSwapped;
}

const ModbusStats& modbus_stats() {
    return stats;
}

void modbus_stats_reset() {
    pollRx();   // what is already in belongs to before the reset
    stats = {};
}

void modbus_end() {
    bus.end();
    pinMode(PIN_RS485_DE, OUTPUT);       // transceiver in receive, not driving the bus
    digitalWrite(PIN_RS485_DE, LOW);
    rs485_release_re();                  // separate RE#: receiver off as well (lowest power)
    inFlight = false;
    frameReady = false;
}

const BusProfile& modbus_profile() {
    return profile;
}

bool modbus_ready() {
    return sendAllowed();
}

bool modbus_busy() {
    pollRx();
    return inFlight || frameReady;
}

void modbus_wait_idle() {
    while(inFlight) {
        pollRx();
        keepAlive();
        delay(1);
    }
    frameReady = false;
}

bool writeSingleRegister(uint16_t reg_addr, uint16_t value) {
    if(!sendAllowed()) return false;
    request[0] = SLAVE_ID;
    request[1] = FUNC_WRITE_SINGLE_REGISTER;
    request[2] = reg_addr >> 8;
    request[3] = reg_addr & 0xFF;
    request[4] = value >> 8;
    request[5] = value & 0xFF;
    requestCrc = modbus_crc16(request, 6);
    request[6] = requestCrc & 0xFF;
    request[7] = requestCrc >> 8;
    send(request, 8, 0);
    lastRegAddr = reg_addr;
    return true;
}

bool writeMultipleRegisters(uint16_t reg_addr_start, uint16_t reg_count,
                            uint16_t data1, uint16_t data2, uint16_t data3, uint16_t data4) {
    if(!sendAllowed()) return false;
    if(reg_count < 1 || reg_count > 4) return false;
    request[0] = SLAVE_ID;
    request[1] = FUNC_WRITE_MULTIPLE_REGISTERS;
    request[2] = reg_addr_start >> 8;
    request[3] = reg_addr_start & 0xFF;
    request[4] = reg_count >> 8;
    request[5] = reg_count & 0xFF;
    request[6] = reg_count * 2;
    const uint16_t data[4] = {data1, data2, data3, data4};
    for(uint8_t i = 0; i < reg_count; i++) {
        request[7 + i * 2] = data[i] >> 8;
        request[8 + i * 2] = data[i] & 0xFF;
    }
    const uint8_t len = 7 + reg_count * 2;
    requestCrc = modbus_crc16(request, len);
    request[len] = requestCrc & 0xFF;
    request[len + 1] = requestCrc >> 8;
    send(request, len + 2, 200 + reg_count);
    lastRegAddr = reg_addr_start;
    return true;
}

bool readRegister(uint16_t reg_addr, uint16_t reg_count) {
    if(!sendAllowed()) return false;
    if(reg_count < 1 || reg_count > 13) return false;   // reply must fit the 32-byte buffer
    request[0] = SLAVE_ID;
    request[1] = FUNC_READ_HOLDING_REGISTERS;
    request[2] = reg_addr >> 8;
    request[3] = reg_addr & 0xFF;
    request[4] = reg_count >> 8;
    request[5] = reg_count & 0xFF;
    requestCrc = modbus_crc16(request, 6);
    request[6] = requestCrc & 0xFF;
    request[7] = requestCrc >> 8;
    send(request, 8, 100 + reg_count);
    lastRegAddr = reg_addr;
    return true;
}

// Returns 0 while nothing (valid) has arrived, the register address of a valid reply,
// or MODBUS_EXCEPTION for an error frame.
int16_t receive() {
    pollRx();
    if(!frameReady) return 0;
    const int16_t r = parseReply();
    if(r == 0) stats.badFrames++;
    return r;
}

namespace {
// The complete frame in response[]: register address, MODBUS_EXCEPTION, or 0 = damaged
int16_t parseReply() {
    frameReady = false;
    const int len = rxLen;
    rxLen = 0;
    memset(lastRead, 0, sizeof(lastRead));

#ifdef DEBUG_COMM
    Serial.print("rx: ");
    for(int i = 0; i < len; i++) Serial.printf("%02X ", response[i]);
    Serial.println();
#endif

    if(len == 5) return handleException();

    // Reply to write single register: an exact echo of the request
    if(lastRequestType == 0) {
        if(len < 8) return 0;
        const uint16_t crc = response[6] | (response[7] << 8);
        if(crc != modbus_crc16(response, 6) || crc != requestCrc) return 0;
        commCounter--;
        lastRead[0] = (response[4] << 8) | response[5];
        return (response[2] << 8) | response[3];
    }

    // Reply to read holding registers
    if(lastRequestType > 100 && lastRequestType < 200) {
        const uint8_t count = lastRequestType - 100;
        if(len < 5 + count * 2) return 0;
        if(response[0] != SLAVE_ID || response[1] != FUNC_READ_HOLDING_REGISTERS) return 0;
        if(response[2] != count * 2) return 0;
        const int frameLen = 5 + count * 2;
        const uint16_t crc = response[frameLen - 2] | (response[frameLen - 1] << 8);
        if(crc != modbus_crc16(response, frameLen - 2)) return 0;
        for(uint8_t i = 0; i < count; i++) {
            lastRead[i] = (response[3 + i * 2] << 8) | response[4 + i * 2];
        }
        commCounter--;
        return lastRegAddr;
    }

    // Reply to write multiple registers: address + count echoed
    if(lastRequestType > 200) {
        if(len < 8) return 0;
        const uint16_t crc = response[6] | (response[7] << 8);
        if(crc != modbus_crc16(response, 6)) return 0;
        if(response[0] != SLAVE_ID || response[1] != FUNC_WRITE_MULTIPLE_REGISTERS) return 0;
        if(memcmp(&response[2], &request[2], 4) != 0) return 0;
        commCounter--;
        return (response[2] << 8) | response[3];
    }
    return 0;
}
}

bool writeConfirm(uint16_t reg_addr, uint16_t value) {
    waitSendAllowed();
    if(!writeSingleRegister(reg_addr, value)) return false;
    return waitForReply() == (int16_t)reg_addr;
}

bool writeMultipleConfirm(uint16_t reg_addr_start, uint16_t reg_count,
                          uint16_t data1, uint16_t data2, uint16_t data3, uint16_t data4) {
    waitSendAllowed();
    if(!writeMultipleRegisters(reg_addr_start, reg_count, data1, data2, data3, data4)) return false;
    return waitForReply() == (int16_t)reg_addr_start;
}

bool readConfirm(uint16_t reg_addr, uint16_t reg_count) {
    waitSendAllowed();
    if(!readRegister(reg_addr, reg_count)) return false;
    return waitForReply() == (int16_t)reg_addr;
}

int16_t readReturn(uint16_t reg_addr, uint16_t reg_count) {
    return readConfirm(reg_addr, reg_count) ? lastRead[0] : (int16_t)0xFFFF;
}

uint16_t modbus_crc16(const uint8_t* buf, int len) {
    uint16_t crc = 0xFFFF;
    for(int pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for(int i = 0; i < 8; i++) {
            if(crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else crc >>= 1;
        }
    }
    return crc;
}
