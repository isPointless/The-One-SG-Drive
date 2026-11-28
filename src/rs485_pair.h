// RS485 board-to-board test protocol (no UI). Used by the PCB self-test (rs485 step) and by
// the RS485 station tool firmware (env tool-rs485-station-v2, test_fw/rs485_station).
//
// Two boards with their RS485 ports connected find each other with HELLO frames. One side is
// master and sends PAIR_PINGS pings (text + changing bit pattern) that the other side echoes
// back. PASS = every ping answered with an intact echo and no CRC errors.
//
// Roles:
//   - board under test (self-test, pair_begin(false)) + station (tool-rs485-station-v2,
//     pair_begin(true)): the board under test is always master, the station only answers.
//   - two boards of the same kind: the lower MAC is master.
// A station never locks up after a run: it keeps listening and re-syncs to any HELLO or PING,
// so it can test one board after another without being reset. Two stations connected together
// test each other continuously (a new round 2 s after each one ends).
//
// The bus runs in its own FreeRTOS task (core 0, high priority), so screen redraws in the
// caller never delay an answer. pair_poll() only reports the state.
// 115200 baud 8N1 on UART1, DE/RE# driven by the UART (hardware RS485 half-duplex mode).
#pragma once
#include <Arduino.h>

constexpr uint16_t PAIR_PINGS = 500;
constexpr uint32_t PAIR_BAUD = 115200;

enum class PairState : uint8_t { Searching, Testing, Pass, Fail };

struct PairStats {
    bool master;
    bool peerIsStation;
    uint64_t myMac, peerMac;    // peerMac 0 = no partner yet
    uint16_t runs;              // test rounds started (station: boards served)
    // master side
    uint16_t sent, ok, lost, corrupted;
    uint32_t rttAvgUs, rttMaxUs;
    // responder side
    uint16_t answered;
    uint16_t peerOk, peerLost, peerBad;   // the master's verdict (from its RESULT frame)
    // both
    uint32_t crcErrors, junkBytes;
    // bus diagnostics (never reset during a session): is anything going out / coming in?
    uint32_t txFrames, rxBytes, rxFrames;
    bool taskOk;                // bus task running
};

void pair_begin(bool station = false);   // UART + bus task on, start searching
void pair_end();                         // bus task + UART off, DE low
PairState pair_poll();                   // current state (the bus task does the work)
void pair_rerun();                       // master: run again; responder: ask the master to
const PairStats& pair_stats();
const char* pair_last_text();            // last text line received from the partner
const char* pair_fail_reason();

// Frame log for diagnostics: the bus task records every frame in a small ring buffer, the
// caller prints them (so slow serial output can never delay the bus). Off by default.
struct PairEvent {
    uint32_t ms;
    char dir;        // 'T' sent, 'R' received, 'C' CRC error, 'J' junk/stalled bytes
    uint8_t type;    // frame type (HELLO=1 PING=2 PONG=3 RESULT=4 RERUN=5)
    uint16_t seq;
    uint8_t len;     // payload length (junk: byte count)
};
void pair_log_enable(bool on);
bool pair_log_next(PairEvent& e);   // false = nothing new
uint32_t pair_log_dropped();        // events lost because the reader was too slow
const char* pair_frame_name(uint8_t type);
const char* pair_state_name(PairState s);
