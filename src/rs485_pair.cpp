// RS485 board-to-board test protocol - see rs485_pair.h.
#include "rs485_pair.h"
#include "boards/board.h"
#include "rs485_dir.h"
#if BOARD_SELFTEST   // boards without a factory self-test don't build any of this

namespace {

constexpr uint32_t REPLY_TIMEOUT_MS = 50;
constexpr uint32_t RESPONDER_IDLE_FAIL_MS = 3000;
constexpr uint8_t SOF = 0xA5;
constexpr uint8_t MAX_PAYLOAD = 80;
constexpr uint8_t PATTERN_LEN = 16;
constexpr uint8_t ROLE_DUT = 0;       // board under test (self-test)
constexpr uint8_t ROLE_STATION = 1;   // tool-rs485-station-v2 firmware: always listening

enum FrameType : uint8_t { HELLO = 1, PING = 2, PONG = 3, RESULT = 4, RERUN = 5 };

const char* const PING_TEXT = "Knock knock. RS485 here, are you single-ended?";
const char* const PONG_TEXT = "Never. Fully differential and into you ;)";

HardwareSerial& bus = Serial1;
volatile PairState state = PairState::Searching;
PairStats st = {};
const char* failReason = "";
char lastText[MAX_PAYLOAD + 1] = "";
uint8_t myRole = ROLE_DUT;

uint16_t seq = 0;
uint32_t rttSumUs = 0;
bool waiting = false;
uint32_t sentAtUs = 0;
uint8_t sentPayload[MAX_PAYLOAD];
uint32_t lastPingAt = 0;
uint32_t nextHelloAt = 0;
uint32_t finishedAt = 0;
constexpr uint32_t STATION_REPEAT_MS = 2000;   // two stations: pause between automatic rounds

// ---- frame log (single producer = bus task, single consumer = caller) ----
constexpr uint16_t LOG_SIZE = 256;
PairEvent logBuf[LOG_SIZE];
volatile uint16_t logHead = 0, logTail = 0;
volatile bool logOn = false;
volatile uint32_t logDropped = 0;

void logEvent(char dir, uint8_t type, uint16_t s, uint8_t len) {
    if(!logOn) return;
    const uint16_t next = (logHead + 1) % LOG_SIZE;
    if(next == logTail) { logDropped++; return; }
    logBuf[logHead] = {millis(), dir, type, s, len};
    logHead = next;
}

TaskHandle_t busTask = nullptr;
volatile bool taskRun = false;
volatile bool taskDone = true;
volatile bool rerunRequest = false;

// ---- frames: [A5][type][len][seqL][seqH][payload][crcL][crcH], CRC over type..payload ----

uint16_t crc16(const uint8_t* b, size_t n) {
    uint16_t crc = 0xFFFF;
    while(n--) {
        crc ^= *b++;
        for(int i = 0; i < 8; i++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

void sendFrame(FrameType type, uint16_t s, const uint8_t* payload, uint8_t len) {
    uint8_t f[MAX_PAYLOAD + 7];
    f[0] = SOF;
    f[1] = type;
    f[2] = len;
    f[3] = s & 0xFF;
    f[4] = s >> 8;
    if(len) memcpy(&f[5], payload, len);
    const uint16_t crc = crc16(&f[1], 4 + len);
    f[5 + len] = crc & 0xFF;
    f[6 + len] = crc >> 8;
    bus.write(f, len + 7);   // the UART raises DE for the frame and drops it after the last bit
    st.txFrames++;
    logEvent('T', type, s, len);
}

struct Frame {
    FrameType type;
    uint16_t seq;
    uint8_t len;
    uint8_t payload[MAX_PAYLOAD];
};

bool receiveFrame(Frame& out) {
    static uint8_t buf[MAX_PAYLOAD + 7];
    static uint8_t pos = 0;
    static uint32_t lastByteAt = 0;
    // A frame that stopped halfway: only judged when nothing is waiting in the buffer, so a
    // late poll never throws away bytes that did arrive in time.
    if(pos > 0 && !bus.available() && millis() - lastByteAt > 5) {
        st.junkBytes += pos;
        logEvent('J', 0, 0, pos);
        pos = 0;
    }
    while(bus.available()) {
        const uint8_t b = bus.read();
        st.rxBytes++;
        lastByteAt = millis();
        if(pos == 0 && b != SOF) { st.junkBytes++; continue; }
        buf[pos++] = b;
        if(pos == 3 && buf[2] > MAX_PAYLOAD) { st.junkBytes += pos; pos = 0; continue; }
        if(pos >= 3 && pos == buf[2] + 7) {
            const uint8_t len = buf[2];
            pos = 0;
            const uint16_t crc = buf[5 + len] | (buf[6 + len] << 8);
            if(crc != crc16(&buf[1], 4 + len)) {
                st.crcErrors++;
                logEvent('C', buf[1], buf[3] | (buf[4] << 8), len);
                continue;
            }
            out.type = (FrameType)buf[1];
            out.len = len;
            out.seq = buf[3] | (buf[4] << 8);
            memcpy(out.payload, &buf[5], len);
            st.rxFrames++;
            logEvent('R', out.type, out.seq, len);
            return true;
        }
    }
    return false;
}

// Text + a bit pattern that changes every round (all-zero, all-one, alternating, counting)
uint8_t buildPing(uint8_t* p, uint16_t s) {
    const uint8_t textLen = strlen(PING_TEXT);
    memcpy(p, PING_TEXT, textLen);
    const uint8_t pattern[] = {0x00, 0xFF, 0x55, 0xAA, 0x0F, 0xF0, 0x33, 0xCC};
    for(uint8_t i = 0; i < PATTERN_LEN; i++) p[textLen + i] = pattern[i % 8] ^ (uint8_t)(s + i * 37);
    return textLen + PATTERN_LEN;
}

void keepText(const Frame& f) {
    const uint8_t n = f.len > PATTERN_LEN ? f.len - PATTERN_LEN : 0;
    memcpy(lastText, f.payload, n);
    lastText[n] = 0;
}

// HELLO payload: our MAC, whether we already know the peer, our role. A board answers any
// HELLO from a peer that does not know it yet, so a HELLO lost in a collision is made up for.
void sendHello() {
    uint8_t p[10];
    memcpy(p, &st.myMac, 8);
    p[8] = st.peerMac != 0;
    p[9] = myRole;
    sendFrame(HELLO, 0, p, sizeof(p));
}

bool decideMaster(uint8_t peerRole) {
    if(peerRole != myRole) return myRole == ROLE_DUT;   // the board under test drives the test
    return st.myMac < st.peerMac;
}

void startTest() {
    seq = 0;
    st.sent = st.ok = st.lost = st.corrupted = 0;
    st.answered = st.peerOk = st.peerLost = st.peerBad = 0;
    st.rttAvgUs = st.rttMaxUs = 0;
    st.crcErrors = st.junkBytes = 0;
    st.runs++;
    rttSumUs = 0;
    waiting = false;
    lastPingAt = millis();
    failReason = "";
    state = PairState::Testing;
}

void finishMaster() {
    const bool pass = st.ok == PAIR_PINGS && st.corrupted == 0 && st.crcErrors == 0;
    state = pass ? PairState::Pass : PairState::Fail;
    if(!pass) failReason = st.lost ? "pings lost" : st.corrupted ? "echo corrupted" : "CRC errors";
    uint8_t r[12];
    memcpy(&r[0], &st.ok, 2);
    memcpy(&r[2], &st.lost, 2);
    memcpy(&r[4], &st.corrupted, 2);
    memcpy(&r[6], &st.rttAvgUs, 4);
    r[10] = pass;
    r[11] = (uint8_t)min<uint32_t>(st.crcErrors, 255);
    delay(5);
    sendFrame(RESULT, seq, r, sizeof(r));
    finishedAt = millis();
}

void handleFrame(const Frame& f) {
    const bool station = myRole == ROLE_STATION;
    switch(f.type) {
        case HELLO: {
            uint64_t mac = 0;
            memcpy(&mac, f.payload, min<uint8_t>(f.len, 8));
            if(mac == st.myMac || mac == 0) break;
            const bool theyKnowUs = f.len >= 9 && f.payload[8];
            const uint8_t peerRole = f.len >= 10 ? f.payload[9] : ROLE_DUT;
            const bool firstContact = st.peerMac != mac;
            st.peerMac = mac;
            st.peerIsStation = peerRole == ROLE_STATION;
            st.master = decideMaster(peerRole);
            if(!theyKnowUs) {
                delay(2);
                sendHello();   // (now with "I know you" set)
            }
            if(station) {
                // A peer that does not know us has (re)started: follow it into a new round,
                // whatever we were doing. As master (station + station) wait for its HELLO
                // handling first.
                if(!theyKnowUs || firstContact || state == PairState::Searching) {
                    if(st.master) delay(100);
                    startTest();
                }
            } else if(firstContact && state == PairState::Searching) {
                if(st.master) delay(100);   // let the peer process our HELLO
                startTest();
            }
            break;
        }
        case PING: {   // responder: echo the pattern back with our own line
            if(station) {
                // Always answer: a PING means the other side is master and testing now.
                st.master = false;
                if(state != PairState::Testing || f.seq == 0) startTest();
            } else {
                if(st.master || st.peerMac == 0) break;
                if(state != PairState::Testing) startTest();   // master started a (new) round
            }
            uint8_t reply[MAX_PAYLOAD];
            const uint8_t textLen = strlen(PONG_TEXT);
            memcpy(reply, PONG_TEXT, textLen);
            const uint8_t patternLen = f.len >= PATTERN_LEN ? PATTERN_LEN : 0;
            memcpy(&reply[textLen], &f.payload[f.len - patternLen], patternLen);
            delayMicroseconds(300);   // give the master's transceiver time to turn around
            sendFrame(PONG, f.seq, reply, textLen + patternLen);
            st.answered++;
            lastPingAt = millis();
            keepText(f);
            break;
        }
        case PONG: {   // master: check the echoed pattern
            if(!st.master || !waiting || f.seq != seq) break;
            waiting = false;
            const uint32_t rtt = micros() - sentAtUs;
            const uint8_t textLen = strlen(PING_TEXT);
            const bool intact = f.len >= PATTERN_LEN &&
                                memcmp(&f.payload[f.len - PATTERN_LEN], &sentPayload[textLen], PATTERN_LEN) == 0;
            if(intact) {
                st.ok++;
                rttSumUs += rtt;
                st.rttAvgUs = rttSumUs / st.ok;
                if(rtt > st.rttMaxUs) st.rttMaxUs = rtt;
            } else {
                st.corrupted++;
            }
            keepText(f);
            seq++;
            break;
        }
        case RESULT: {   // responder: the master's verdict
            if(st.master || f.len < 12) break;
            memcpy(&st.peerOk, &f.payload[0], 2);
            memcpy(&st.peerLost, &f.payload[2], 2);
            memcpy(&st.peerBad, &f.payload[4], 2);
            memcpy(&st.rttAvgUs, &f.payload[6], 4);
            const bool pass = f.payload[10] && st.crcErrors == 0 && st.answered >= PAIR_PINGS;
            state = pass ? PairState::Pass : PairState::Fail;
            if(!pass) failReason = !f.payload[10] ? "partner saw errors" : st.crcErrors ? "CRC errors" : "pings missed";
            break;
        }
        case RERUN:
            if(st.master) startTest();
            break;
    }
}

void pollOnce() {
    Frame f;
    while(receiveFrame(f)) handleFrame(f);

    if(rerunRequest) {
        rerunRequest = false;
        if(st.peerMac != 0) {
            if(st.master) startTest();
            else sendFrame(RERUN, 0, nullptr, 0);
        }
    }

    if(state == PairState::Searching && (int32_t)(millis() - nextHelloAt) >= 0) {
        sendHello();
        nextHelloAt = millis() + 150 + esp_random() % 250;   // random: two boards don't stay in step
    }

    // Station + station: the master repeats the test forever (soak test of both boards).
    // A board under test is never kept busy like this: with a board, the board is master.
    if(myRole == ROLE_STATION && st.master && st.peerIsStation &&
       (state == PairState::Pass || state == PairState::Fail) && millis() - finishedAt >= STATION_REPEAT_MS) {
        startTest();
    }

    if(state == PairState::Testing && st.master) {
        if(waiting && micros() - sentAtUs > REPLY_TIMEOUT_MS * 1000) {
            waiting = false;
            st.lost++;
            seq++;
        }
        if(!waiting) {
            if(seq >= PAIR_PINGS) finishMaster();
            else {
                const uint8_t len = buildPing(sentPayload, seq);
                sendFrame(PING, seq, sentPayload, len);
                sentAtUs = micros();
                waiting = true;
                st.sent = seq + 1;
            }
        }
    }

    if(state == PairState::Testing && !st.master && millis() - lastPingAt > RESPONDER_IDLE_FAIL_MS) {
        state = PairState::Fail;   // a station keeps listening: the next HELLO/PING restarts it
        failReason = "partner went silent";
    }
}

void busTaskFn(void*) {
    while(taskRun) {
        pollOnce();
        vTaskDelay(1);   // 1 ms: answers go out within about a millisecond
    }
    taskDone = true;
    vTaskDelete(nullptr);
}

}  // namespace

void pair_begin(bool station) {
    if(!taskDone) pair_end();
    bus.end();
    bus.begin(PAIR_BAUD, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
    bus.setPins(-1, -1, -1, PIN_RS485_DE);
    bus.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
    bus.setMode(UART_MODE_RS485_HALF_DUPLEX);
    rs485_route_re();   // boards with a separate RE# pin (V1): RE# follows DE, as on the drive bus
    while(bus.available()) bus.read();
    st = {};
    st.myMac = ESP.getEfuseMac() & 0xFFFFFFFFFFFFULL;
    myRole = station ? ROLE_STATION : ROLE_DUT;
    state = PairState::Searching;
    failReason = "";
    lastText[0] = 0;
    rerunRequest = false;
    nextHelloAt = millis();

    taskRun = true;
    taskDone = false;
    st.taskOk = xTaskCreatePinnedToCore(busTaskFn, "rs485pair", 4096, nullptr, 5, &busTask, 0) == pdPASS;
    if(!st.taskOk) taskDone = true;
    Serial.printf("PAIR: bus on, UART1 %lu baud, RX %d TX %d DE %d, role %s, task %s, mac %012llX\n",
                  (unsigned long)PAIR_BAUD, PIN_RS485_RX, PIN_RS485_TX, PIN_RS485_DE,
                  station ? "station" : "board under test", st.taskOk ? "ok" : "FAILED", st.myMac);
}

void pair_end() {
    if(!taskDone) {
        taskRun = false;
        const uint32_t t0 = millis();
        while(!taskDone && millis() - t0 < 200) delay(1);
        busTask = nullptr;
    }
    bus.end();
    pinMode(PIN_RS485_DE, OUTPUT);   // transceiver not driving the bus
    digitalWrite(PIN_RS485_DE, LOW);
    rs485_release_re();
}

PairState pair_poll() {
    if(!st.taskOk) pollOnce();   // no task: fall back to polling from the caller
    static uint32_t lastLog = 0;
    if(myRole == ROLE_DUT && millis() - lastLog >= 2000) {   // the station prints its own   // heartbeat on USB serial: shows at once if the bus is dead
        lastLog = millis();
        Serial.printf("PAIR: state %d  tx %lu frames  rx %lu bytes / %lu frames  crc %lu  junk %lu  peer %06llX\n",
                      (int)state, (unsigned long)st.txFrames, (unsigned long)st.rxBytes,
                      (unsigned long)st.rxFrames, (unsigned long)st.crcErrors, (unsigned long)st.junkBytes,
                      st.peerMac & 0xFFFFFF);
    }
    return state;
}

void pair_rerun() { rerunRequest = true; }

const PairStats& pair_stats() { return st; }
const char* pair_last_text() { return lastText; }
const char* pair_fail_reason() { return failReason; }

void pair_log_enable(bool on) {
    logOn = on;
}

bool pair_log_next(PairEvent& e) {
    if(logTail == logHead) return false;
    e = logBuf[logTail];
    logTail = (logTail + 1) % LOG_SIZE;
    return true;
}

uint32_t pair_log_dropped() { return logDropped; }

const char* pair_frame_name(uint8_t type) {
    switch(type) {
        case HELLO: return "HELLO";
        case PING: return "PING";
        case PONG: return "PONG";
        case RESULT: return "RESULT";
        case RERUN: return "RERUN";
        default: return "?";
    }
}

const char* pair_state_name(PairState s) {
    switch(s) {
        case PairState::Searching: return "SEARCHING";
        case PairState::Testing: return "TESTING";
        case PairState::Pass: return "PASS";
        case PairState::Fail: return "FAIL";
    }
    return "?";
}

#endif  // BOARD_SELFTEST
