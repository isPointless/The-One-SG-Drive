// Replays a debug-build serial log (gbw,... lines) through src/gbw_model.cpp, open loop: the stop
// moments are the logged ones. Prints what the model would have predicted at each stop, and what it
// learns, with the same gains as the firmware (src/gbw.cpp).
//
//   clang++ -std=c++17 -O2 -I../../src replay.cpp ../../src/gbw_model.cpp -o replay
//   ./replay ../../logs/device-monitor-....log [idle_bulk] [idle_slow]
//
// The log has the torque but not the idle torque from the calibration: pass it (drive units),
// defaults are guesses for the RT dev unit.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>
#include "gbw_model.h"

struct Row { uint32_t t; int32_t mg; int rpm; int torque; float idle = -1; };   // idle: logged since the idle column
struct Shot { int target = 0, bulkRpm = 0, slowRpm = 0; uint32_t slowAt = 0, stopAt = 0; int finalMg = 0; std::vector<Row> rows; };

int main(int argc, char** argv) {
    if(argc < 2) { fprintf(stderr, "usage: replay <log> [idle_bulk] [idle_slow]\n"); return 1; }
    const float idleBulk = argc > 2 ? atof(argv[2]) : 11, idleSlow = argc > 3 ? atof(argv[3]) : 6;
    std::ifstream in(argv[1]);
    std::vector<Shot> shots;
    std::string l;
    while(std::getline(in, l)) {
        if(l.rfind("gbw start", 0) == 0) {
            Shot s;
            sscanf(strstr(l.c_str(), "target"), "target %d", &s.target);
            const char* r = strstr(l.c_str(), "rpm ");
            if(r) sscanf(r, "rpm %d/%d", &s.bulkRpm, &s.slowRpm);
            shots.push_back(s);
        } else if(shots.empty()) continue;
        else if(l.rfind("gbw,", 0) == 0 && isdigit((unsigned char)l[4])) {
            Row r; float e, k, pred; int use;
            if(sscanf(l.c_str(), "gbw,%u,%d,%d,%d,%f,%f,%d,%f,%f", &r.t, &r.mg, &r.rpm, &r.torque, &e, &k, &use, &pred, &r.idle) >= 4)
                shots.back().rows.push_back(r);
        } else if(l.rfind("gbw slow at", 0) == 0) sscanf(l.c_str(), "gbw slow at %u", &shots.back().slowAt);
        else if(l.rfind("gbw stop at", 0) == 0) sscanf(l.c_str(), "gbw stop at %u", &shots.back().stopAt);
        else if(l.rfind("gbw learn", 0) == 0) sscanf(strstr(l.c_str(), "final"), "final %d", &shots.back().finalMg);
    }
    float tau = getenv("LAG0") ? atof(getenv("LAG0")) : 400, kPrior = getenv("K0") ? atof(getenv("K0")) : 0, mgRev = 250;
    int32_t lastErr = 0; int8_t lastKOff = 0;
    double sum = 0, sq = 0; int n = 0;
    const int passes = getenv("PASSES") ? atoi(getenv("PASSES")) : 1;
    for(size_t j = 0; j < shots.size() * passes; j++) {
        const size_t i = j % shots.size();
        if(i == 0 && j > 0) { printf("-- again, with what was learned --\n"); sum = sq = 0; n = 0; }
        const Shot& s = shots[i];
        if(!s.stopAt || !s.finalMg || s.rows.empty()) continue;
        gbw::Params p{};
        p.tauMs = tau; p.kPrior = kPrior; p.mgPerRev = mgRev; p.torqueAllowed = true;
        p.minExcess = 2; p.settleTolPct = 6; p.settleTolMin = 40;
        gbw::Model m;
        m.reset(0, p);
        float predAtStop = 0;
        bool stopped = false;
        size_t ri = 0;
        for(uint32_t t = 0; t <= s.rows.back().t; t += 5) {
            while(ri < s.rows.size() && s.rows[ri].t <= t) {
                const Row& r = s.rows[ri++];
                const int set = r.t > s.stopAt ? 0 : (s.slowAt && r.t >= s.slowAt ? s.slowRpm : (r.rpm > 0 || r.t > 300 ? s.bulkRpm : 0));
                const float idle = r.idle >= 0 ? r.idle : (set == s.bulkRpm ? idleBulk : set ? idleSlow : 0);
                m.motorSample(r.t, set, abs(r.rpm), abs(r.torque), set ? idle : 0);
                m.scaleSample(r.t, r.mg);
            }
            if(getenv("TRACE") && atoi(getenv("TRACE")) == (int)i + 1 && t % 100 == 0 && t + 1600 > s.stopAt && t <= s.stopAt)
                printf("   t %u  E %.1f  k %.2f  anchor readings %d  predicted %.0f\n", t, m.energy(), m.k(), m.anchorCount(t), m.predictFinal(t));
            if(!stopped && t >= s.stopAt) { predAtStop = m.predictFinal(s.stopAt); m.markStop(s.stopAt); stopped = true; }
        }
        const gbw::Learned L = m.learn(s.finalMg);
        const float err = s.finalMg - predAtStop;
        printf("shot %zu: lag %4.0f k %5.2f -> predicted at stop %6.0f, final %6d, error %+5.0f | seen lag %4.0f (%d) k %.2f (%d) torque %d\n",
               i + 1, tau, kPrior, predAtStop, s.finalMg, err, L.tauObs, L.tauOk, L.k, L.kOk, L.usedTorque);
        if(i > 0) { sum += err; sq += err * err; n++; }
        gbw::LearnState st{tau, kPrior, mgRev, lastErr, lastKOff};
        gbw::applyLearning(st, L, s.finalMg - s.target);
        tau = st.lagMs; kPrior = st.k; mgRev = st.mgPerRev; lastErr = st.lastErrorMg; lastKOff = st.lastKOff;
    }
    if(n) printf("shots 2..: mean error %+.0f mg, rms %.0f mg (open loop: stop moments as logged)\n", sum / n, sqrt(sq / n));
}
