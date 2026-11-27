// Grind-by-weight simulator: runs the firmware's estimator (src/gbw_model.cpp) and the previous
// algorithm against a simple physical grinder model, many shots in a row, with learning.
//
//   clang++ -std=c++17 -O2 -I../../src gbw_sim.cpp ../../src/gbw_model.cpp -o gbw_sim && ./gbw_sim
//
// The grinder model is a rough guess, not a measurement: use it to compare algorithms and catch
// mistakes, and tune it once real shot logs exist (debug build prints them).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <vector>
#include "gbw_model.h"

namespace {

struct Setup {
    const char* name;
    int target;            // mg
    int rpm, slowRpm, slowMg;
    bool torqueOk;         // drive calibrated and torque follows the grinding
    int torqueModel = 0;   // 0 = torque above idle proportional to the load, 1 = not (power law + offset, bad idle cal)
    bool oddShots = false; // every 12th shot the cup is bumped: the learned-from final weight is 1.5-4 g off
    bool chuteDumps = false; // every 12th shot 1.5-3 g that sat in the chute drops 0.2-0.6 s after the stop
};

struct Rng {
    std::mt19937 g;
    explicit Rng(unsigned s) : g(s) {}
    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); }
    double norm(double sd) { return std::normal_distribution<double>(0, sd)(g); }
};

// ---------------- grinder + scale + drive ----------------
struct Grinder {
    Rng& r;
    // per shot conditions
    double hopper;          // hopper pressure factor at full load
    double beans;           // mg loaded
    double energyPerG;      // torque units per (g/rev)  (bean hardness, grind size)
    double retention;       // mg the chamber keeps before anything comes out (empty burrs)
    double idleCalErr;      // calibration error of the idle torque (factor)
    double scaleLatency;    // ms BLE
    // state
    double remaining = 0, chamber = 0, inFall = 0, landed = 0;
    double rpm = 0, angle = 0, feedNoise = 0;
    std::deque<std::pair<double, double>> falling;   // (land time, mg)
    double scaleFilt = 0;
    double nextScaleAt = 0;
    std::deque<std::pair<double, int>> bleQueue;     // (arrival time, mg)
    int scaleShown = 0;
    bool newScale = false;
    double torque = 0, nextTorqueAt = 0, torqueShown = 0;
    double lastWiper = 0;

    int torqueModel = 0;
    static inline double shortBeans = 0;   // > 0: load only this many mg (runs out mid-shot)
    double dumpAt = -1, dumpMg = 0;
    void maybeDump(double t) { if(dumpAt >= 0 && t >= dumpAt) { landed += dumpMg; dumpAt = -1; } }
    Grinder(Rng& rng, int target, bool firstShot, int tm = 0, double bean = 1.0) : r(rng), torqueModel(tm) {
        hopper = r.uni(0.6, 1.4);
        beans = shortBeans > 0 ? shortBeans : target + r.uni(1500, 6000);
        energyPerG = 32 * bean * r.uni(0.95, 1.05);   // same beans: a few % shot to shot
        retention = firstShot ? 400 : r.uni(0, 80);
        idleCalErr = tm ? r.uni(0.85, 1.15) : r.uni(0.95, 1.05);
        scaleLatency = r.uni(90, 180);
        remaining = beans;
    }
    static double idleTrue(double rpm) { return 3 + 0.004 * fabs(rpm); }
    double idleCal(double rpm) const { return idleTrue(rpm) * idleCalErr; }

    // mg per revolution being ground right now
    double feedPerRev() {
        if(remaining <= 0) return 0;
        const double fill = remaining / beans;
        const double lowSpeedBonus = 1 + 0.3 * (1 - std::min(rpm, 800.0) / 800);   // more time to fall in
        return 250 * hopper * (0.55 + 0.45 * fill) * lowSpeedBonus * (1 + feedNoise);
    }

    void step(double t, int setRpm) {   // 1 ms
        // motor ramp 8000 rpm/s
        const double ramp = 8.0;
        if(rpm < setRpm) rpm = std::min<double>(setRpm, rpm + ramp);
        if(rpm > setRpm) rpm = std::max<double>(setRpm, rpm - ramp);
        feedNoise += (-feedNoise / 200.0) + r.norm(0.012);   // popcorning, ~200 ms correlation
        const double rev = rpm / 60000.0;
        double ground = 0;
        if(rev > 0) {
            ground = std::min(remaining, feedPerRev() * rev);
            remaining -= ground;
            chamber += ground;
        }
        double excess = rev > 0 ? energyPerG * (feedPerRev() / 1000.0) : 0;
        if(torqueModel == 1 && rev > 0) excess = 1.5 + 0.8 * energyPerG * pow(feedPerRev() / 250.0, 0.6) * 250 / 1000.0;
        torque = idleTrue(rpm) + (rpm > 1 ? excess : 0) + (rpm != setRpm ? 0.002 * (setRpm - rpm) : 0);
        // wipers: 3 per revolution push out part of the chamber
        angle += rev;
        if(angle - lastWiper >= 1.0 / 3) {
            lastWiper = angle;
            const double avail = std::max(0.0, chamber - retention);
            const double out = avail * r.uni(0.4, 0.8);
            chamber -= out;
            if(out > 0) falling.push_back({t + 150 + r.uni(-20, 20), out});
        }
        maybeDump(t);
        while(!falling.empty() && falling.front().first <= t) {
            landed += falling.front().second;
            falling.pop_front();
        }
        // scale: filter, 10 Hz, 0.1 g, BLE
        scaleFilt += (landed - scaleFilt) / 150.0;
        if(t >= nextScaleAt) {
            nextScaleAt = t + 100;
            const int mg = (int)lround((scaleFilt + r.norm(15)) / 100.0) * 100;
            bleQueue.push_back({t + scaleLatency + r.uni(-40, 40), mg});
        }
        while(!bleQueue.empty() && bleQueue.front().first <= t) {
            scaleShown = bleQueue.front().second;
            bleQueue.pop_front();
            newScale = true;
        }
        // drive poll ~33 ms, 1 % units
        if(t >= nextTorqueAt) {
            nextTorqueAt = t + 33;
            torqueShown = std::max(0.0, std::round(torque + r.norm(0.7)));
        }
    }
    double finalWeight() const { return landed + chamber * 0 + 0; }
};

// ---------------- old algorithm (current firmware) ----------------
struct OldAlgo {
    float speedMod = 0.25f;  // g/rev
    int offset = 150;        // ms

    struct P { uint32_t t; int32_t w; };
    std::vector<P> shot;
    int32_t lastKnown = INT32_MIN;
    int32_t lastPred = 5000;
    uint32_t lastPredAt = 0;
    uint32_t stopT = 0;
    bool slow = false;

    void reset() { shot.assign(1, {0, 0}); lastKnown = INT32_MIN; lastPred = 5000; lastPredAt = 0; slow = false; }
    float rate(uint16_t window) const {
        const int ref = (int)shot.size() - 1;
        const int oldIdx = ref <= window ? 0 : ref - window;
        const int n = ref - oldIdx;
        if(n < 2) return -1;
        float sx = 0, sy = 0, sxy = 0, sxx = 0;
        for(int i = oldIdx; i < ref; i++) {
            const float x = shot[i].t, y = shot[i].w;
            sx += x; sy += y; sxy += x * y; sxx += x * x;
        }
        const float den = n * sxx - sx * sx;
        if(den == 0) return 0;
        float s = (n * sxy - sx * sy) / den;
        return s > 20 ? 20 : s;
    }
    // returns time to go minus offset
    int32_t predict(uint32_t t, int32_t w, int target, int rpm) {
        if(w != lastKnown) {
            lastKnown = w;
            const float sp = rate(6);
            const float still = target - w;
            if(sp > 0 && sp < 20) lastPred = (int32_t)(still / sp);
            else lastPred = (int32_t)(still / (speedMod * (rpm / 60.f)));
            lastPredAt = t;
        }
        return lastPred - (int32_t)(t - lastPredAt) - offset;
    }
    void learn(int finalMg, int target, int rpm) {
        const int overshoot = finalMg - target;
        int32_t stopW = 0;
        for(size_t i = 1; i < shot.size(); i++)
            if(shot[i].t > stopT) {
                const float d = shot[i].t - shot[i - 1].t;
                const float f = d ? (stopT - shot[i - 1].t) / d : 0;
                stopW = shot[i - 1].w + f * (shot[i].w - shot[i - 1].w);
                break;
            }
        size_t a = 0, b = 0;
        for(size_t i = 0; i < shot.size(); i++) {
            if(shot[i].w > 2000 && !a) a = i;
            if(shot[i].w > 10000 && !b) b = i;
        }
        if(!a || !b) return;
        const float tdiff = shot[b].t - shot[a].t;
        if(tdiff < 600) return;
        const float gs = (shot[b].w - shot[a].w) / tdiff;
        speedMod = (speedMod + gs / (rpm / 60.f)) / 2;
        const int delta = shot.back().w - stopW;
        const float ending = float(delta) / offset;
        int ideal = offset;
        if(ending != 0) ideal = (int)(delta / ending + (overshoot / ending) / 4.f);
        int nw = offset;
        if(overshoot > 0 && ideal > offset) nw = (offset + ideal) / 2;
        if(overshoot < 0 && ideal < offset) nw = (offset + ideal) / 2;
        if(abs(overshoot) < 100) nw = offset;
        if(ideal < 50 || ideal > 500 || abs(overshoot) > 5000) return;
        offset = nw;
    }
};

// ---------------- new algorithm (firmware glue mirrored) ----------------
struct NewAlgo {
    float tau = 400;     // ms
    float kPrior = 0;
    float mgPerRev = 250;
    gbw::Model m;
    bool slow = false;
    int32_t lastErr = 0;
    int8_t lastKOff = 0;
    bool lastChunk = false;
};

struct Result { int finalMg; bool usedTorque; bool kLive; uint32_t maxEmptyMs = 0; int emptyDetectMs = -1; bool chunk = false; };

Result runShot(Rng& r, const Setup& s, bool firstShot, OldAlgo* oldA, NewAlgo* newA, bool log = false, double bean = 1.0,
               int odd = 0) {
    Grinder g(r, s.target, firstShot, s.torqueModel, bean);
    int setRpm = 0;
    bool stopped = false;
    uint32_t stopAt = 0;
    bool usedTorque = false;
    const uint32_t startDelay = 100;
    if(oldA) oldA->reset();
    if(newA) {
        gbw::Params p{};
        p.tauMs = newA->tau;
        p.kPrior = newA->kPrior;
        p.mgPerRev = newA->mgPerRev;
        p.torqueAllowed = s.torqueOk;
        p.minExcess = 2.0f;
        p.settleTolPct = 6;
        p.settleTolMin = 40;
        newA->m.reset(0, p);
        newA->slow = false;
    }
    int lastLoopW = INT32_MIN;
    uint32_t maxEmpty = 0;
    int emptyDetect = -1;
    double ranOutAt = -1;
    for(uint32_t t = 0; t < 120000; t++) {
        g.step(t, setRpm);
        if(t % 5) continue;   // controller loop every 5 ms
        const int w = g.scaleShown;
        if(!stopped && t >= startDelay) {
            const bool slowNow = oldA ? oldA->slow : newA->slow;
            setRpm = slowNow ? s.slowRpm : s.rpm;
        }
        if(oldA) {
            g.newScale = false;
            if(w != lastLoopW && !stopped) { oldA->shot.push_back({t, w}); }
            lastLoopW = w;
            if(!stopped && s.slowMg > 0 && !oldA->slow && w >= s.target - s.slowMg) { oldA->slow = true; setRpm = s.slowRpm; }
            if(!stopped && oldA->predict(t, w, s.target, setRpm ? setRpm : s.rpm) < 0) {
                stopped = true; stopAt = t; setRpm = 0; oldA->stopT = t;
            }
        } else {
            // the controller sees torque from the drive and the idle from calibration
            const float idle = g.idleCal(setRpm);
            newA->m.motorSample(t, setRpm, (float)g.rpm, (float)g.torqueShown, setRpm ? idle : 0);
            if(g.newScale) { g.newScale = false; newA->m.scaleSample(t, w); }
            const float fin = newA->m.predictFinal(t);
            if(!stopped && newA->m.torqueUsable()) {
                const uint32_t e = newA->m.emptyForMs(t);
                if(g.remaining > 0 && e > maxEmpty) maxEmpty = e;   // false alarm material: still beans
                if(g.remaining <= 0 && ranOutAt < 0) ranOutAt = t;
                if(ranOutAt >= 0 && emptyDetect < 0 && e >= 1500) { emptyDetect = (int)(t - ranOutAt); stopped = true; stopAt = t; setRpm = 0; newA->m.markStop(t); }
            }
            if(!stopped && g.remaining <= 0 && ranOutAt < 0) ranOutAt = t;
            if(!stopped && s.slowMg > 0 && !newA->slow && fin >= s.target - s.slowMg) { newA->slow = true; setRpm = s.slowRpm; }
            if(!stopped && fin >= s.target) {
                stopped = true; stopAt = t; setRpm = 0;
                if(odd && s.chuteDumps) { g.dumpAt = t + r.uni(200, 600); g.dumpMg = std::abs(odd); }
                usedTorque = newA->m.usingTorque();
                newA->m.markStop(t);
            }
            if(log && t % 100 == 0)
                printf("  t=%5u rpm=%4.0f scale=%6d landed=%6.0f ground=%6.0f k*E=%6.0f torque=%2.0f pred=%7.0f k=%.1f live=%d useTorque=%d rate=%.2f\n",
                       t, g.rpm, w, g.landed, g.beans - g.remaining, newA->m.energy() * newA->m.k(), g.torqueShown, fin,
                       newA->m.k(), (int)newA->m.kLiveOk(), (int)newA->m.usingTorque(), newA->m.scaleRate(t));
        }
        if(stopped && t > stopAt + 1500) break;
    }
    // scale settled
    const int finalMg = (int)lround(g.landed / 100.0) * 100 + (s.chuteDumps ? 0 : odd);
    if(oldA) oldA->learn(finalMg, s.target, s.rpm);
    if(newA) {
        const gbw::Learned L = newA->m.learn(finalMg);
        newA->lastChunk = L.chunk;
        gbw::LearnState st{newA->tau, newA->kPrior, newA->mgPerRev, newA->lastErr, newA->lastKOff};
        gbw::applyLearning(st, L, finalMg - s.target);
        newA->tau = st.lagMs; newA->kPrior = st.k; newA->mgPerRev = st.mgPerRev;
        newA->lastErr = st.lastErrorMg; newA->lastKOff = st.lastKOff;
    }
    Result res{finalMg, usedTorque, newA ? newA->m.kLiveOk() : false};
    res.maxEmptyMs = maxEmpty;
    res.emptyDetectMs = emptyDetect;
    res.chunk = newA ? newA->lastChunk : false;
    return res;
}

void stats(const char* label, const std::vector<int>& err) {
    double sum = 0, sq = 0, absSum = 0; int worst = 0, within = 0;
    for(int e : err) { sum += e; sq += double(e) * e; absSum += abs(e); if(abs(e) > abs(worst)) worst = e; if(abs(e) <= 200) within++; }
    const double n = err.size();
    const double mean = sum / n;
    printf("  %-22s mean %+5.0f mg  sd %4.0f mg  mean|err| %4.0f mg  worst %+5d mg  within 0.2 g %3.0f%%\n", label, mean,
           sqrt(sq / n - mean * mean), absSum / n, worst, 100.0 * within / n);
}

}   // namespace

int main(int argc, char** argv) {
    const int shots = 60, warmup = 10, runs = 20;
    const Setup setups[] = {
        {"18 g, 800/300 rpm, slow 4.5 g", 18000, 800, 300, 4500, true},
        {"18 g, 800/100 rpm, slow 2 g", 18000, 800, 100, 2000, true},
        {"18 g, 800/25 rpm, slow 1 g", 18000, 800, 25, 1000, true},
        {"18 g, 800 rpm, no slow phase", 18000, 800, 800, 0, true},
        {"9 g, 800/300 rpm, slow 3 g", 9000, 800, 300, 3000, true},
        {"18 g, 800/300, NO torque", 18000, 800, 300, 4500, false},
        {"18 g, 800/300, torque not proportional + idle cal 15% off", 18000, 800, 300, 4500, true, 1},
        {"9 g, 800/100, torque not proportional + idle cal 15% off", 9000, 800, 100, 2000, true, 1},
        {"18 g, 800/300, cup bumped every 12th shot (not counted)", 18000, 800, 300, 4500, true, 0, true},
        {"18 g, 800/300, chute dump every 12th shot (not counted)", 18000, 800, 300, 4500, true, 0, true, true},
    };
    if(argc > 1 && !strcmp(argv[1], "empty")) {   // out-of-beans detector
        Setup s{"empty", 18000, 800, 300, 4500, true};
        uint32_t worstFalse = 0; int detected = 0, missed = 0, worstDelay = 0;
        for(int run = 0; run < 20; run++) {
            Rng r(9000 + run); NewAlgo n;
            for(int i = 0; i < 30; i++) {
                const Result res = runShot(r, s, i == 0, nullptr, &n);
                if(res.maxEmptyMs > worstFalse) worstFalse = res.maxEmptyMs;
            }
            for(int i = 0; i < 5; i++) {   // hopper with too few beans: runs out mid-shot
                Grinder::shortBeans = 3000 + 2000 * i;
                const Result res = runShot(r, s, false, nullptr, &n);
                Grinder::shortBeans = 0;
                if(res.emptyDetectMs >= 0) { detected++; if(res.emptyDetectMs > worstDelay) worstDelay = res.emptyDetectMs; }
                else { missed++; if(getenv("WHY")) printf("  missed: beans %d mg, final %d mg\n", 3000 + 2000 * i, res.finalMg); }
            }
        }
        printf("normal shots: longest 'torque at idle' while beans left %u ms (alarm at 1500)\n", worstFalse);
        printf("ran out: detected %d, missed %d, longest delay after the last bean %d ms\n", detected, missed, worstDelay);
        return 0;
    }
    if(argc > 3) {   // trace: gbw_sim <setup> <run> <shot>
        const Setup& s = setups[atoi(argv[1])];
        const int run = atoi(argv[2]), shot = atoi(argv[3]);
        Rng r2(1000 + run);
        NewAlgo n;
        for(int i = 0; i <= shot; i++) {
            const bool first = i == 0 || (i % 15 == 0);
            const Result rn = runShot(r2, s, first, nullptr, &n, i == shot);
            if(i == shot) printf("final %d\n", rn.finalMg);
        }
        return 0;
    }
    for(const Setup& s : setups) {
        printf("%s (shots %d..%d of %d, %d runs)\n", s.name, warmup + 1, shots, shots, runs);
        std::vector<int> eOld, eNew, eNewFirst, eOldFirst;
        int torqueShots = 0, newShots = 0, liveShots = 0, dumps = 0, dumpsSeen = 0;
        for(int run = 0; run < runs; run++) {
            Rng r1(1000 + run), r2(1000 + run);   // same conditions for both
            OldAlgo o;
            NewAlgo n;
            Rng beanRng(77 + run);
            double bean = beanRng.uni(0.8, 1.25);
            for(int i = 0; i < shots; i++) {
                const bool first = i == 0 || (i % 15 == 0);
                if(i > 0 && i % 15 == 0) bean = beanRng.uni(0.8, 1.25);   // other beans / grind size
                Rng oddRng(5000 + run * 100 + i);
                const int odd = s.chuteDumps ? (i % 12 == 6 ? (int)oddRng.uni(1500, 3000) : 0)
                              : s.oddShots && i % 12 == 6 ? (int)(oddRng.uni(1500, 4000) * (oddRng.uni(0, 1) < 0.5 ? -1 : 1)) : 0;
                const Result ro = runShot(r1, s, first, &o, nullptr, false, bean, odd);
                const Result rn = runShot(r2, s, first, nullptr, &n, false, bean, odd);
                if(odd) { dumps += s.chuteDumps; dumpsSeen += rn.chunk; continue; }
                if(getenv("OUTLIERS") && abs(rn.finalMg - s.target) >= 500)
                    printf("    outlier run %d shot %d: %+d mg, tau %.0f k %.2f mgrev %.0f torque %d\n", run, i,
                           rn.finalMg - s.target, n.tau, n.kPrior, n.mgPerRev, rn.usedTorque);
                if(i < 5) { eNewFirst.push_back(rn.finalMg - s.target); eOldFirst.push_back(ro.finalMg - s.target); }
                if(i >= warmup) {
                    eOld.push_back(ro.finalMg - s.target);
                    eNew.push_back(rn.finalMg - s.target);
                    torqueShots += rn.usedTorque;
                    liveShots += rn.kLive;
                    newShots++;
                }
            }
        }
        stats("current firmware", eOld);
        stats("new (torque + lag)", eNew);
        stats("current, shots 1-5", eOldFirst);
        stats("new, shots 1-5", eNewFirst);
        printf("  (new: torque used on %d%% of shots, live calibration at the stop on %d%%)\n", 100 * torqueShots / newShots,
               100 * liveShots / newShots);
        if(dumps) printf("  chute dumps recognised: %d of %d\n", dumpsSeen, dumps);
        printf("\n");
    }
    return 0;
}
