#include "gbw_model.h"
#include <math.h>
#include <string.h>

namespace gbw {
namespace {
constexpr uint32_t STEADY_JUDGE_MS = 200;     // set rpm reached this long before torque is trusted
constexpr float EXCESS_FILTER_MS = 60;        // low-pass on torque above idle
constexpr uint32_t K_WINDOW_MS = 3000;        // torque -> flow calibration window (scale time)
constexpr uint32_t K_MIN_WINDOW_MS = 800;     // ... at least this long
constexpr int32_t K_MIN_WEIGHT_MG = 1500;     // only once grounds come out steadily (burrs filled)
constexpr int32_t K_MIN_FLOW_MG = 300;        // at least this much in the window
constexpr uint32_t RATE_WINDOW_MIN_MS = 1000; // scale rate fit: at least this long ...
constexpr float RATE_WIPER_PERIODS = 2;       // ... and two wiper passes (3 wipers per revolution)
constexpr int32_t BULK_START_MG = 2000;
constexpr int32_t BULK_END_MG = 10000;
constexpr uint32_t BULK_MIN_MS = 600;
// The grounds land in clumps (wipers, chute) and can be held up, but never arrive before they are
// ground: (reading - ground so far) is only ever too low. The scale anchor is therefore the upper
// part of it - the 75th percentile - over this long, only readings from the current speed.
// Capped by weight too: an error in k grows with the coffee in the window (fast flow = short window).
constexpr uint32_t ANCHOR_MS = 1000;
constexpr int32_t ANCHOR_MAX_MG = 3000;
constexpr float ANCHOR_PERCENTILE = 0.75f;
constexpr uint16_t ANCHOR_MAX_N = 24;
constexpr uint32_t ANCHOR_SETTLE_MS = 200;   // after a speed change, before readings count

inline int32_t dt(uint32_t a, uint32_t b) { return (int32_t)(a - b); }   // a - b, wrap safe
inline float fmaxf_(float a, float b) { return a > b ? a : b; }
constexpr float LAG_GAIN = 0.25f;
constexpr float LAG_STEP_MS = 150;
constexpr float LAG_FAR_GAIN = 0.5f;
constexpr float LAG_FAR_STEP_MS = 300;
constexpr int32_t LAG_FAR_MG = 1000;
constexpr float LAG_MIN_MS = 50, LAG_MAX_MS = 1500;
constexpr float K_GAIN = 0.3f;               // per-shot values scatter ~10 %: average over a few shots
constexpr float K_BAND = 1.4f;               // within x1.4 / /1.4 of the learned value: normal
constexpr float K_FAR_STEP = 0.15f;          // confirmed far off: at most 15 % per shot
constexpr float MGREV_GAIN = 0.25f;
// A lump after the stop (coffee that sat in the chute) = a jump between two readings of at least
// CHUNK_MIN_MG and CHUNK_FACTOR x the largest jump in the last CHUNK_BEFORE_MS before the stop.
// Normal jumps after the stop are no bigger than before it (RT SG98 logs: <= 500 vs 390-790 mg).
constexpr int32_t CHUNK_MIN_MG = 500;
constexpr int32_t CHUNK_FACTOR = 2;
constexpr uint32_t CHUNK_BEFORE_MS = 1500;
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}   // namespace

LearnResult applyLearning(LearnState& s, const Learned& L, int32_t errorMg) {
    LearnResult r{};
    if(L.tauOk) {
        const bool far = (errorMg > LAG_FAR_MG && s.lastErrorMg > LAG_FAR_MG) ||
                         (errorMg < -LAG_FAR_MG && s.lastErrorMg < -LAG_FAR_MG);
        const float step = (far ? LAG_FAR_GAIN : LAG_GAIN) * (L.tauObs - s.lagMs);
        const float cap = far ? LAG_FAR_STEP_MS : LAG_STEP_MS;
        s.lagMs = clampf(s.lagMs + clampf(step, -cap, cap), LAG_MIN_MS, LAG_MAX_MS);
        r.lag = true;
    }
    s.lastErrorMg = errorMg;

    int8_t kOff = 0;
    if(L.kOk && L.k > 0) {
        if(s.k <= 0) { s.k = L.k; r.k = true; }
        else {
            const float ratio = L.k / s.k;
            kOff = ratio > K_BAND ? 1 : (ratio < 1 / K_BAND ? -1 : 0);
            if(kOff == 0) { s.k += K_GAIN * (L.k - s.k); r.k = true; }
            else if(kOff == s.lastKOff) {   // second shot in a row far off the same way
                s.k *= kOff > 0 ? 1 + K_FAR_STEP : 1 - K_FAR_STEP;
                r.k = true;
            }
        }
    }
    s.lastKOff = kOff;

    if(L.mgPerRevOk && (s.mgPerRev <= 0 || (L.mgPerRev > s.mgPerRev / 2 && L.mgPerRev < s.mgPerRev * 2))) {
        s.mgPerRev = s.mgPerRev > 0 ? s.mgPerRev + MGREV_GAIN * (L.mgPerRev - s.mgPerRev) : L.mgPerRev;
        r.mgPerRev = true;
    }
    return r;
}

void Model::reset(uint32_t now, const Params& p) {
    p_ = p;
    start_ = now;
    eHead_ = eCount_ = 0;
    energy_ = 0;
    revs_ = 0;
    lastMotorAt_ = now;
    lastEStoreAt_ = now;
    excessF_ = 0;
    lastSet_ = 0;
    setChangedAt_ = now;
    settledSince_ = 0;
    lastRpm_ = 0;
    emptySince_ = 0;
    sawGrinding_ = false;
    wHead_ = wCount_ = 0;
    kPrior_ = p.kPrior > 0 ? p.kPrior : 0;
    kLive_ = 0;
    kLiveOk_ = false;
    kLiveRpm_ = 0;
    torqueBad_ = false;
    bulkAt_ = bulkEndAt_ = 0;
    bulkMg_ = bulkEndMg_ = 0;
    bulkRpm_ = 0;
    stopped_ = false;
    stopAt_ = 0;
    stopEnergy_ = 0;
    stopW_ = WPoint{now, 0};
    stopRate_ = -1;
    stopK_ = 0;
    stopKLive_ = false;
    stopTorque_ = false;
    e_[0] = EPoint{now, 0, 0};
    eHead_ = 1;
    eCount_ = 1;
}

void Model::motorSample(uint32_t now, int16_t setRpm, float rpm, float torque, float idle) {
    int32_t step = dt(now, lastMotorAt_);
    if(step < 0) step = 0;
    if(step > 200) step = 200;   // a stalled loop must not add a big chunk
    lastMotorAt_ = now;

    if(setRpm != lastSet_) {
        lastSet_ = setRpm;
        setChangedAt_ = now;
        settledSince_ = 0;
    }
    // Latched: the first time the rpm reaches the set rpm after a change. A drive whose speed swings
    // (JMC: +-50 rpm) would otherwise keep restarting it; a load dip shows up in the torque anyway.
    const float tol = fmaxf_(setRpm * p_.settleTolPct / 100.0f, p_.settleTolMin);
    if(setRpm <= 0) settledSince_ = 0;
    else if(settledSince_ == 0 && fabsf(rpm - setRpm) <= tol) settledSince_ = now;

    // Torque above idle only means grinding at a steady speed (no acceleration torque). While the
    // speed changes (slow phase start, stopping) the last steady value is held: same load per
    // revolution, at the actual revolutions.
    if(steady(now)) {
        const float a = step / (step + EXCESS_FILTER_MS);
        excessF_ += a * ((torque - idle) - excessF_);
        if(excessF_ >= p_.minExcess) { emptySince_ = 0; sawGrinding_ = true; }
        else if(emptySince_ == 0) emptySince_ = now;
    } else emptySince_ = 0;
    const float rev = rpm * step / 60000.0f;
    energy_ += fmaxf_(excessF_, 0) * rev;
    revs_ += rev;
    lastRpm_ = rpm;

    if(dt(now, lastEStoreAt_) >= (int32_t)E_STEP_MS) {
        lastEStoreAt_ = now;
        e_[eHead_] = EPoint{now, energy_, revs_};
        eHead_ = (eHead_ + 1) % E_HIST;
        if(eCount_ < E_HIST) eCount_++;
    }
}

void Model::scaleSample(uint32_t now, int32_t mg) {
    if(mg < 0) mg = -mg;
    w_[wHead_] = WPoint{now, mg};
    wHead_ = (wHead_ + 1) % W_HIST;
    if(wCount_ < W_HIST) wCount_++;

    if(stopped_) return;

    // Bulk grams per revolution (fallback for the scale-only prediction), first speed only
    if(bulkAt_ == 0 && mg >= BULK_START_MG && lastSet_ > 0) {
        bulkAt_ = now;
        bulkMg_ = mg;
        bulkRpm_ = lastSet_;
    } else if(bulkAt_ != 0 && lastSet_ == bulkRpm_ && mg <= BULK_END_MG) {
        bulkEndAt_ = now;
        bulkEndMg_ = mg;
    }

    if(p_.torqueAllowed) updateK();
}

// Grams per energy unit from the last few seconds: weight gained on the scale vs grinding work
// tau earlier. Only over a stretch at one steady speed, so a wrong tau barely matters.
void Model::updateK() {
    if(wCount_ < 3) return;
    const uint32_t steadyFrom = settledSince_ ? settledSince_ + STEADY_JUDGE_MS : 0;
    if(steadyFrom == 0) return;
    const uint32_t tau = (uint32_t)p_.tauMs;
    const WPoint b = w_[wIdx(0)];
    if(dt(b.t - tau, steadyFrom) < (int32_t)K_MIN_WINDOW_MS) return;

    WPoint a{};
    bool found = false;
    for(uint16_t i = 1; i < wCount_; i++) {
        const WPoint s = w_[wIdx(i)];
        if(dt(b.t, s.t) > (int32_t)K_WINDOW_MS) break;
        if(dt(s.t - tau, steadyFrom) < 0) break;
        if(s.mg < K_MIN_WEIGHT_MG) break;
        a = s;
        found = true;
    }
    if(!found || dt(b.t, a.t) < (int32_t)K_MIN_WINDOW_MS) return;
    const int32_t dW = b.mg - a.mg;
    if(dW < K_MIN_FLOW_MG) return;

    bool ok1 = false, ok2 = false;
    float r1 = 0, r2 = 0;
    const float e1 = energyAt(a.t - tau, &ok1, &r1);
    const float e2 = energyAt(b.t - tau, &ok2, &r2);
    if(!ok1 || !ok2 || r2 <= r1) return;
    const float dE = e2 - e1;
    const float meanExcess = dE / (r2 - r1);
    if(meanExcess < p_.minExcess || dE <= 0) {
        // Coffee comes out but torque does not show it: torque is no use on this grinder - unless it
        // did show grinding before, then the burrs just ran empty (the last grounds still landing)
        if(!sawGrinding_) torqueBad_ = true;
        return;
    }
    kLive_ = dW / dE;
    kLiveOk_ = true;
    kLiveRpm_ = lastSet_;
    torqueBad_ = false;
}

uint32_t Model::emptyForMs(uint32_t now) const {
    return emptySince_ ? (uint32_t)dt(now, emptySince_) : 0;
}

bool Model::usingTorque() const {
    return p_.torqueAllowed && !torqueBad_ && k() > 0;
}

// Mean of (reading - k * energy tau before it) over the readings up to tEnd: at most ANCHOR_MS
// back from the newest, and only readings whose grounds were ground at the current speed (the
// newest always counts). Final weight if stopped = anchor + k * energy at the stop.
bool Model::anchor(uint32_t tEnd, uint32_t phaseAt, float tau, float k, float* c, int* count) const {
    float r[ANCHOR_MAX_N];
    uint16_t n = 0;
    uint32_t newest = 0;
    int32_t newestMg = 0;
    for(uint16_t i = 0; i < wCount_; i++) {
        const WPoint s = w_[wIdx(i)];
        if(dt(s.t, tEnd) > 0) continue;   // after tEnd
        if(n == 0) { newest = s.t; newestMg = s.mg; }
        else {
            if(dt(newest, s.t) > (int32_t)ANCHOR_MS || newestMg - s.mg > ANCHOR_MAX_MG) break;
            if(dt(s.t - (uint32_t)tau, phaseAt + ANCHOR_SETTLE_MS) < 0) break;
        }
        // insertion sort, ascending
        const float v = s.mg - k * energyAt(s.t - (uint32_t)tau);
        uint16_t j = n++;
        while(j > 0 && r[j - 1] > v) { r[j] = r[j - 1]; j--; }
        r[j] = v;
        if(n >= ANCHOR_MAX_N) break;
    }
    if(count) *count = n;
    if(n == 0) return false;
    uint16_t idx = (uint16_t)(ANCHOR_PERCENTILE * n);
    if(idx > n - 1) idx = n - 1;
    *c = r[idx];
    return true;
}

float Model::scaleRate(uint32_t now, float* fitNow) const {
    if(wCount_ < 3) return -1;
    float window = RATE_WINDOW_MIN_MS;
    if(lastSet_ > 0) window = fmaxf_(window, RATE_WIPER_PERIODS * 20000.0f / lastSet_);
    const WPoint newest = w_[wIdx(0)];
    float sx = 0, sy = 0, sxy = 0, sxx = 0;
    uint16_t n = 0;
    uint32_t oldestT = newest.t;
    for(uint16_t i = 0; i < wCount_; i++) {
        const WPoint s = w_[wIdx(i)];
        if(dt(newest.t, s.t) > (int32_t)window) break;
        const float x = (float)dt(s.t, newest.t);
        sx += x; sy += s.mg; sxy += x * s.mg; sxx += x * x;
        n++;
        oldestT = s.t;
    }
    (void)now;
    if(n < 3 || dt(newest.t, oldestT) < 300) return -1;
    const float den = n * sxx - sx * sx;
    if(den <= 0) return -1;
    const float slope = (n * sxy - sx * sy) / den;
    if(fitNow) *fitNow = (sy - slope * sx) / n;   // fitted weight at the newest reading (less clump noise)
    return slope > 0 ? slope : 0;
}

float Model::predictWith(uint32_t now, bool torque) const {
    if(wCount_ == 0) return 0;
    const WPoint s = w_[wIdx(0)];
    const uint32_t tau = (uint32_t)p_.tauMs;
    if(torque) {
        float c = 0;
        if(!anchor(now, setChangedAt_, (float)tau, k(), &c)) return s.mg;
        return c + k() * energy_;
    }
    float w = s.mg;
    float r = scaleRate(now, &w);
    if(r < 0) { r = p_.mgPerRev * lastSet_ / 60000.0f; w = s.mg; }   // mg/ms from the learned mg per revolution
    return w + r * (float)(dt(now, s.t) + (int32_t)tau);
}

float Model::predictFinal(uint32_t now) const {
    return predictWith(now, usingTorque());
}

void Model::markStop(uint32_t now) {
    if(stopped_) return;
    stopped_ = true;
    stopAt_ = now;
    stopEnergy_ = energy_;
    stopW_ = wCount_ ? w_[wIdx(0)] : WPoint{now, 0};
    stopFit_ = (float)stopW_.mg;
    stopRate_ = scaleRate(now, &stopFit_);
    stopPhaseAt_ = setChangedAt_;
    stopK_ = k();
    stopKLive_ = kLiveOk_ && kLiveRpm_ == lastSet_;   // measured at the stop speed (grams per energy differ per speed)
    stopKLiveValue_ = kLive_;
    stopTorque_ = usingTorque();
}

Learned Model::learn(int32_t finalMg) const {
    Learned L{};
    if(!stopped_ || wCount_ == 0) return L;
    L.usedTorque = stopTorque_;
    if(stopTorque_ && stopK_ > 0) {
        // The lag for which the prediction at the stop would have been exactly right. The predicted
        // final weight grows with the lag (more energy counted as still on its way): bisect.
        auto predicted = [&](float tau, bool* ok) {
            float c = 0;
            *ok = anchor(stopAt_, stopPhaseAt_, tau, stopK_, &c);
            return c + stopK_ * stopEnergy_;
        };
        float lo = 20, hi = 2000;
        bool okLo = false, okHi = false;
        const float pLo = predicted(lo, &okLo), pHi = predicted(hi, &okHi);
        if(okLo && okHi && pLo <= finalMg && finalMg <= pHi) {
            for(int i = 0; i < 24; i++) {
                const float mid = (lo + hi) / 2;
                bool ok = false;
                if(predicted(mid, &ok) < finalMg) lo = mid;
                else hi = mid;
            }
            L.tauObs = (lo + hi) / 2;
            L.tauOk = true;
        }
    } else if(stopRate_ > 0.01f) {   // scale only: final = fit + rate * (stop - t_w + tau)
        L.tauObs = (finalMg - stopFit_) / stopRate_ - (float)dt(stopAt_, stopW_.t);
        L.tauOk = true;
    }
    if(L.tauOk && (L.tauObs < 20 || L.tauObs > 2000)) L.tauOk = false;

    // Chute dump after the stop: the overshoot is that lump, not a wrong lag
    int32_t before = 0, after = 0;
    for(uint16_t i = wCount_ - 1; i > 0; i--) {   // oldest to newest pairs
        const WPoint a = w_[wIdx(i)], b = w_[wIdx(i - 1)];
        const int32_t step = b.mg - a.mg;
        if(dt(b.t, stopAt_) > 0) { if(step > after) after = step; }
        else if(dt(stopAt_, b.t) <= (int32_t)CHUNK_BEFORE_MS && step > before) before = step;
    }
    L.chunkMg = after;
    L.chunk = after >= CHUNK_MIN_MG && after >= CHUNK_FACTOR * before;
    if(L.chunk) L.tauOk = false;

    L.kOk = stopKLive_;
    L.k = stopKLiveValue_;

    if(bulkAt_ != 0 && bulkEndAt_ != 0 && bulkRpm_ > 0 && dt(bulkEndAt_, bulkAt_) >= (int32_t)BULK_MIN_MS &&
       bulkEndMg_ > bulkMg_) {
        const float mgPerMs = (float)(bulkEndMg_ - bulkMg_) / (float)dt(bulkEndAt_, bulkAt_);
        L.mgPerRev = mgPerMs / (bulkRpm_ / 60000.0f);
        L.mgPerRevOk = L.mgPerRev > 1 && L.mgPerRev < 3000;
    }
    return L;
}

// Energy at time t (linear between stored points; the running value is the newest point).
// ok = false when t is older than the history (only possible after ~10 s).
float Model::energyAt(uint32_t t, bool* ok, float* revs) const {
    if(ok) *ok = true;
    EPoint next{lastMotorAt_, energy_, revs_};
    if(dt(t, next.t) >= 0) { if(revs) *revs = next.r; return next.e; }
    for(uint16_t i = 0; i < eCount_; i++) {
        const EPoint p = e_[eIdx(i)];
        if(dt(t, p.t) >= 0) {
            const int32_t span = dt(next.t, p.t);
            const float f = span > 0 ? (float)dt(t, p.t) / span : 0;
            if(revs) *revs = p.r + f * (next.r - p.r);
            return p.e + f * (next.e - p.e);
        }
        next = p;
    }
    // Before the oldest point: fine if that is the start of the shot (nothing ground yet)
    const EPoint oldest = e_[eIdx(eCount_ - 1)];
    if(oldest.t != start_ && ok) *ok = false;
    if(revs) *revs = oldest.r;
    return oldest.e;
}

bool Model::steady(uint32_t now) const {
    return settledSince_ != 0 && dt(now, settledSince_) >= (int32_t)STEADY_JUDGE_MS;
}

}   // namespace gbw
