// Grind-by-weight estimator: predicts the final weight if the motor were stopped now.
// Pure C++ (no Arduino), so the same code runs in tools/gbw_sim on a PC.
//
// The scale shows coffee late: grounds still in the grinder and chute, scale filtering, BLE.
// "Lag" (tau, ms) = how far the scale runs behind the burrs, including what is still ground
// while the motor stops. Everything the burrs ground in the last tau ms will still land.
//
// Two ways to know how much that is:
//  - Torque (preferred): torque above idle x revolutions = grinding work ("energy", torque-units x rev).
//    Grams per energy unit (k) is learned over shots against the scale. Torque has no lag, so a
//    change in flow (slow phase, stopping) is seen at once. The grounds land in clumps and can be
//    held up, but never arrive early, so the scale is used as the upper part (75th percentile)
//    over the last second:
//      anchor = p75 over recent readings of (reading - k * energy at (reading time - tau))
//      final  = anchor + k * energy now
//  - Scale only (fallback: drive not calibrated, or torque does not follow the grinding):
//      final = fitted scale weight + scale rate * (time since the last reading + tau)
#pragma once
#include <stdint.h>

namespace gbw {

struct Params {
    float tauMs;          // learned lag (ms)
    float kPrior;         // learned mg per energy unit from earlier shots (0 = none)
    float mgPerRev;       // learned bulk grams per revolution (mg), only a fallback for the scale rate
    bool torqueAllowed;   // drive calibrated (idle torque known)
    float minExcess;      // torque above idle that counts as "really grinding" (drive units)
    float settleTolPct;   // rpm counts as settled within this % of the set rpm ...
    float settleTolMin;   // ... or this many rpm
};

struct Learned {
    bool tauOk;
    float tauObs;         // ms, the lag that would have made this shot exact
    bool kOk;
    float k;              // mg per energy unit measured at the stop speed in this shot
    bool mgPerRevOk;
    float mgPerRev;       // bulk mg per revolution
    bool usedTorque;      // stop decided with torque
    bool chunk;           // a lump landed after the stop (chute emptied): this shot says nothing about the lag
    int32_t chunkMg;      // largest jump between two readings after the stop
};

// What is learned over shots, and the one learning rule (firmware, simulator and replay share it).
// One odd shot (cup bumped, hopper ran empty, scale knocked) must not throw the values far off:
//  - lag: a quarter step per shot, at most LAG_STEP_MS; half steps (up to LAG_FAR_STEP_MS) only
//    when two shots in a row missed by more than LAG_FAR_MG in the same direction (new grinder)
//  - k: a shot's value more than ~40 % off the learned one is ignored, unless the shot before was
//    off the same way too (other beans / grinder); then a limited step
struct LearnState {
    float lagMs;          // persisted
    float k;              // persisted (0 = none yet)
    float mgPerRev;       // persisted
    int32_t lastErrorMg;  // RAM: previous shot's miss
    int8_t lastKOff;      // RAM: previous shot's k was far off: +1 higher, -1 lower, 0 no
};
struct LearnResult { bool lag, k, mgPerRev; };
LearnResult applyLearning(LearnState& s, const Learned& L, int32_t errorMg);

class Model {
public:
    void reset(uint32_t now, const Params& p);

    // Every main loop pass while grinding (and after the stop, until learning is done).
    // setRpm = commanded (>= 0), rpm = measured |rpm|, torque = measured |torque|, idle = idle torque at setRpm.
    void motorSample(uint32_t now, int16_t setRpm, float rpm, float torque, float idle);
    // Each new scale reading (mg, positive)
    void scaleSample(uint32_t now, int32_t mg);

    // Predicted final weight (mg) if stopped now
    float predictFinal(uint32_t now) const;
    bool usingTorque() const;
    // torque has shown grinding in this shot (so torque at idle later means: burrs empty)
    bool torqueUsable() const { return p_.torqueAllowed && !torqueBad_ && sawGrinding_; }
    uint32_t emptyForMs(uint32_t now) const;     // torque at idle (burrs empty) at a steady speed for this long
    // Grams per energy unit: the long-term value from earlier shots; this shot's own value only when
    // there is none yet (on a real grinder it scatters too much shot to shot to be used directly).
    float k() const { return kPrior_ > 0 ? kPrior_ : (kLiveOk_ ? kLive_ : 0); }
    bool kLiveOk() const { return kLiveOk_; }
    float scaleRate(uint32_t now, float* fitNow = nullptr) const;   // mg/ms from the scale, -1 = unknown
    // Torque prediction's scale anchor right now (for logs): readings averaged, anchor value
    int anchorCount(uint32_t now) const { float c = 0; int n = 0; anchor(now, setChangedAt_, p_.tauMs, k(), &c, &n); return n; }
    float energy() const { return energy_; }
    int32_t lastWeight() const { return wCount_ ? w_[wIdx(0)].mg : 0; }

    void markStop(uint32_t now);                   // motor stop commanded
    Learned learn(int32_t finalMg) const;          // after the scale has settled

private:
    static constexpr uint16_t E_HIST = 256;        // energy history, one point per E_STEP_MS
    static constexpr uint32_t E_STEP_MS = 40;      // -> about 10 s
    static constexpr uint16_t W_HIST = 128;        // scale readings (~10+ s at 10 Hz)

    struct EPoint { uint32_t t; float e; float r; };   // time, energy, revolutions
    struct WPoint { uint32_t t; int32_t mg; };

    Params p_{};
    uint32_t start_ = 0;

    // energy
    EPoint e_[E_HIST];
    uint16_t eHead_ = 0, eCount_ = 0;
    float energy_ = 0;
    float revs_ = 0;
    uint32_t lastMotorAt_ = 0;
    uint32_t lastEStoreAt_ = 0;
    float excessF_ = 0;            // filtered torque above idle (only updated at a steady speed)
    int16_t lastSet_ = 0;
    uint32_t setChangedAt_ = 0;
    uint32_t settledSince_ = 0;    // set rpm first reached at (0 = not yet since the last change)
    float lastRpm_ = 0;
    uint32_t emptySince_ = 0;      // steady speed with torque at idle since (0 = grinding / not steady)
    bool sawGrinding_ = false;

    // scale
    WPoint w_[W_HIST];
    uint16_t wHead_ = 0, wCount_ = 0;

    // torque -> flow calibration
    float kPrior_ = 0;
    float kLive_ = 0;
    bool kLiveOk_ = false;
    int16_t kLiveRpm_ = 0;         // set rpm the live value was measured at
    bool torqueBad_ = false;       // scale shows flow, torque does not: use the scale only

    // bulk grams per revolution
    uint32_t bulkAt_ = 0; int32_t bulkMg_ = 0; int16_t bulkRpm_ = 0;
    uint32_t bulkEndAt_ = 0; int32_t bulkEndMg_ = 0;

    // stop snapshot
    bool stopped_ = false;
    uint32_t stopAt_ = 0;
    float stopEnergy_ = 0;
    WPoint stopW_{};
    float stopRate_ = -1;
    float stopFit_ = 0;
    uint32_t stopPhaseAt_ = 0;
    float stopK_ = 0;
    bool stopKLive_ = false;
    float stopKLiveValue_ = 0;
    bool stopTorque_ = false;

    uint16_t wIdx(uint16_t back) const { return (wHead_ + W_HIST - 1 - back) % W_HIST; }
    uint16_t eIdx(uint16_t back) const { return (eHead_ + E_HIST - 1 - back) % E_HIST; }
    bool steady(uint32_t now) const;
    float energyAt(uint32_t t, bool* ok = nullptr, float* revs = nullptr) const;
    bool anchor(uint32_t tEnd, uint32_t phaseAt, float tau, float k, float* c, int* count = nullptr) const;
    void updateK();
    float predictWith(uint32_t now, bool torque) const;
};

}   // namespace gbw
