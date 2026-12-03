# JMC tuner: developer notes

User guide (reading the panel, filling in the baseline, running, results): [jmc-guide/4-tuner.md](jmc-guide/4-tuner.md).
Firmware: `test_fw/jmc_tune/main.cpp`, env `tool-jmc-tune-v1`.

## Commands

| Key | What it does |
| --- | --- |
| `s` | Start (same as the START button): setup the first time, tuning after that |
| `p` | Print the saved result |
| `j` | Jog: 12 seconds at the test speed with the drive's current settings, spread every second |
| `b` | Write the best settings found onto the drive (until the next restart) |
| `R` | Restore your baseline values on the drive |
| `E` | Erase the saved result |
| `x` | Stop the motor at once (or press START) |
| `h` | Help |

## For developers

- RS485 at 115200 while tuning: P00-24 = 0x0707 (DanielC's table: 0x0303 9600 ... 0x0707 115200,
  8N1; field-confirmed: drives his firmware set answer at 115200 8N1 showing n.0707), written last in
  the setup and stored, so it takes effect at the setup's drive restart (or at once: both handled).
  The tuner finds the drive at its last rate, 115200 or 9600, and prints the speed reads per second.
  `N` (or `R`) writes the baseline P00-24 back; forgotten, the grinder firmware's Drive recovery
  finds the drive at 115200 and sets 9600.
- Speed never above `RPM_LIMIT` (1500 rpm) either way: P04-06 = 1500 / P04-07 = -1500 written (RAM)
  at every motor start, commands clamped, and a run stops at |rpm| > 1550. The test speeds (800,
  step to 1000) are checked against it at build time.

- Speed mode only (P01-01 = 1, speed from P04-02), torque capped by P05-10/11 (P05-05 = 0, the
  default, applies the internal limit in every mode). Torque mode is left out: there the motor
  accelerates as fast as the torque allows, so no ramp limit can be guaranteed.
- Ramps: P04-14/15 are in ms per 1000 rpm. Nothing this tool writes goes below 100 (`MIN_RAMP`),
  also not when restoring a baseline of 0. Tuning uses 100, the final ramp test `ACCEL_RAMP` /
  `DECEL_RAMP` (1000 / 500).
- Storing: 0x1010 "Save" is set only around the restart settings (setup, restore: Save, writes,
  Save, then cleared to 0, 0) and cleared at the start of every run. All tuning writes, `b` and
  `j` are RAM only: a drive restart brings back the stored values. The grinder firmware, seeing the
  Save word cleared, treats its next connect as a first use (writes its setup, asks for a restart).
- Tuned (effective immediately, manual gains only): P02-10, P02-11, P08-20. Coordinate search,
  ×1.4 then ×1.15 per step, kept while the score beats the baseline's own repeatability (noise),
  limited to ¼..4× the baseline.
- Score per candidate (baseline ≈ 1 + weights): rpm standard deviation at `TEST_RPM` + 0.5 × torque
  standard deviation + 1.0 × step overshoot / `STEP_RPM` + 0.5 × step rise time. All relative to the
  baseline. The step response is in the score on purpose: a soft loop is quiet unloaded but droops
  under load.
- Set once, stored, needs a drive restart: P01-01 = 1, P01-02 = 0, P04-00 = 1, P04-02 = 0,
  P04-14/15 = 1000 (so a restarted drive in speed mode never ramps hard), P01-20 digit 3 = 2 (quick
  stop on the P01-22 ramp; other digits from the baseline) and P01-22 = 300.
- Every stop is control word 3 (CiA402 quick stop). P01-22 is "ms" without a reference speed in the
  manual; 300 is <= 100 ms per 1000 rpm in every reading. The quick-stop test measures the decel
  (from the control word to 10 % speed, interpolated) and steers P01-22 towards 115 ms per 1000 rpm,
  accepting 100..130, never faster. Sampling (~30 Hz) makes one measurement +-25 % at most.
- Sampling at 9600 baud: about 30 reads/s (speed twice, torque once), so anything faster than
  ~15 Hz in the rpm is not seen. At 115200 the drive's own reply delay sets the limit (logged).
- Silent writes are expected on the JMC and only counted. Effects are judged by measuring, never by
  reading a parameter back.
- Results: NVS namespace `jmctune`. The grinder's own settings are not touched.
