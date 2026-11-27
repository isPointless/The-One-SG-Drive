# GbW simulator

Runs the firmware's grind-by-weight estimator (`src/gbw_model.cpp`, unchanged) and the previous
algorithm against a simple model of the grinder, many shots in a row with learning, and prints the
weight error of both.

```
clang++ -std=c++17 -O2 -I../../src gbw_sim.cpp ../../src/gbw_model.cpp -o gbw_sim
./gbw_sim                    # all scenarios
./gbw_sim 4 12 41            # trace one shot: scenario index, run, shot
OUTLIERS=1 ./gbw_sim         # list shots that missed by 0.5 g or more
```

The grinder model is an educated guess, not a measurement: hopper pressure that differs per shot
and drops as the hopper empties, bean popcorning, 3 wipers that push grounds out in clumps, burr
retention, motor ramps, torque in 1 % steps polled every 33 ms, a filtering scale at 10 Hz with BLE
latency. Use it to compare ideas and catch mistakes; tune it against real shots (the debug build
prints a `gbw,...` line per scale reading and a learning summary per shot).

## Replaying real shots

`replay.cpp` feeds a debug-build log (the `gbw,...` lines) through the same estimator, open loop
(the stops happen where they happened), and shows what it would have predicted at each stop and
what it learns:

```
clang++ -std=c++17 -O2 -I../../src replay.cpp ../../src/gbw_model.cpp -o replay
PASSES=3 ./replay ../../logs/<log file> 16 6.5    # idle torque at bulk / slow rpm, for logs without the idle column
TRACE=2 ./replay ...                               # prediction over time for shot 2
```

The idle torque can be read from a log: torque minus (energy step / revolutions step) at a steady speed.
