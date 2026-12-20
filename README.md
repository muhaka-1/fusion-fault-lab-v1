# fusion-fault-lab (v1.0.0, built module by module)

[![CI](https://github.com/muhaka-1/fusion-fault-lab-v1/actions/workflows/ci.yml/badge.svg)](https://github.com/muhaka-1/fusion-fault-lab-v1/actions/workflows/ci.yml)

Sensor fusion (IMU + wheel speed + GNSS) with fault detection. This repository grows one
module at a time; each module ends in tests that pass.

| Module | Status |
|---|---|
| M1 · Simulator | done |
| M2 · EKF: predict and GNSS update | done |
| M3 · Wheel speed and gyro bias | done |
| M4 · Fault injection and metrics | done |
| M5 · NIS gating and the fault monitor | done |
| M6 · Lock-out recovery and the benchmark | done |
| M7 · C build, test framework, E2E protection | done |
| M8 · CAN messages in C and Python | done |
| M9 · Cluster core: inputs | done |
| M10 · Cluster core: ECU and nav supervision | done |
| M11 · Bus and processes | done |
| M12 · EKF in C, parity with Python | done |
| M13 · Nav node on the bus | done |
| M14 · Bench | done |
| M15 · Backend and benchctl | done |
| M16 · Dashboard | done |
| M17 · QNX on the Pi, release | done: 1.0.0 (Pi measurements: [docs/qnx_pi.md](docs/qnx_pi.md)) |

## M1 · Simulator

`src/fusionlab/sim.py` drives a car along a curving road for 120 s and produces:

| Sensor | Rate | Noise |
|---|---|---|
| Gyro (yaw rate) | 100 Hz | 0.003 rad/s white noise + 0.004 rad/s constant bias |
| Accelerometer | 100 Hz | 0.05 m/s² |
| Wheel speed | 50 Hz | 0.10 m/s |
| GNSS position | 5 Hz | 1.5 m per axis |

The true states (x, y, heading, speed) are kept, so every later module can be measured against them.

```bash
pip install -e ".[dev]"
pytest -q
python scripts/plot_m1.py
```

![M1](docs/m1_sim.png)

## M2 · EKF: predict and GNSS update

`src/fusionlab/ekf.py` is a 4-state Extended Kalman Filter, state = [x, y, heading, speed].
The IMU drives the prediction at 100 Hz; each 5 Hz GNSS fix corrects it.
`src/fusionlab/run.py` runs it over a simulated drive and measures it against the truth.

| Case (seed 1) | Position RMSE | Heading RMSE | Mean NIS | Errors within 2σ |
|---|---|---|---|---|
| Raw GNSS, no filter | 2.10 m | – | – | – |
| No gyro bias (the filter's model is right) | 0.26 m | 0.57° | 1.96 | 100 % |
| Bias 0.004 rad/s, honest gyro noise 0.003 | 7.28 m | 4.28° | 25.1 | 12 % |
| Bias 0.004 rad/s, gyro noise inflated to 0.1 | 0.53 m | 1.04° | 1.97 | 99 % |

What it shows: with the right model the filter is 8× better than raw GNSS and *consistent*
(NIS averages its 2 degrees of freedom). An unmodelled gyro bias makes it overconfident and
worse than GNSS. Inflating the gyro noise hides the bias, but only by telling the filter a good
gyro is 33× noisier than it is. M3 fixes it properly by estimating the bias as a 5th state.

```bash
python -m pytest -q
python -m fusionlab.run                 # metrics for seed 1
python -m fusionlab.run --bias 0        # same drive without gyro bias
python scripts/plot_m2.py
```

![M2](docs/m2_ekf.png)

## M3 · Gyro bias and wheel speed

The filter now has 5 states, [x, y, heading, speed, gyro bias], and a second sensor: wheel
speed at 50 Hz. It subtracts its own bias estimate from every gyro reading.

| Case (seed 1, true bias 0.004 rad/s) | Position RMSE | Speed RMSE | Bias learned | Mean NIS (GNSS / wheel) |
|---|---|---|---|---|
| M2: no bias state, no wheel | 7.28 m | 0.081 m/s | – | 25.1 / – |
| wheel only | 7.34 m | 0.010 m/s | – | 25.6 / 0.97 |
| bias state only | 0.32 m | 0.066 m/s | 0.0040 | 1.96 / – |
| **M3: bias state + wheel** | **0.27 m** | **0.009 m/s** | **0.0040** | **1.96 / 0.97** |

The bias state fixes the position (27× better) and makes the filter honest again (NIS ≈ its
degrees of freedom: 2 for GNSS, 1 for the wheel). The wheel sensor makes speed 7× better. The
bias is learned to within 10 % in 21–27 s, whatever its size or sign.

```bash
python -m pytest -q
python -m fusionlab.run                       # M3
python -m fusionlab.run --no-bias-state       # without the bias state
python -m fusionlab.run --no-wheel            # without the wheel sensor
python -m fusionlab.run --bias 0.01           # a bigger bias
python scripts/plot_m3.py
```

![M3](docs/m3_bias_wheel.png)

## M4 · Fault injection

`src/fusionlab/faults.py` injects five real sensor failures into the recorded data, with known
start, end and size, while the truth stays untouched. The filter is not told: finding them is
its job from M5 on. `run.py` now also measures the error during and after each fault.

| Fault (scenario) | What it models | RMSE during, mean of 10 seeds |
|---|---|---|
| `gnss_dropout` 40–60 s | tunnel: no fixes | 0.67 m |
| `gnss_jump` 50–56 s, 40 m | multipath near buildings | 9.67 m |
| `gnss_drift` 40–80 s, 1 m/s | receiver error growing slowly | 7.62 m |
| `wheel_scale` 50–70 s, +15 % | wheel slip, wrong tyre radius | 16.54 m |
| `gyro_bias_step` 50–120 s, 0.02 rad/s | IMU bias jump (temperature, shock) | 16.13 m |

Nominal is about 0.3 m. With no fault handling, every fault except the dropout costs 7–17 m,
and the damage lasts well after the fault ends (7.5 m still, 20 s after a 6 s jump). During
each of those four, the NIS jumps from its normal ~2 to 340–730: that is the detector M5 uses.

```bash
python -m pytest -q
python -m fusionlab.run --scenario gnss_jump
python scripts/plot_m4.py
```

![M4](docs/m4_faults.png)

## M5 · NIS gating and the fault monitor

Every measurement is now checked before it is used: if its NIS is above the 99.9 % chi-square
value (13.8 for a GNSS fix, 10.8 for wheel speed), it is rejected and the state is left alone.
`src/fusionlab/monitor.py` adds a windowed test (the sum of the last 10 NIS values, for slow
faults that stay under the single-sample gate) and a status: NOMINAL, DEGRADED (no accepted fix
for 1 s, or an alarm) or UNAVAILABLE (the filter's own position σ above 5 m).

| Scenario, mean of 10 seeds | RMSE gating off | RMSE gating on | Detected after |
|---|---|---|---|
| nominal | 0.40 m | 0.41 m | – (0.1 % false rejections) |
| `gnss_dropout` | 0.52 m | 0.52 m | 0.81 s (status DEGRADED) |
| `gnss_jump` | 4.16 m | **0.41 m** | 0.0 s |
| `gnss_drift` | 7.27 m | **1.49 m** | 3.5 s |
| `wheel_scale` | 11.86 m | **0.41 m** | 0.0 s |
| `gyro_bias_step` | 12.33 m | **160.3 m** | 5.2 s |

Gating fixes the step faults completely and limits the drift. It makes the gyro bias step far
worse: once the filter's own heading is wrong, every honest GNSS fix looks like a fault, so it
rejects them all and dead-reckons hundreds of metres away, still reporting only DEGRADED.
That is what M6 fixes.

```bash
pip install -e ".[dev]"                     # scipy is new in M5
python -m pytest -q
python -m fusionlab.run --scenario gnss_jump
python -m fusionlab.run --scenario gnss_jump --no-gating
python -m fusionlab.run --scenario gyro_bias_step
python scripts/plot_m5.py
```

![M5](docs/m5_gating.png)

## M6 · Lock-out recovery and the benchmark

In M5 a gyro-bias step locked the filter out: its own heading went wrong, every honest GNSS fix
looked like a fault, and it drifted 450 m away. Now, after 50 GNSS rejections in a row (10 s),
the filter assumes it is the one that is wrong and inflates its position, heading and bias
uncertainty 25× so the gate opens again (`lockout_rejects`, `lockout_inflate` in `EKFConfig`).

`python -m fusionlab.benchmark` runs every scenario in three modes over 10 seeds and writes
`docs/results.md`:

| Scenario (RMSE during fault, mean of 10 seeds) | No fault handling | Gating | Gating + recovery |
|---|---|---|---|
| `gnss_jump` | 9.67 m | 0.28 m | 0.28 m |
| `wheel_scale` | 16.54 m | 0.32 m | 0.32 m |
| `gnss_dropout` | 0.67 m | 0.67 m | 0.67 m |
| `gyro_bias_step` | 16.13 m | 209.85 m | **7.77 m** |
| `gnss_drift` | 7.62 m | **2.42 m** | 17.57 m |

Recovery rescues the gyro case and lets the filter learn the new bias exactly (0.0241 vs 0.024),
but it makes the slow drift 7× worse: after 10 s of rejections it re-opens the gate to a GNSS that
really is drifting, follows it, and reports NOMINAL while 29 m off. Changing the lock-out length
only moves the problem (2 s: gyro 1.8 m, drift 20 m; 30 s: gyro 194 m, drift 2.0 m). From GNSS
innovations alone the filter cannot tell "my heading is wrong" from "GNSS is slowly lying": that
needs a better detector, the first item on the roadmap.

```bash
python -m pytest -q
python -m fusionlab.run --scenario gyro_bias_step
python -m fusionlab.run --scenario gyro_bias_step --no-recovery
python -m fusionlab.run --scenario gnss_drift
python scripts/plot_m6.py
python -m fusionlab.benchmark            # ~2–4 min, writes docs/results.md
```

![M6](docs/m6_recovery.png)

Phase 1 (the Python estimation core) is complete. Next: the C target.

## M7 · C build, test framework and E2E protection

Phase 2 starts the C target: the code that will run on the Raspberry Pi under QNX. M7 sets up a
CMake build that treats every warning as an error, a minimal test framework (`target/tests/test.h`,
no dependencies), and the end-to-end protection every CAN message will carry:

| Byte | Content |
|---|---|
| 0 | CRC-8 SAE J1850 (poly 0x1D, init 0xFF, xor 0xFF) over the 16-bit message ID and bytes 1–7 |
| 1, bits 0–3 | alive counter 0–14, +1 per frame (15 is never sent) |
| 1, bits 4–7 | free for message flags |

The receiver classifies every frame: `OK`, `OK_SOME_LOST`, `INITIAL` (first frame or resync),
`REPEATED` (sender hung), `WRONG_SEQUENCE`, `BAD_CRC`, `BAD_COUNTER`. Only `OK` and
`OK_SOME_LOST` count as fresh data. Modelled on AUTOSAR E2E Profile 1, simplified, not certified.

```bash
cmake -S target -B target/build                 # add -DSANITIZE=ON on Linux for ASan + UBSan
cmake --build target/build
./target/build/unit_tests                       # 10/10 tests passed
./target/build/e2e_demo                         # every receiver verdict, frame by frame
./target/build/e2e_demo 0x200 5                 # the bytes of 5 protected frames
```

## M8 · CAN messages in C and Python

Every signal in the system travels in one of 11 CAN messages. M8 defines them once
([docs/can_messages.md](docs/can_messages.md)) and implements them twice:

* **C** (`target/include/can_msg.h`, `target/src/common/can_msg.c`): encode and decode for every
  message. This is what the nav node and the cluster core will use.
* **Python** (`src/fusionlab/canbus.py`): the same E2E protection, encoders for what the bench sends
  (sensors, ECU, inputs, nav commands) and decoders for what it reads (nav and cluster output).

Signals are scaled integers, little endian: speed in 0.01 m/s as `u16`, position in cm as a signed
24-bit integer, and so on. Out-of-range values saturate instead of wrapping, and `0xFFFF` means
"no valid value" so the display can draw `--`.

**The contract test.** `target/tools/can_vectors.c` prints one protected frame per message.
Its output is committed as `tests/can_vectors.txt`. Python checks it can produce and read exactly
those bytes, and CI checks that C still prints exactly that file. Change either side alone and a
test fails.

```bash
# C (WSL)
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                       # 20/20 tests passed
./target/build/can_vectors                      # the reference frames
./target/build/can_vectors | diff - tests/can_vectors.txt && echo "C unchanged"

# Python (Git Bash or WSL)
python -m pytest -q tests/test_can_contract.py  # 6 tests (1 skipped if C is not built on this OS)
python -m fusionlab.canbus                      # decode every reference frame
python -m fusionlab.canbus 0x200 d437800d39300000
```

## M9 · Cluster core: inputs

The cluster core (`target/src/core/cluster_core.c`) is the only component that decides what the
instrument cluster shows. M9 builds its input side: the stalks and switches arrive as raw levels
from an input board in the INPUTS message (0x210, every 10 ms), and the core turns them into lamps.

| Rule | What | Test |
|---|---|---|
| R1 | every input must be stable for 3 samples (30 ms) before it counts | `debounce_*` |
| R2 | hazard toggles on the debounced press, not while held; hazard overrides the stalk | `hazard_*` |
| R3 | stalk left and right at once is implausible: no indicator | `both_stalk_contacts_is_implausible` |
| R4 | indicators blink 90 times a minute, half on, half off, and start lit | `blink_*`, `*indicator*` |
| R5 | main-beam lamp only with dipped beam on, or while flash is held | `beam_logic` |
| R10 | no usable INPUTS frame for 100 ms: INPUT FAULT, all input lamps off | `input_board_loss_*`, `corrupted_input_*` |

All rules: [docs/cluster_rules.md](docs/cluster_rules.md). Gauges and heading stay `--` until M10
brings the ECU and nav data.

**Time is a parameter.** The core never reads a clock: every call gets `now_ms`. The tests use a
fake bench with its own clock, so 4 seconds of blinking run in microseconds and give the same
result every time.

```bash
# WSL
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                       # 36/36 tests passed
./target/build/cluster_sim                      # timing diagram of the built-in demo
./target/build/cluster_sim 0:- 200:L 2000:-     # your own script: TIME_MS:SWITCHES
```

`cluster_sim` switches: `L` left, `R` right, `H` hazard, `D` dipped, `M` main beam, `F` flash,
`-` nothing, `X` the input board goes silent, `~` prefix: the contacts bounce for 20 ms.

## M10 · Cluster core: ECU and nav supervision

The core now also reads the engine ECU (ENGINE, every 20 ms) and the nav process (NAV_STATE, every
100 ms), and decides what the gauges and the positioning lamp show. The main rule is **R13: a value
is never shown stale**. Without fresh, trusted data the gauge shows `--`, never the last value.

An ECU frame goes through four checks before it reaches a needle (R6):

| Check | Catches | On failure |
|---|---|---|
| E2E: CRC | corruption on the wire | discard |
| E2E: alive counter | a hung ECU whose CAN controller keeps resending | discard |
| range: rpm ≤ 8000, speed ≤ 300 km/h | garbage values with a valid CRC | discard |
| rate: speed change ≤ 10 km/h per frame | a single spike (14 g is impossible) | discard, re-anchor |

Discarded frames don't count as "heard from the ECU", so a stream of bad frames ends in the same
100 ms timeout as silence (R7): ECU DATA red, speed and rpm `--`. Values return only after
3 good frames in a row (R8). CHECK ENGINE only comes from a trusted frame (R9).

Nav: DEGRADED or ALIGNING gives an amber POSITIONING lamp, UNAVAILABLE gives red and no heading,
silence for 300 ms gives red NAV DATA LOST (R11, R12).

```bash
# WSL
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                       # 50/50 tests passed
./target/build/cluster_sim                      # M10 demo: every ECU and nav fault
./target/build/cluster_sim --inputs             # M9 demo: stalks, hazard, beams
./target/build/cluster_sim 0:- 1000:ecu=freeze 1500:ecu=ok    # your own script
```

Settings for scripts: `ecu=ok|off|corrupt|freeze`, `speed=KPH`, `rpm=RPM`, `mil=0|1`,
`nav=nominal|degraded|unavailable|aligning|off`, comma-separated: `2000:speed=80,rpm=2500`.
Under the diagram, "what happened" lists every bench change and every change on the cluster.

## M11 · The bus and separate processes

Until now the core was a library called by tests. In M11 every part becomes its own program,
talking only through the CAN bus, like separate ECUs in a car:

```
 busctl bench (Python)              cluster_core (C)                 display_term (C)
 input board, ECU, nav  ── INPUTS, ENGINE, NAV_STATE ──▶  decides  ── CLUSTER_A/B ──▶  draws
                         ◀──────────────────── every node sees every frame ───────────────────
```

* **The bus** (`canbus_wire.c`, `canbus_udp.c`, and `Bus` in `canbus.py`): each CAN frame is a
  16-byte UDP multicast datagram on 239.255.42.42:42424, loopback only (TTL 1).
* **`cluster_core`**: the M9/M10 core in a 10 ms loop on the monotonic clock. This is the only
  place that decides anything.
* **`display_term`**: draws CLUSTER_A/B in the terminal and makes no decisions. Its only rule is
  about itself: no valid frame from the core for 250 ms → NO SIGNAL FROM CORE, never a frozen picture.
* **`python3 -m fusionlab.busctl bench`**: plays the input board, the ECU and nav. You type commands.
* **`python3 -m fusionlab.busctl monitor`**: every message on the bus, its rate and its E2E result.
* **`tests/test_system.py`**: starts the real C programs and checks what crosses the bus: blink
  period, ECU faults, input board loss, nav loss, and the display blanking when the core dies.

The bus programs need POSIX sockets, so run M11 in **WSL** (Windows and WSL don't share a
loopback, so all parts must run on the same side). MSYS2 still builds the portable parts.

```bash
# WSL: build, then the system test (needs pytest: sudo apt install -y python3-pytest)
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                                   # 51/51 tests passed
python3 -m pytest -q tests/test_system.py tests/test_can_contract.py

# three Ubuntu windows, all in the repo folder:
./target/build/cluster_core -v                              # 1: the decider
./target/build/display_term                                 # 2: the cluster
PYTHONPATH=src python3 -m fusionlab.busctl bench            # 3: you are the car
```

## M12 · The EKF in C, and proof that it is the same filter

Phase 1 designed the filter in Python. The car runs C, so M12 ports it: `target/src/nav/`
`ekf.c` (state, predict, GNSS and wheel updates, gating, lock-out recovery), `chi2.c` (the
chi-square gate thresholds, replacing scipy) and `monitor.c` (windowed NIS alarm and status).

A port is only useful if it is provably the same filter. **The parity test**
(`tests/test_parity.py`) feeds identical sensor samples to both, for every fault scenario with
gating on and off, 12 001 steps each, and requires:

| | limit | measured |
|---|---|---|
| position x, y | 1 µm | ~1e-12 m |
| heading, speed, gyro bias | 1e-9 | ~1e-14 |
| status (NOMINAL / DEGRADED / UNAVAILABLE) | identical every step | identical |
| GNSS accept / reject | identical on every fix | identical |
| number of recoveries | identical | identical |

The C side runs through `target/tools/nav_replay.c`: CSV of sensor samples in, estimates out.
The input is written with `repr()`, so every bit of every double reaches C unchanged.

```bash
# WSL (the parity test needs numpy and scipy there too)
sudo apt install -y python3-numpy python3-scipy python3-matplotlib
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                          # 61/61 tests passed
python3 -m pytest -q tests/test_parity.py          # 12 passed
python3 scripts/plot_m12.py                        # docs/m12_parity.png, plus the speed of each
```

![C and Python filter on the same data](docs/m12_parity.png)

## M13 · The nav node on the bus

The C filter from M12 becomes a process, `nav`, like the navigation ECU in a car:

```
 sensorplay (Python)          nav (C)                    cluster_core (C)        display_term (C)
 IMU 100 Hz ──┐
 WHEEL 50 Hz ─┼──▶  align, EKF, gating, monitor  ── NAV_STATE 10 Hz ──▶  POSITIONING lamp  ──▶  heading, status
 GNSS 5 Hz ───┘     (target/src/nav/nav_node.c)    NAV_POSE, NAV_DIAG
```

* **`nav_node.c`** is the whole node without I/O, so it is unit tested like the cluster core.
  - *Alignment:* the filter needs a heading, and a car standing still can't measure one. The node
    integrates the gyro and collects GNSS fixes until two are ≥ 1 s and ≥ 5 m apart. Then it
    takes the direction between them (corrected by the gyro turn since) and starts the EKF.
    Status ALIGNING until then.
  - *Its clock is the IMU:* time = number of IMU frames × 10 ms, with lost frames counted from the
    alive counter. Runs are repeatable, and playback can be faster than real time.
  - *IMU loss:* silent for 100 ms → UNAVAILABLE + IMU_LOST. When the IMU returns, **it aligns again**.
    After 10 or more lost frames the counter (which wraps every 15) can't say how much time has
    passed, so predicting across the gap would put the car in the wrong place. (Found by the
    system test in this module; `node_realigns_after_long_imu_loss` guards it.)
* **`python3 -m fusionlab.sensorplay`** replays a simulated drive with any M4 fault onto the bus
  in real time (or `--speed 4`). It compares what `nav` sends with the truth, prints a line per
  second, and `--plot` writes `docs/m13_onbus.png`.
* **`busctl bench --no-nav`**: the mini bench without its fake NAV_STATE (two senders on one ID
  break the alive counters, as seen in M11).
* **System tests:** nav aligns and tracks. A 40 m GNSS jump is rejected *end to end* (nav
  rejects it, the cluster goes amber, the position stays right). IMU loss → UNAVAILABLE → re-align.

```bash
# WSL
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                                        # 68/68 tests passed
python3 -m pytest -q tests/test_system.py tests/test_parity.py   # 22 passed

# four Ubuntu windows, all in the repo folder:
./target/build/nav -v                                            # 1: navigation
./target/build/cluster_core -v                                   # 2: the decider
./target/build/display_term                                      # 3: the cluster
PYTHONPATH=src python3 -m fusionlab.sensorplay --scenario gnss_jump --plot   # 4: the car's sensors
```

![the nav node on the bus](docs/m13_onbus.png)

## M14 · The bench: the whole car around the target, measured

Until now each module had its own small driver: the mini bench typed switches by hand (M11), the
sensor player replayed a drive (M13). M14 joins them into **one bench** that plays everything that
is not the target, breaks it on purpose, and measures what the target does about it:

```
 bench (Python)                                                     target (C)
 vehicle (M1 sim) ─▶ IMU, WHEEL, GNSS (+ M4 faults) ──────────────▶ nav ──┐ NAV_STATE
                 └─▶ engine ECU: speed, rpm, MIL ─┐                       ▼
 input board: stalk, switches, contact bounce ────┴─ INPUTS, ENGINE ─▶ cluster_core ── CLUSTER_A/B ─┐
 CAN faults: drop, corrupt, freeze counter, implausible                                            │
 ◀──────────────────────── listens to everything: reaction times, speed needle, nav error ◀────────┘
```

* **The drive** (`STANDARD` in `src/fusionlab/bench.py`, `python3 -m fusionlab.bench list`): 40 s
  on the M1 road. Every step is an action plus what the cluster must show and how fast, with the
  rule it comes from. Two *holds* must be true on every frame in a window.
* **Contact bounce:** for 15 ms after a change the input board reads the old level once more,
  like a real contact. R1 debouncing must hide it, and one press must toggle the hazards once.
* **CAN faults:** `drop` (silent), `corrupt` (a bit flips after the CRC), `freeze` (the sender hangs
  and repeats its alive counter), and an `implausible` ECU speed of 400 km/h.
* **Reaction time** is measured on the bus: from the first frame sent after the action to the first
  CLUSTER frame that shows the result. Limits come from the rules plus the core's 10 ms tick and
  50 ms output period (the reasoning is next to `STANDARD`).
* **The report** `docs/m14_bench.md` (+ `.json`): one line per check, PASS or FAIL.

| Measured (seed 1, WSL) | Limit | Result |
|---|---|---|
| switch to lamp (dipped beam, indicator, hazard, CHECK ENGINE) | 120 ms | 48-49 ms |
| ECU drop / corrupt / implausible to ECU DATA fault and `--` | 200 ms | 99 ms |
| ECU freeze to fault | 200 ms | 148 ms (one frame later: see below) |
| ECU back to values | 150 ms | 48-99 ms |
| 40 m GNSS jump to amber POSITIONING; estimate error during the jump | 1.5 s; 2 m | 0.15 s; 0.22 m |
| IMU lost to red POSITIONING; back to OK after re-alignment | 0.4 s; 3 s | 0.15 s; 1.15 s |
| speed needle vs vehicle | 1.0 km/h | 0.09 km/h |
| implausible speed on the needle; hazard flicker from bounce | 0 frames | 0 frames |

What the bench found: a frozen alive counter is detected **one frame later** than a corrupt one.
The first frame after the sender hangs still carries a new counter; only the second repeats it
(`test_a_frozen_counter_is_seen_as_repeated_from_the_second_frame`).

A bench that cannot fail proves nothing, so `test_bench_reports_fail_when_the_target_is_missing`
runs it with nothing on the bus and requires FAIL.

```bash
# WSL
cmake -S target -B target/build -DSANITIZE=ON && cmake --build target/build
./target/build/unit_tests                                          # 68/68 tests passed
python3 -m pytest -q tests/test_bench.py                           # 25 passed (no C needed)
python3 -m pytest -q tests/test_system.py                          # 12 passed, ~1.5 min

# one window: the bench starts nav and cluster_core itself
PYTHONPATH=src python3 -m fusionlab.bench run --spawn --plot       # 26 of 26 checks passed

# or four windows, to watch the display while the bench drives:
./target/build/nav                                                 # 1
./target/build/cluster_core                                        # 2
./target/build/display_term                                        # 3
PYTHONPATH=src python3 -m fusionlab.bench run                      # 4
```

![the bench drive](docs/m14_bench.png)

## M15 · Backend: an API, a history and a command line

Until now every run lived in a terminal: you read the result, and it was gone. M15 puts a small web
API (FastAPI) in front of what exists, keeps every run in SQLite, and gives it a command line,
`benchctl`. M16 puts a dashboard on the same API.

```
 benchctl / browser / (M16 dashboard)
        │  HTTP, JSON
        ▼
 backend (FastAPI) ── POST a run ──▶ job thread ──▶ run.py (Python filter)  or  bench.py ──▶ C target
        │                                   └── result ──▶ SQLite: runs + checks (data/fusionlab.db)
        └── bus tap (read-only) ◀── every frame on the bus, E2E-checked and decoded
```

* **Runs are jobs.** `POST /api/runs/scenario` or `/api/runs/bench` answers at once with an id
  (HTTP 202); the work runs in a thread; the client polls `GET /api/runs/{id}` until `done` or
  `failed`. A crash in a run is stored as `failed` with its error, and the server goes on.
* **One bench at a time** (HTTP 409 for a second one): two benches on one bus would mix their frames.
* **The history** survives restarts. A run cut off by a restart is marked `failed`, not left `running`.
* **The bus tap** listens to everything and keeps the last frame of every message plus counts per E2E
  result. During a bench drive it counts exactly what the bench did to the ECU: 50 `BAD_CRC`
  (1 s corrupt at 50 Hz), 50 `REPEATED` (1 s frozen) and one `WRONG_SEQUENCE`.
* **Same numbers everywhere:** a scenario through the API gives the same RMSE as `python -m
  fusionlab.run` (`test_the_api_gives_the_same_numbers_as_the_command_line`).
* **Found while building it:** stopping the backend in the middle of a bench drive left the drive's
  `nav` and `cluster_core` running, so the next drive had two cores on the bus. The bench now keeps a
  list of what it started, and the backend stops them on shutdown
  (`test_stop_all_leaves_no_target_process_behind`).
* The backend decides nothing about the car. It starts the same code as the command line and stores
  what comes back.

| Endpoint | What |
|---|---|
| `GET /api/health` | version, database, C target built, bus tap on |
| `GET /api/scenarios` | the M4 scenarios and the M6 fault-handling modes |
| `POST /api/runs/scenario` `{"scenario","mode","seed"}` | Python filter on a scenario (~1 s) |
| `POST /api/runs/bench` `{"seed","bounce_ms","spawn"}` | the M14 drive against the C target (~41 s) |
| `GET /api/runs?kind=&limit=` · `GET /api/runs/{id}` · `DELETE /api/runs/{id}` | history |
| `GET /api/bus` | the bus right now |

The interactive API docs are at http://127.0.0.1:8000/docs while the backend runs.

```bash
pip install -e ".[dev]"                                  # adds fastapi, uvicorn, httpx
python -m pytest -q tests/test_store.py tests/test_backend.py tests/test_benchctl.py   # 23 passed

# window 1: the backend (WSL, so the bench can reach the C target)
python3 -m fusionlab.backend
# window 2
python3 -m fusionlab.benchctl health
python3 -m fusionlab.benchctl scenario gnss_jump --mode gating
python3 -m fusionlab.benchctl bench                     # ~41 s, then 26 checks
python3 -m fusionlab.benchctl runs
python3 -m fusionlab.benchctl show 2
python3 -m fusionlab.benchctl bus --watch               # while a bench drive runs
```

## M16 · Dashboard

M15 gave every run an API and a history; M16 puts a web page on it. The backend serves the page
itself at http://127.0.0.1:8000/, so there is nothing new to start.

```
 browser ── GET / ──▶ backend ──▶ src/fusionlab/web/index.html, app.js, style.css (static files)
    │
    └── fetch /api/... ── the same endpoints benchctl uses (M15), plus /api/bench and /api/benchmark
```

| Tab | What it shows | API |
|---|---|---|
| **Bench** | start the M14 drive against the C target, a progress bar, the cluster as it is right now, then the 26 checks | `POST /api/runs/bench`, `GET /api/bench`, `GET /api/bus` |
| **Live** | the cluster (from CLUSTER_A/B), nav status and diagnostics, the position trail, every message on the bus with its E2E result and bad-frame counts | `GET /api/bus` twice a second |
| **Scenario lab** | the Python filter on one scenario, in one or all three fault-handling modes: error, the 2σ the filter claims, the fault window and the monitor's status per mode | `POST /api/runs/scenario` |
| **History** | every run; open one, delete one, or tick two or three scenario runs to draw them together | `GET`/`DELETE /api/runs/...` |
| **Benchmark** | the M6 table (`docs/results.json`) per metric, best mode per scenario marked | `GET /api/benchmark` |

* **The page decides nothing.** It draws what the API returns; anything it shows can also be had
  with `benchctl`. The cluster panel is drawn only from CLUSTER frames, like `display_term`, and a
  frame older than 0.5 s is greyed out with "no frame for … s".
* **No build step, no internet.** Plain HTML, CSS and JavaScript, no framework and no CDN, so it
  works on a bench PC with no network (`test_the_page_needs_nothing_from_the_internet`).
* **The page and the API are tested as a contract:** every `/api/...` path in `app.js` must be a
  real route, every element the script looks up must be in the HTML, and a scenario run must carry
  every field the chart reads (`tests/test_dashboard.py`, 12 tests). CI also runs `node --check` on
  the script.
* **A reload does not lose a running drive:** `GET /api/bench` tells the page which run is going
  and how far it has got.
* **Colors carry meaning, never alone.** Off / gating / gating+recovery always have the same three
  colors (blue, orange, aqua; checked for colour-blind separation), statuses are green / amber / red
  with their name next to them, and every line is labelled at its end.
* **Found while building it:** in the History view the y-axis was scaled to the 2σ band, and after a
  lock-out recovery the filter claims σ ≈ 900 m for a moment (P inflated ×25, M6), which flattened the
  error line to nothing. The axis now follows the error and the band is clipped. The same chart then
  shows the real M6 weakness on `gnss_drift`: after the recovery the claimed σ shrinks back to a few
  metres while the error is still 30 m.

```bash
pip install -e ".[dev]"
python -m pytest -q tests/test_dashboard.py                  # 12 passed

# WSL, so the Bench tab can reach the C target
python3 -m fusionlab.backend                                 # open http://127.0.0.1:8000/
```

![the scenario lab: gnss_drift in all three modes](docs/m16_dashboard.png)

![the Bench tab after a drive](docs/m16_bench_tab.png)

## M17 · QNX on the Pi, release

The target was always meant for a Raspberry Pi 4 with QNX. M17 makes it ready for that board,
measures what a real-time OS is for, and turns the lab into a versioned release: **1.0.0**.

### The Pi's CPU, proven without a Pi

`target/cmake/linux-aarch64.cmake` cross-compiles the C target for 64-bit ARM (the Pi 4's
Cortex-A72); ctest then runs the tests under qemu. `target/cmake/qnx800-aarch64le.cmake` does the
same with QNX's `qcc`. Verified here with the ARM64 build:

| Check | Result |
|---|---|
| build with `-Werror` | clean |
| unit tests under qemu | 73/73 |
| `can_vectors` | byte-identical to the reference |
| EKF parity with Python (`NAV_REPLAY=` a qemu wrapper) | 12/12 |
| C filter, ARM64 vs x86_64 | bit-identical over 12 002 output lines |
| M14 bench drive against ARM64 `nav` + `cluster_core` | 26 of 26 |

Running on QNX and on the board needs the SDP and a Pi: [docs/qnx_pi.md](docs/qnx_pi.md) is the
step-by-step guide, with a table to fill in.

### What a real-time OS is for: cycle timing

`cluster_core` now measures how late every 10 ms cycle starts and prints it when it stops
(`cycle_stats.c`, unit-tested). Measuring found a bug before it found anything about the OS:

| cluster_core on this PC (600 cycles idle, 300 under load) | mean | max |
|---|---|---|
| before: `poll()` rounded the wait **up** to whole ms | 601 us | 1142 us |
| after: whole ms in `poll()`, the rest with `clock_nanosleep` | 84 us | 379 us |
| both CPU cores busy, normal priority | 82 us | **3743 us** |
| both CPU cores busy, `--prio 20` (SCHED_FIFO) | 16 us | **23 us** |

A busy machine can delay the decider by milliseconds; a real-time priority makes it wait for nothing
but its own cycle. That is the case for QNX, and the Pi numbers go in the table in the guide.

### Two machines, one bus

The bench stays on the PC; the target runs on the Pi; the frames cross Ethernet as UDP multicast.
`CANBUS_IF` on each side picks the network card. Multicast fails silently, so:

* `python -m fusionlab.buscheck` lists every message on the bus with rate, E2E result and **sender
  address**, and says what to check when nothing arrives (CANBUS_IF, subnet, WSL2 NAT, firewall).
* `canbus_udp.c` used to ignore a refused `IP_MULTICAST_IF`; frames then left on the wrong card with
  no error. It now tries both forms of the option and warns. (Found because qemu refuses it.)
* `scripts/pi/deploy.sh` copies a build to the Pi and runs the tests there;
  `scripts/pi/run_target.sh <pi address>` starts nav (prio 15) and cluster_core (prio 20) with
  display_term in front, and prints the cycle timing on Ctrl+C.

### The release

* One version, `1.0.0`, in `fusionlab.__version__`, `pyproject.toml`, `target/include/version.h`,
  `project()` and `CHANGELOG.md`; `tests/test_release.py` fails if any disagrees. The programs
  answer `--version`.
* `python3 scripts/release.py` builds every target this machine can (`--list` says which and why
  not), runs the tests (natively, under qemu), packs each with its run script and docs, and adds the
  wheel and `SHA256SUMS`.
* `.github/workflows/release.yml`: push the tag `v1.0.0` and GitHub builds the same files, checks
  the tag against the code, and publishes a release with the CHANGELOG entry as notes. A new CI job
  builds for aarch64 and runs the tests and parity under qemu on every push.

```bash
# WSL: the cross-compiler and qemu
sudo apt install gcc-aarch64-linux-gnu qemu-user
cmake -S target -B build-a64 -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/linux-aarch64.cmake
cmake --build build-a64 && ctest --test-dir build-a64 --output-on-failure

python3 -m pytest -q tests/test_release.py tests/test_buscheck.py
python3 scripts/release.py                          # dist/: 2 tarballs, the wheel, SHA256SUMS
target/build/cluster_core --prio 20                 # Ctrl+C after a while: the cycle timing
```

