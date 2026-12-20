# Changelog

## 1.0.0 (M17, 2026-12)

The first release: the whole lab, versioned, packaged and ready for the Raspberry Pi.

- **Ported to the Pi's CPU.** The C target cross-compiles for 64-bit ARM (`target/cmake/linux-aarch64.cmake`)
  and for QNX SDP 8.0 (`target/cmake/qnx800-aarch64le.cmake`). Under qemu the ARM build passes all unit
  tests, gives byte-identical CAN vectors, matches the Python filter in all 12 parity tests and passes the
  M14 bench drive 26 of 26.
- **cluster_core measures its own timing:** how late every 10 ms cycle starts (mean, p99, p99.9, max,
  overruns), printed when it stops and every 10 s with `-v`.
- **Fixed: every cycle started 0-1 ms late.** `poll()` only takes whole milliseconds and the remaining
  time was rounded up. It now polls the whole milliseconds and sleeps the rest with `clock_nanosleep`:
  mean lateness 601 us -> 84 us.
- **`--prio N`** runs cluster_core and nav at SCHED_FIFO priority N. With both CPU cores busy, the worst
  cycle went from 3.7 ms late (normal priority) to 23 us (priority 20).
- **Fixed: a refused multicast option was silent.** `canbus_udp.c` ignored the return value of
  `IP_MULTICAST_IF`; on a stack that refuses it, frames left on the wrong network card with no error.
  It now tries both forms (`in_addr`, `ip_mreq`) and warns loudly.
- **`python -m fusionlab.buscheck`** lists every message on the bus with its rate, E2E result and sender
  IP, and explains what to check when nothing arrives (the usual case with multicast between two machines).
- **`--version`** on cluster_core, nav and display_term; one version in `fusionlab.__version__`,
  `pyproject.toml`, `target/include/version.h` and this file, checked by `tests/test_release.py`.
- **Release builds:** `scripts/release.py` builds and tests every target this machine can build, packs
  each with its run script and docs, adds the Python wheel and SHA256SUMS. `.github/workflows/release.yml`
  does the same when a tag `v*` is pushed and attaches the files to a GitHub release.
- **Raspberry Pi:** `scripts/pi/deploy.sh` copies a build and runs the tests on the Pi,
  `scripts/pi/run_target.sh` starts the target there, `docs/qnx_pi.md` is the guide.

## Before 1.0.0: one tag per module

There were no version numbers before 1.0.0, only one git tag per module.

### M16 Dashboard (`m16-dashboard`)

A web page on the backend: Bench, Live, Scenario lab, History and Benchmark tabs, using only the API.

### M15 Backend and benchctl (`m15-backend`)

FastAPI jobs, SQLite history, a bus tap and a standard-library CLI.

### M14 Bench (`m14-bench`)

A 40 s standard drive against the C target with 26 automatic checks of rules R1-R13 and the filter.

### M11-M13 Bus, processes, nav in C (`m11-bus-processes` .. `m13-nav-node`)

CAN frames in UDP multicast; cluster_core, nav and display_term as separate processes; the EKF ported
to C with parity to the Python filter (about 1e-12 m).

### M7-M10 The cluster in C (`m07-c-e2e` .. `m10-cluster-supervision`)

E2E protection (CRC-8 SAE J1850 + alive counter), 11 CAN messages with golden vectors, and the cluster
core rules R1-R13.

### M1-M6 The filter in Python (`m01-simulator` .. `m06-recovery-benchmark`)

Simulator, 5-state EKF with GNSS, wheel speed and gyro bias, fault injection, NIS gating, the fault
monitor, lock-out recovery and the benchmark.
