# The target on a Raspberry Pi 4 with QNX 8.0

The bench stays on the PC. The three target processes (`nav`, `cluster_core`, `display_term`) move to
a Raspberry Pi running QNX, and the CAN frames cross a real Ethernet cable as UDP multicast.

```
 PC (Windows + WSL, or Linux)                          Raspberry Pi 4 (QNX SDP 8.0)
 ┌───────────────────────────────┐   Ethernet,     ┌──────────────────────────────────┐
 │ bench / backend / dashboard   │   one subnet    │ nav            (prio 15)         │
 │ CANBUS_IF = <PC address>      │◀──────────────▶ │ cluster_core   (prio 20, 10 ms)  │
 │ buscheck                      │ 239.255.42.42:  │ display_term                     │
 └───────────────────────────────┘ 42424, TTL 1    │ CANBUS_IF = <Pi address>         │
                                                   └──────────────────────────────────┘
```

Nothing in the protocol changes: the same frames, the same E2E checks, the same 26 bench checks.
What changes is the CPU (64-bit ARM), the OS (a real-time microkernel), and a real network in the middle.

## What was verified without a Pi

These ran in M17 on a PC, using the ARM64 Linux build under qemu as a stand-in for the Pi's CPU:

| Check | Result |
|---|---|
| ARM64 build, `-Werror` | clean (gcc 13, aarch64-linux-gnu) |
| C unit tests under qemu | 73/73 |
| `can_vectors` under qemu | byte-identical to `tests/can_vectors.txt` |
| EKF parity, Python vs ARM64 C (`NAV_REPLAY=...`) | 12/12; the output is bit-identical to the x86_64 build over 12 002 lines |
| M14 bench drive against ARM64 nav + cluster_core | 26 of 26 |

Not verified here, because it needs the QNX SDP and the board: building with `qcc`, and running and
timing on QNX. That is what this guide is for. Fill in the table at the end when you have done it.

## 1. What you need

- A Raspberry Pi 4 Model B with **2 GB or more** (the QNX BSP does not support the 1 GB model),
  a micro-SD card, power supply, and an Ethernet cable to the same switch or router as the PC.
- A free, non-commercial QNX licence: https://www.qnx.com/getqnx (QNX Everywhere).

## 2. QNX on the PC and the card

1. Get the licence at https://www.qnx.com/getqnx, then accept and deploy it in your myQNX account.
2. Install the **QNX Software Center**, and from it **QNX SDP 8.0** (package `com.qnx.qnx800`).
3. Install the quick-start image for the Pi 4 (package `com.qnx.qnx800.quickstart.rpi4`). It lands in
   `~/qnx800/images` (Linux) or `C:\Users\<you>\qnx800\images` (Windows).
4. Write the `.img` to the SD card with Raspberry Pi Imager ("Use custom"), boot the Pi with the
   Ethernet cable plugged in, and find its address (router's client list, or the Pi's screen).
5. Log in from the PC: `ssh qnxuser@<pi>` (the user name and password are in QNX's quick-start guide).

## 3. Build for QNX

On the PC, in Linux or WSL (the SDP's Linux host tools):

```bash
source ~/qnx800/qnxsdp-env.sh          # sets QNX_HOST, QNX_TARGET, puts qcc on PATH
qcc -V                                 # lists the compilers; gcc_ntoaarch64le must be there
cmake -S target -B build-qnx -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/qnx800-aarch64le.cmake
cmake --build build-qnx
```

The toolchain path must be absolute (`$PWD/...`): CMake resolves a relative one from the build folder.

If QNX's headers trigger a warning that stops the build (warnings are errors), read it first. If it
really is in a system header, build once with `-DWERROR=OFF`, fix what is ours, and turn it back on.

## 4. Copy to the Pi and test there

```bash
scripts/pi/deploy.sh <pi>              # copies the binaries + run_target.sh, then on the Pi:
                                       #   cluster_core --version, unit_tests, can_vectors vs reference
```

Expected: `cluster_core 1.0.0`, `73/73 tests passed`, `can_vectors: identical to the reference`.

## 5. The network between PC and Pi

Multicast does not fail with an error: it fails silently, with nothing arriving. So check it before
the bench, with `buscheck`:

- **`CANBUS_IF` on both machines is the address of the network card that connects them.** On the
  Pi: its Ethernet address. On the PC: the PC's address on the same subnet (`ipconfig` in Windows).
  127.0.0.1 only works when everything runs on one machine.
- **Same subnet.** Frames are sent with TTL 1, so they never cross a router.
- **WSL2 in its default NAT mode does not pass multicast to the LAN.** Either switch WSL to mirrored
  networking (Windows 11 22H2 or later): put this in `C:\Users\<you>\.wslconfig`, run `wsl --shutdown`,
  and start WSL again:
  ```
  [wsl2]
  networkingMode=mirrored
  ```
  or run the bench and buscheck from Windows Python (Git Bash): they are pure Python and need no C
  target on the PC when the target is on the Pi.
- **Firewall:** UDP port 42424 must be allowed in on both machines (Windows will ask the first time).

## 6. Run

On the Pi (over ssh):

```sh
cd fusionlab && ./run_target.sh <pi>     # nav + cluster_core in the background, display_term in front
```

On the PC:

```bash
export CANBUS_IF=<pc>
python3 -m fusionlab.buscheck --expect CLUSTER_A,CLUSTER_B
#   CLUSTER_A  ... 20.0/s  OK ...  <pi>       <- the Pi's frames arrive, from the Pi's address
python3 -m fusionlab.bench run --report docs/m17_pi_bench.md --plot     # no --spawn: the target is on the Pi
```

`nav` publishes nothing until IMU frames arrive (its clock is the IMU), so buscheck sees only CLUSTER_A/B
until the bench starts. The dashboard works too: start the backend on the PC with the same
`CANBUS_IF`, and untick "start nav + cluster_core" in the Bench tab.

Ctrl+C on the Pi stops all three and prints the timing of cluster_core:

```
cluster_core: cycles 6012, late mean .. us, p99 <.. us, p99.9 <.. us, max .. us, overruns 0
```

`run_target.sh` asks for SCHED_FIFO priority 20 for cluster_core and 15 for nav. If the account may not
raise its priority, both say so and run at the normal priority instead; `PRIO_CORE=0 PRIO_NAV=0`
turns it off on purpose.

## 7. Measure and write down

The interesting numbers are the ones the PC could not give: the timing on a real-time OS.

1. Idle: `run_target.sh`, wait 60 s, Ctrl+C, note the cycle line.
2. Loaded: start two busy loops on the Pi first (`while :; do :; done &`, twice), then the same with
   `PRIO_CORE=0 PRIO_NAV=0` and with the default priorities. Kill the loops afterwards (`kill %1 %2`).
3. The bench drive from the PC, twice.

| Measurement | PC (M17, for comparison) | Pi + QNX |
|---|---|---|
| unit tests on the target | 73/73 | |
| can_vectors identical | yes | |
| bench drive | 26 of 26 | |
| control -> lamp (dip on -> dip_lit) | 46 ms | |
| ECU drop -> dashes | 96 ms | |
| GNSS jump -> amber | 146 ms | |
| cycle lateness, idle, mean / max | 84 us / 379 us | |
| cycle lateness, 2 busy loops, normal priority, max | 3743 us | |
| cycle lateness, 2 busy loops, prio 20, max | 23 us | |
| overruns in a bench drive | 0 | |

## 8. When something does not work

| You see | Most likely |
|---|---|
| `qcc: command not found` | `source ~/qnx800/qnxsdp-env.sh` was not run in this shell |
| `QNX_TARGET/QNX_HOST are not set` | the same |
| `cannot execute binary file` on the Pi | built for the wrong target (check `file build-qnx/nav`) |
| buscheck: nothing heard | see section 5, from the top; then `CANBUS_IF` on the Pi |
| buscheck hears the PC's own frames but not the Pi's | WSL NAT, or the Windows firewall |
| `canbus: WARNING IP_MULTICAST_IF` | the stack refused the interface: frames leave on the default card. Set `CANBUS_IF` to the card that *is* the default, or fix the route |
| bench: `no CLUSTER frames received` | cluster_core is not running on the Pi, or the bus is not connected (buscheck first) |
| bench passes on the PC but times out against the Pi | compare `late max` in core.log: is the Pi overloaded? |

## Plan B: Raspberry Pi OS instead of QNX

Everything except the real-time OS can be done with the normal Pi image (64-bit Raspberry Pi OS):

```bash
cmake -S target -B build-a64 -DCMAKE_TOOLCHAIN_FILE=$PWD/target/cmake/linux-aarch64.cmake
cmake --build build-a64
BUILD=build-a64 PI_USER=pi scripts/pi/deploy.sh <pi>
```

On Linux, `--prio` needs root or an rtprio limit (`sudo ./run_target.sh <pi>`).
