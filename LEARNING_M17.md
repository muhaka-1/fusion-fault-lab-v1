## M17 · QNX on the Pi, release

**My plan (write before reading the toolchain files and cycle_stats.c):**

- Prove the C target on the Pi's CPU without a Pi:
  - cross-compile for aarch64;
  - run the unit tests, CAN vectors and EKF parity under qemu;
  - drive the bench against the ARM binaries.
- Write a QNX toolchain file and a step-by-step Pi guide for the part that needs hardware.
- Make cluster_core measure its own cycle timing, and add a real-time priority option.
- Turn the project into a release: one version, a build script, a GitHub release workflow.

**What I learned:**

- **Measuring found bugs before it found anything about the OS.**
  - The wait was rounded up to whole milliseconds, so every cycle started up to 1 ms late.
  - A refused multicast option was ignored, so frames could silently leave on the wrong network card.
- **A short measurement flatters.** A 3 s run said 23 µs worst case with real-time priority. A 30 s run caught a 656 µs spike. Quote p99.9 together with the length of the run.
- **"Runs on ARM" is not one fact.** The ARM build gives the same numbers, but the Linux release needs glibc 2.38 because of `fmod`. That is newer than Debian 12.

**Explain it (answer out loud, then write one line each):**

- What does a CMake toolchain file tell CMake that it cannot find out by itself when cross-compiling? Why must the path to it be absolute?
  - CMake normally assumes it is building for the machine it runs on. The toolchain file tells it:
    - the target OS and CPU (`CMAKE_SYSTEM_NAME`, `CMAKE_SYSTEM_PROCESSOR`);
    - which compiler to use (`aarch64-linux-gnu-gcc`, or `qcc` with `gcc_ntoaarch64le`);
    - where the target's headers and libraries are (sysroot / find root, so it never picks up the PC's own);
    - how to run target programs for tests (`CMAKE_CROSSCOMPILING_EMULATOR`, i.e. qemu).
  - It must be absolute because CMake resolves a relative path from the build folder, not the folder you typed the command in. `target/cmake/...` was not found until I used `$PWD/target/cmake/...`.
- The C target was already "POSIX". Name two things that still had to be checked before trusting it on another CPU and OS, and which test checks each.
  - **Byte layout and arithmetic on another CPU:** encoding, CRC and the floating-point filter. `can_vectors_match` checks the frames are byte-identical; the parity tests and `test_c_nav_is_bit_identical_on_arm64_and_this_cpu` check the filter numbers.
  - **The network stack actually doing what we asked:** a multicast option can be refused without the send failing. `canbus_udp.c` now checks every option and warns. `buscheck` (and `tests/test_buscheck.py`) shows who is heard and from which address.
  - Also checked: the code compiles with warnings as errors on another compiler (the ARM gcc build).
- The ARM64 build gives bit-identical filter output to the x86_64 build. Why is that not automatic for floating-point code, and what in the build could break it (think: compiler flags, fused multiply-add)?
  - Both CPUs use IEEE-754 doubles, but the compiler decides the order of operations and whether to round in between. ARM64 has fused multiply-add (`fmadd`), which computes `a*b+c` with one rounding instead of two. If GCC uses it, the last bit changes, and through the EKF those differences grow.
  - Our build uses `-std=c11` with extensions off, which sets `-ffp-contract=off`. The ARM `libfc_nav.a` contains 0 fused instructions.
  - It would break with `-std=gnu11` (GCC then defaults to `-ffp-contract=fast`), with `-ffast-math`, or with different `libm` results for `sin`, `cos` and `fmod`.
- Running the tests under qemu proves some things about the Pi and not others. Name two of each.
  - **Proves:**
    - the code compiles and runs on the aarch64 instruction set and ABI (struct layout, 64-bit longs, little-endian);
    - the arithmetic is identical (CAN bytes, CRC, EKF to the bit);
    - the whole protocol works against the ARM binaries (bench 26 of 26).
  - **Does not prove:**
    - timing: qemu translates instructions and runs on the PC's scheduler, so cycle numbers under qemu mean nothing for the Pi;
    - QNX itself: `qcc`, its libc, and the io-sock network stack;
    - the real Ethernet path between two machines (multicast across a switch, a firewall).
    - qemu even differs from both: it refuses `IP_MULTICAST_IF`.
- How is "lateness" of a cycle defined in cycle_stats.c, and what is an overrun? Why does the module take the lateness as an argument instead of reading the clock itself?
  - **Lateness** is the time the cycle's work starts minus the time it was scheduled to start (`now - next`). Waking early counts as 0. An **overrun** is a cycle that is a whole period (10 ms) or more late, which means one cycle was effectively lost.
  - The module takes the lateness as an argument so it stays pure: no clock and no OS calls. The unit tests can feed exact values (−30, 9999, 10000, 25000 µs) and check the histogram and percentiles exactly, on any machine, in any build, including under qemu.
- Why did every cycle start 0-1 ms late before the fix? Why does the fix use `clock_nanosleep` only for the last fraction of a millisecond, and not for the whole wait?
  - `poll()` only takes whole milliseconds, and the code rounded the remaining time up (`(left + 999) / 1000`), so it always slept up to 1 ms past the deadline. Measured over 30 s without the fix: mean 639 µs, p99 < 1150 µs. With the fix: mean 106 µs, p99 < 250 µs.
  - The core has to keep receiving frames while it waits. `poll()` wakes as soon as a frame arrives; `clock_nanosleep` would sleep straight through incoming frames.
  - So it polls for the whole milliseconds, drains anything already waiting, and uses the precise sleep only for the last < 1 ms. A frame that arrives in that gap is handled at the start of the next cycle.
- Under load, normal priority gave a 3.7 ms late cycle and SCHED_FIFO 20 gave 23 us. What does the scheduler do differently? Which cluster rule would a 100 ms delay break?
  - At normal priority (SCHED_OTHER) the scheduler shares the CPU fairly. When cluster_core's timer expires, it may have to wait until a busy process uses up its time slice.
  - A SCHED_FIFO thread pre-empts every normal process as soon as it is runnable, so it starts almost on time.
  - My 30 s re-measurement, both cores busy: normal priority had max 4717 µs and p99.9 < 2800 µs. Priority 20 had max 656 µs and p99.9 < 100 µs. (The 23 µs came from a 3 s run, too short to catch the rare spike.)
  - A 100 ms delay would break the timeouts that rely on the core being on time:
    - R7: no ECU frame for 100 ms → dashes;
    - the 120–200 ms reaction limits in the bench;
    - R13: a stale value must never stay on screen.
- Why does run_target.sh give cluster_core a higher priority than nav, and not the other way round? What can go wrong with a SCHED_FIFO process that never blocks?
  - cluster_core is the decider and the safety net. If nav hangs or runs long, the core must still run and show NAV DATA LOST (R11). If nav were higher and spun, it could starve the very process that is supposed to notice nav's failure.
  - A SCHED_FIFO process that never blocks (a busy loop, a stuck `while`) is never pre-empted by anything at a lower priority. Everything below it, including shells and ssh on that core, stops.
  - That is why both processes block in `poll()` and `clock_nanosleep` every cycle. On QNX it's also why ssh, which runs at a normal priority, still works.
- Multicast between two machines "fails silently". What does that mean, and which four things in buscheck's hint list cause it? Why does TTL 1 keep the bus on one subnet?
  - Nothing returns an error: `sendto` succeeds and the receiver simply never gets a frame. Each side just sees "no data", which looks the same as "the other side isn't running".
  - The causes in buscheck's list:
    1. `CANBUS_IF` is not the card that connects the two machines;
    2. the machines are on different subnets, with a router between them;
    3. WSL2 in NAT mode doesn't pass multicast to the LAN;
    4. a firewall blocks UDP port 42424.
    - The first item, "nothing is sending", is the honest fifth.
  - TTL 1 means the packet may cross no router: the first router decrements the TTL to 0 and drops it. The bus can never leak beyond the local network.
- `canbus_udp.c` ignored the return value of `setsockopt(IP_MULTICAST_IF)`. What happened when it failed, and why was it found under qemu and not on Linux?
  - When it failed, the socket kept the default outgoing card. Frames went out on eth0 instead of the loopback card the receivers had joined, so nobody heard them. There was no error: `sendto` still succeeded.
  - Linux accepts the option, so it never failed there. qemu 8.2's user-mode emulation doesn't translate `IP_MULTICAST_IF` and returns ENOPROTOOPT.
  - The first ARM bench run gave 0 of 26, and `qemu -strace` showed the refused call.
  - The code now tries both forms (`in_addr`, then `ip_mreq`) and prints a WARNING if both fail.
- Why one version number in five places, and a test that compares them? What would a mismatch between the tag and `fusionlab.__version__` cause for someone who downloads the release?
  - Each place serves a different reader:
    - `pyproject.toml`: pip and the wheel name;
    - `__version__`: the backend's `/api/health`;
    - `version.h`: the C programs' `--version`;
    - `project()` in CMake;
    - `CHANGELOG.md`: people.
  - A test is the only way to keep five copies in sync. It failed at once when I changed only `version.h` (experiment below).
  - On a mismatch, a download labelled v1.0.0 would contain code that reports another version, or old code. A bug report would then name the wrong version, and nobody could tell which code they actually have. That is why the release workflow refuses a tag that doesn't match the code.
- What does SHA256SUMS protect against, and what does it not protect against?
  - **Protects against:** a corrupted or truncated download, and a file swapped after the sums were taken, if you get the sums from a trusted place. You check with `sha256sum -c SHA256SUMS`.
  - **Does not protect against:** an attacker who can replace both the file and SHA256SUMS (they sit side by side on the same release page). That needs a signature, e.g. GPG, Sigstore or GitHub artifact attestations. It also says nothing about whether the code is good, only that the bytes are the ones that were built.
- The release workflow builds Linux x86_64 and aarch64 but not QNX. Why not, and how does the QNX build get into the release anyway?
  - The QNX SDP is licensed. It needs my myQNX account and can't be installed on GitHub's runners, and the free licence is for non-commercial use on my own machines.
  - I build QNX locally with `source qnxsdp-env.sh`, then `python3 scripts/release.py --targets qnx800-aarch64le`, which builds and packs it; its tests run on the Pi via `deploy.sh`.
  - Then I upload it to the existing release: `gh release upload v1.0.0 dist/*qnx800*.tar.gz`, and add its sum to SHA256SUMS.

**Experiments (predict first, then run):**

- Build for aarch64 in WSL and run `file build-a64/cluster_core`, then `./build-a64/cluster_core` directly (without qemu). What happens, and why does `ctest` still work?
  → `ELF 64-bit LSB pie executable, ARM aarch64, dynamically linked, interpreter /lib/ld-linux-aarch64.so.1`.
  → Run directly here: `cannot execute binary file: Exec format error` (exit 126). The x86 CPU can't run ARM instructions.
  → In your WSL, `qemu-user-binfmt` was installed with qemu, so Linux may hand the file to qemu automatically. It then stops on the missing ARM loader `/lib/ld-linux-aarch64.so.1` instead; the ARM libraries live in `/usr/aarch64-linux-gnu`.
  → `ctest` works because the toolchain file sets `CMAKE_CROSSCOMPILING_EMULATOR` to `qemu-aarch64 -L /usr/aarch64-linux-gnu`, so every test runs through qemu with the ARM library folder.
- Run `target/build/cluster_core` for 30 s with nothing else running, Ctrl+C, and read the cycle line. Then start two busy loops and run it again, once normally and once with `sudo ... --prio 20`. Compare max and p99.9.
  → 30 s each, 3000 cycles, 0 overruns in all three runs:

    | Run | mean | p99 | p99.9 | max |
    |---|---|---|---|---|
    | idle, normal | 106 µs | < 250 µs | < 1500 µs | 2278 µs |
    | busy, normal | 104 µs | < 600 µs | < 2800 µs | 4717 µs |
    | busy, prio 20 | 24 µs | < 100 µs | < 100 µs | 656 µs |

  → Priority hardly changes the typical cycle. It cuts the tail: p99.9 is about 28× lower and max about 7× lower. The one 656 µs spike over 30 s is the VM this runs in; on QNX on the Pi that tail is what to measure.
- Undo the fix for one run: change `left / 1000` back to `(left + 999) / 1000` and remove the `left < 1000` branch. What do mean and p99 become? Put the fix back.
  → 30 s without the fix: mean 639 µs, p99 < 1150 µs, p99.9 < 1450 µs, max 2256 µs. With the fix (idle run above): mean 106 µs, p99 < 250 µs.
  → The mean rises by about half a millisecond: the round-up adds 0–1 ms to every cycle, uniformly.
  → I built the broken version in a separate copy (`/tmp/oldfix`), so the fix is still in the repo.
- `python3 -m fusionlab.buscheck` with nothing running, then with `cluster_core` running, then with `nav` running too. Which messages appear when, and why is NAV_STATE missing until the bench starts?
  → Nothing running: "Nothing was heard. Check, in this order: …", exit 1.
  → With cluster_core: CLUSTER_A and CLUSTER_B, 20.0/s each, E2E `OK 30, INITIAL 1`, sender 127.0.0.1. The core sends even with no inputs; the values just show as dashes.
  → With nav too: still only CLUSTER_A/B. nav's clock is the IMU frame count, so with no IMU frames it never steps and publishes nothing. NAV_STATE/POSE/DIAG appear once the bench or sensorplay sends IMU.
- Set `CANBUS_IF` to your WSL address (`hostname -I`) for `cluster_core` but leave buscheck on 127.0.0.1. What does buscheck hear? Now the other way round.
  → Here the machine's address was 192.0.2.2. Core on 192.0.2.2, buscheck on 127.0.0.1: it still heard CLUSTER_A, sender 192.0.2.2. The other way round: heard, sender 127.0.0.1.
  → On one machine the mismatch is hidden: Linux loops multicast back to every local socket in the group, whichever card it joined on. The sender column is the clue that the core is on the "wrong" card.
  → Between two machines the same mismatch means silence. That's why buscheck shows the sender address.
- `python3 scripts/release.py --list`, then `python3 scripts/release.py`. Open one tarball: what is in it, and what would you still need on the Pi to run it?
  → `--list`: linux-x86_64 yes (tests native), linux-aarch64 yes (tests under qemu), qnx800-aarch64le no ("QNX SDP not loaded (source qnxsdp-env.sh)").
  → The build gives `fusion-fault-lab-1.0.0-linux-x86_64.tar.gz` (155 kB), `-linux-aarch64.tar.gz` (151 kB), `fusionlab-1.0.0-py3-none-any.whl` (62 kB) and SHA256SUMS.
  → In the aarch64 tarball:
    - `bin/`: cluster_core, nav, display_term, unit_tests, can_vectors and can_vectors.txt, run_target.sh, nav_replay, cluster_sim, e2e_demo;
    - README.md, CHANGELOG.md, docs/cluster_rules.md, docs/can_messages.md, docs/qnx_pi.md, BUILD_INFO.txt.
  → On the Pi it needs:
    - a 64-bit Linux;
    - **glibc 2.38 or newer**: all four programs require `fmod@GLIBC_2.38`, so Ubuntu 24.04 or Debian 13 work, a Debian 12-based Raspberry Pi OS does not ("version GLIBC_2.38 not found");
    - the Pi's own IP address for `run_target.sh`;
    - a bench PC on the same subnet.
  → On QNX it needs the qnx800 tarball instead.
- Change the version in `target/include/version.h` only and run `pytest -q tests/test_release.py`. Which test fails, with what message? Put it back.
  → `test_one_version_everywhere` fails with `AssertionError: target/include/version.h`, showing the file now says `"1.0.1"`. It named the file at once; the backend version test still passed.
  → Put back: 2 passed.
- If you have a Pi (QNX or Raspberry Pi OS): follow docs/qnx_pi.md and fill in its table.
  → Not done: it needs the board and the QNX SDP. For a Raspberry Pi OS image, check its Debian version first (see the glibc note above).

**Done-checklist**

- [x] `ctest --test-dir build-a64` passes under qemu in WSL  *(verified 2026-12-20: your WSL 2/2, here 2/2)*
- [x] `pytest -q` passes (with tests/test_release.py and tests/test_buscheck.py)  *(verified 2026-12-20: 173 passed here; in your WSL 171 + 1 skipped + 1 timing failure, fixed by m17-fix1 → test_backend 11/11)*
- [x] I measured the cycle timing idle and under load, with and without `--prio`  *(✅ done here, numbers above — run it yourself in WSL to own it)*
- [x] `python3 scripts/release.py` builds dist/ and I looked inside a tarball  *(✅ builds here: 2 tarballs + wheel + SHA256SUMS — looking inside is yours)*
- [x] CI is green, including the new aarch64 job
- [x] Committed and tagged `m17-release`, and tagged `v1.0.0` (the release workflow ran)  *(⚠ committed as 8787dc1, but both tags point at 031618f, the M16 commit, so the release workflow ran on old code; see the fix)*
- [] (with a Pi) the table in docs/qnx_pi.md is filled in