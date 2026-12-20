## M17 · QNX on the Pi, release

**My plan (write before reading the toolchain files and cycle_stats.c):**

-

**What I learned / differences from the reference:**

-

**Explain it (answer out loud, then write one line each):**

- What does a CMake toolchain file tell CMake that it cannot find out by itself when cross-compiling?
  Why must the path to it be absolute?
- The C target was already "POSIX". Name two things that still had to be checked before trusting it
  on another CPU and OS, and which test checks each.
- The ARM64 build gives bit-identical filter output to the x86_64 build. Why is that not automatic for
  floating-point code, and what in the build could break it (think: compiler flags, fused multiply-add)?
- Running the tests under qemu proves some things about the Pi and not others. Name two of each.
- How is "lateness" of a cycle defined in cycle_stats.c, and what is an overrun? Why does the module
  take the lateness as an argument instead of reading the clock itself?
- Why did every cycle start 0-1 ms late before the fix? Why does the fix use `clock_nanosleep` only
  for the last fraction of a millisecond, and not for the whole wait?
- Under load, normal priority gave a 3.7 ms late cycle and SCHED_FIFO 20 gave 23 us. What does the
  scheduler do differently? Which cluster rule would a 100 ms delay break?
- Why does run_target.sh give cluster_core a higher priority than nav, and not the other way round?
  What can go wrong with a SCHED_FIFO process that never blocks?
- Multicast between two machines "fails silently". What does that mean, and which four things in
  buscheck's hint list cause it? Why does TTL 1 keep the bus on one subnet?
- `canbus_udp.c` ignored the return value of `setsockopt(IP_MULTICAST_IF)`. What happened when it
  failed, and why was it found under qemu and not on Linux?
- Why one version number in five places, and a test that compares them? What would a mismatch
  between the tag and `fusionlab.__version__` cause for someone who downloads the release?
- What does SHA256SUMS protect against, and what does it not protect against?
- The release workflow builds Linux x86_64 and aarch64 but not QNX. Why not, and how does the QNX
  build get into the release anyway?

**Experiments (predict first, then run):**

- Build for aarch64 in WSL and run `file build-a64/cluster_core`, then `./build-a64/cluster_core`
  directly (without qemu). What happens, and why does `ctest` still work?
- Run `target/build/cluster_core` for 30 s with nothing else running, Ctrl+C, and read the cycle line.
  Then start two busy loops (`for i in 1 2; do (timeout 30 sh -c 'while :; do :; done' &); done`) and
  run it again, once normally and once with `sudo ... --prio 20`. Compare max and p99.9.
- Undo the fix for one run: change `left / 1000` back to `(left + 999) / 1000` and remove the
  `left < 1000` branch. What do mean and p99 become? Put the fix back.
- `python3 -m fusionlab.buscheck` with nothing running, then with `cluster_core` running, then with
  `nav` running too. Which messages appear when, and why is NAV_STATE missing until the bench starts?
- Set `CANBUS_IF` to your WSL address (`hostname -I`) for `cluster_core` but leave buscheck on
  127.0.0.1. What does buscheck hear? Now the other way round.
- `python3 scripts/release.py --list`, then `python3 scripts/release.py`. Open one tarball: what is in
  it, and what would you still need on the Pi to run it?
- Change the version in `target/include/version.h` only and run `pytest -q tests/test_release.py`.
  Which test fails, with what message? Put it back.
- If you have a Pi (QNX or Raspberry Pi OS): follow docs/qnx_pi.md and fill in its table.

**Done-checklist**

- [ ] `ctest --test-dir build-a64` passes under qemu in WSL
- [ ] `pytest -q` passes (with tests/test_release.py and tests/test_buscheck.py)
- [ ] I measured the cycle timing idle and under load, with and without `--prio`
- [ ] `python3 scripts/release.py` builds dist/ and I looked inside a tarball
- [ ] I answered the questions above without notes
- [ ] CI is green, including the new aarch64 job
- [ ] Committed and tagged `m17-release`, and tagged `v1.0.0` (the release workflow ran)
- [ ] (with a Pi) the table in docs/qnx_pi.md is filled in
