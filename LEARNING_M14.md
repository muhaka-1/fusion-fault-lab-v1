## M14 · The bench

**My plan (write before reading bench.py):**

-

**What I learned / differences from the reference:**

-

**Explain it (answer out loud, then write one line each):**

- What is the difference between the bench and the target? Why must the bench never decide what
  the cluster shows?
- Why is reaction time measured on the bus (first frame sent → first CLUSTER frame), and not by
  asking the C code? Why is every measured time "accurate to about one frame"?
- Where does each limit come from? Rebuild 120 ms (switch), 200 ms (ECU lost), 150 ms (ECU back)
  and 400 ms (IMU lost) from the rules and the core's 10 ms tick and 50 ms output period.
- The contact bounce reads the old level once, 10 ms after the change. Why can't that flicker a
  lamp? What would happen with DEBOUNCE_SAMPLES 1?
- Why is "one press toggles the hazards once" a *hold* (every frame in a window) and not a
  reaction time?
- A frozen counter is found 50 ms later than a corrupt frame. Explain why, frame by frame.
- `ecu ok` after a drop takes ~48 ms, after corrupt or freeze ~99 ms. Why the difference? (Hint:
  what does the receiver's E2E check say about the first good frame after each fault?)
- Why does the speed-needle check leave out the first 0.5 s after every change of ECU mode?
- Why is 400 km/h rejected (R6), and what would the driver see if it were not?
- The nav error rises to ~8 m while the IMU is silent, but the cluster is red. Is that a problem?
  What does R12 promise the driver?
- `test_bench_reports_fail_when_the_target_is_missing`: why does a test of the *bench* belong in
  the project? What bug in `evaluate()` would it catch?

**Experiments (predict first, then run):**

- `bench run --spawn --bounce-ms 40`: which checks change, and why? Is that a bug in the core or a
  bad switch? What does R1's "contacts bounce for 5-15 ms" say?
- Change `DEBOUNCE_SAMPLES` to 1 in `cluster_core.h`, rebuild, run the bench. Which check catches it?
  (Put it back afterwards.)
- Four windows (nav, cluster_core, display_term, `bench run`): watch the display at 13-23 s. Do the
  speed and rpm show `--` every time? For how long?
- Run the bench twice with `--seed 1` and once with `--seed 2`. Which numbers change, which don't?
- In `STANDARD`, set the ECU drop limit to 80 ms. Predict the result before running.
- Start `nav --no-gating` instead of letting the bench spawn it. Which check fails, and with what value?

**Done-checklist**

- [ ] `unit_tests` says 68/68; `pytest -q tests/test_bench.py` 25 passed; system tests 12 passed in WSL
- [ ] `bench run --spawn --plot`: 26 of 26, and I can explain every panel of `docs/m14_bench.png`
- [ ] I broke the core on purpose (DEBOUNCE_SAMPLES 1) and the bench caught it
- [ ] I answered the questions above without notes
- [ ] CI is green
- [ ] Committed and tagged `m14-bench`
