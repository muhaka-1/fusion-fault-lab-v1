M5 · NIS gating and the fault monitor

My plan (write before reading the new code):

Check every measurement against a chi-square gate before using it, add a windowed test for slow faults, and report a status.

What I learned / differences from the reference:

Gating fixes sudden faults completely, but when the filter itself is wrong it rejects the truth.
A status is only as honest as the filter's own uncertainty: 454 m off with a σ of 3 m still says DEGRADED, not UNAVAILABLE.

Explain it (answer out loud, then write one line each):

Why is the GNSS gate 13.8 and the wheel gate 10.8, both at 99.9 %? 
Same probability, but chi-square with 2 degrees of freedom (a 2-D fix) vs 1 (one speed).

At 99.9 %, how many good GNSS fixes per hour does the gate reject by mistake? Is that a problem? 
5 Hz × 3600 s = 18 000 fixes, so about 18 per hour. Not a problem: each costs 0.2 s of information and the filter dead-reckons through it.

Why does a rejected measurement leave both x and P untouched?
 Nothing from a measurement I don't trust should change the state, and P must not shrink either: the uncertainty keeps growing through predict, which is honest.
 
 The drift is caught after 3.5 s, the jump after 0.0 s. Why? What does the windowed test add? 
 The jump is huge in one fix (NIS 733), while the drift starts at 0 and grows 1 m/s, so each fix alone looks normal for a while. The windowed test sums the last 10 NIS and catches many slightly-too-big fixes that the single gate lets through.

Why is the dropout detected by the status (a timeout), not by the gate? With no fixes there is nothing to gate; DEGRADED comes after 1 s without an accepted fix (0.81 s after the dropout started).
The jump: with gating on the filter is fine immediately after the fault. Compare with M4, where it was still 7 m off 20 s later. 

Why the difference? The wrong fixes never get in, so the estimate is never pulled away and nothing has to be recovered (0.07 m during the jump vs 9.5 m without gating).

The gyro bias step: why does gating make it 13x worse? Why does the status stay DEGRADED instead of UNAVAILABLE while the filter is 450 m off? 
Once the heading is wrong, honest fixes look like faults and all get rejected, so the filter dead-reckons with the wrong bias (454 m). UNAVAILABLE needs the filter's own σ above 5 m, but it thinks it is 3.0 m: it does not know it is wrong.

Gating with alarm off vs on: in --no-gating runs the detection delays are still reported. Why? The checks (gate test and windowed alarm) still run and flag the fixes; --no-gating only means the filter uses them anyway.

Experiments (predict first, then run):

EKFConfig(gate_prob=0.99) on nominal and on gnss_drift: false rejections vs drift error? → False rejections on nominal 0.33 % → 1.33 % (RMSE 0.285 → 0.32 m); drift RMSE during 2.50 → 1.79 m, max 4.37 → 3.11 m.
EKFConfig(gate_prob=0.99999) on gnss_jump: is the 40 m jump still rejected? And a 4 m jump? → Gate 23.0: the 40 m jump is still rejected (0.07 m during). A 4 m jump is still caught, after 0.6 s instead of 0.4 s; it costs about 1 m either way.
MonitorConfig(window=30) on gnss_drift: is the drift detected sooner or later? Why? → Detected after the same 3.6 s, because the single gate catches it first. The long window remembers the bad fixes longer, so DEGRADED lasts longer (NOMINAL share 68 % → 65 %).
python -m fusionlab.run --scenario gyro_bias_step and look at the status changes line: when does it go DEGRADED, and does it ever come back? → UNAVAILABLE at 0 s (start-up), NOMINAL from 0.2 s, DEGRADED at 56.2 s and it never comes back; final error 454 m with σ 3.0 m.

Done-checklist

[x] pip install -e ".[dev]" done (scipy), python -m pytest -q passes (57 tests), run twice (verified 2026-12-18: scipy present; 57 passed / 57 passed)
[x] python scripts/plot_m5.py runs and I can explain all six panels and the status strips (verified 2026-12-18: ✅ runs, writes docs/m5_gating.png — explaining is yours)
[x] Committed and tagged m05-gating-monitor (verified 2026-12-18: tag → 2f738cf)