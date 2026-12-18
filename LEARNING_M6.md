M6 · Lock-out recovery and the benchmark

My plan (write before reading the new code):

When GNSS has been rejected for 10 s in a row, assume the filter is the one that is wrong: inflate its uncertainty so the gate opens again. Then benchmark all modes over 10 seeds.

What I learned / differences from the reference:

Recovery fixes the gyro case and breaks the drift case: from GNSS alone the filter cannot tell "I am wrong" from "GNSS is slowly lying".
It is the position uncertainty that opens the gate. Inflating only heading and bias does not recover at all.

Explain it (answer out loud, then write one line each):

Why does the gated filter lock itself out after the gyro bias step? 
(from M5, in one sentence) Its heading goes wrong, so every honest fix lands outside the gate and is rejected, and without fixes it can never correct the heading.

What exactly does the recovery change in P, and why not the speed? 
P → D P D with D = diag(25, 25, 25, 1, 25): the standard deviations of position, heading and bias ×25 (variances ×625). The wheel measures speed directly and well, so speed is not the suspect.

Why does inflating P make the next fixes pass the gate? 
(look at S = HPH' + R) S = H P H' + R grows with the position variance, so NIS = y' S⁻¹ y drops below the gate. K grows too, so the filter jumps to GNSS.

After the recovery the filter learns the new bias in ~25 s (0.0241). Why could M5 never learn it, and M4 only slowly (0.0204)? M5 rejected every fix, so it got no information. M4 used the fixes, but with a tiny bias variance (small gain). The recovery inflates the bias variance, so the gain is big.

Why does the recovery make the slow drift 7x worse, and why is "NOMINAL while 29 m off" the most dangerous result in the whole project so far? 
After 10 s it re-opens the gate to a GNSS that really is lying, and follows it. Saying NOMINAL while wrong is worse than any error, because the driver or system trusts it.

The third drift recovery (89.2 s) comes after the fault ended. Did it help or hurt? Why? 
It helped: GNSS was honest again, so re-opening snapped it back from 35 m to 1.4 m in 0.4 s, NOMINAL from about 92 s, 0.2 m at the end.

Why can no lock-out length fix both faults? What information would the filter need to tell "my heading is wrong" from "GNSS is slowly lying"? (hint: which sensors don't involve GNSS?)
 A short lock-out helps the gyro case and hurts the drift, a long one the opposite. It needs a check that doesn't involve GNSS: for example, comparing the heading change from the gyro with what wheel/vehicle motion says, a second heading source (dual antenna, magnetometer), or detectors over time (CUSUM/GLR).

Why does the benchmark average 10 seeds instead of reporting seed 1? 
One drive can be lucky or unlucky (the dropout is 0.53 m on seed 1 and 0.23 m on seed 3). The average makes the modes comparable.

Experiments (predict first, then run):

EKFConfig(lockout_inflate=5) and EKFConfig(lockout_inflate=100) on gyro_bias_step and gnss_drift: what changes? → 3 seeds: gyro 18.1 / 7.6 / 7.2 m, drift 9.9 / 17.9 / 17.0 m for 5 / 25 / 100. A small inflation opens the gate less, so the gyro case recovers slower but the drift is hurt less. 100 is about the same as 25: once S is big enough the fix is accepted.
python -m fusionlab.benchmark --seeds 3 vs 10: how much do the averages move? → 54 runs in 16 s. The averages move a few tenths: gyro with recovery 7.62 vs 7.77 m, drift with recovery 17.88 vs 17.57 m, drift with gating 2.04 vs 2.42 m. The dropout moves most (0.46 vs 0.67 m).
Inflate only the heading and bias (not position) at recovery, by editing D in update_gnss: does the gyro case still recover? Does the drift case get better or worse? (undo afterwards) → D = diag(1, 1, f, 1, f): the gyro case no longer recovers (94 m, five recoveries in a row, bias estimate blows up to 8.2). The drift gets better (2.0 m). The position stays tight, so S stays small and the gate stays closed: it is the position inflation that opens the gate. (Undone afterwards.)

Done-checklist

[x] python -m pytest -q passes (68 tests), run twice (verified 2026-12-18: 68 passed / 68 passed)
[ ] python scripts/plot_m6.py runs and I can explain all four panels (verified 2026-12-18: ✅ runs — explaining is yours)
[x] python -m fusionlab.benchmark runs and docs/results.md matches the README table (verified 2026-12-18: 180 runs in 55 s; results.md identical to the committed one, all 15 README values match)
[x] Committed and tagged m06-recovery-benchmark; Phase 1 done (verified 2026-12-18: tag → f618cf7)