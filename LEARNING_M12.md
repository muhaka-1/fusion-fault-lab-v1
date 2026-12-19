M12 · The EKF in C, parity with Python

My plan (write before reading ekf.c):

Port the Python filter to C without malloc, and prove with a parity test that both give the same numbers, decisions and status on every step.

What I learned:

Parity catches what unit tests can't: a C change can pass every C test and still disagree with the reference.
Some changes are invisible to parity (update order, the short covariance form), and some only to unit tests (the wrap rule).

Explain it (answer out loud, then write one line each):

Why design the filter in Python first and port it, instead of writing it in C from the start? Python is fast to change, plot and test, so the design settles there. Once it is stable it becomes the reference, and the C port can be checked against it number by number.
Why is the parity limit 1 µm for position but 1e-9 for heading? Why not demand exactly 0? Positions are tens to hundreds of metres and add up over 12 000 steps, while heading is about 1 rad, so the limits are similar relative to the size of the numbers. Exactly 0 is impossible because C and numpy do the floating-point operations in a different order.
The measured difference is ~1e-12 m, not 0. Where does it come from, if the maths is the same? Rounding. numpy and my C loops add the same terms in a different order (and numpy may use fused multiply-add), so the last bits differ and add up a little over the drive.
Why does replay_input write numbers with repr()? What would f"{x:.6f}" do to the parity? repr() writes the shortest decimal that reads back as exactly the same double, so C gets identical inputs. f"{x:.6f}" would round every input to 1e-6, so C would filter different data and parity would fail for the wrong reason.
ekf_wrap has an extra line compared to a plain fmod. Why? Give an angle where they differ. C fmod keeps the sign of the number being divided, Python % takes the sign of the divisor. For a = −π − 0.1, Python gives π − 0.1 = 3.042, plain fmod gives −3.242: the same angle, but a different number.
Python uses scipy.stats.chi2.ppf. What does chi2.c do instead, and how is it checked? No scipy in C: chi2.c computes the chi-square CDF itself (incomplete gamma function), uses the closed form −2 ln(1 − p) for 2 degrees of freedom and bisection otherwise. The unit test chi2_matches_scipy checks it against scipy's values (10.8276, 13.8155, …) to 1e-9.
Why compare the accept/reject decision on every GNSS fix, not only the final position error? A different gate decision can end up with almost the same final position, because the filter recovers. Comparing every decision checks the logic itself, not just its result.
Why compare the status on every step? Which bug would a final-value check miss? A status that is one step late (an off-by-one in a timeout), or that flickers to DEGRADED and back, would end in the same final status.
Why must C and Python sum the monitor window oldest-first? (look at monitor_on_update) Floating-point addition is not associative: a different order changes the last bits. With a window sum close to the alarm threshold, that could flip the alarm, and then the status no longer matches.
The C filter uses no malloc. Why does that matter on the car (and on QNX)? Memory use and timing are fixed and known: nothing can fail at runtime with out-of-memory, there is no fragmentation, and allocation never takes an unpredictable time. Safety rules (MISRA) forbid dynamic allocation after start-up.
C was about 10 × faster in plot_m12.py. Is that why we port it? What are the real reasons? No, speed is a bonus. The real reasons: it runs on the target (Pi, QNX) without a Python runtime, with predictable real-time behaviour (no garbage collector), controlled memory, and in a language that automotive tools and standards support.

Experiments (predict first, then run):

In ekf.c, change the default sigma_gnss from 1.5 to 1.4 (C only) and rebuild. Which parity checks fail first, and for which scenarios? Undo. → All 68 C unit tests still pass, but all 12 parity tests fail on the first check (position): 5.8 cm off in every scenario. With gating, the drift scenario even differs in 20 gate decisions and ends 35.7 m apart. Only parity can catch this.
Replace the Joseph-form covariance update with the short form P = (I - K H) P. Does parity still hold? How big is the difference now? Undo. → Parity still holds (12 passed). The difference stays at ~1e-12 m, at most 1.3e-9 m in the drift case: with the optimal gain both forms are mathematically the same, and only rounding differs.
In nav_replay.c, do the GNSS update before the wheel update. Predict: does the parity test notice? Undo. → Only the gyro bias step and the drift with gating fail (1.7 cm and 7.9 cm). Two independent updates give the same result in any order; only the gate and recovery logic depend on which one comes first.
In ekf_wrap, remove the if (r != 0.0 && r < 0.0) r += w; line. Which unit test fails? Does the parity test fail too? Why or why not? Undo. → wrap_matches_python_modulo fails (−π − 0.1 gives −3.24 instead of 3.04). Parity still passes, because it compares headings modulo 2π: the two numbers are the same angle.
python3 scripts/plot_m12.py --scenario gnss_drift and --scenario wheel_scale: is the difference always below 1e-11? Where in time does it grow, and why there? → Yes, always below 1e-11 (max 3.8e-12 m for the drift, 5.7e-13 m for the wheel fault). In the drift it grows after the recoveries (57.8, 67.8, 89.8 s), when P is blown up ×625 and the numbers get bigger; for the wheel fault it stays flat.

Done-checklist

[x] unit_tests says 61/61, and test_parity.py passes (12) in WSL (verified 2026-12-18: 61/61 (376 checks); parity 12 passed)
[x] I ran plot_m12.py and can explain both panels (verified 2026-12-18: ✅ runs — explaining both panels is yours)
[x] I broke parity on purpose at least once and saw which check caught it (verified 2026-12-18: done in the experiments above (sigma_gnss in C only → 12/12 parity fail) — redo it yourself to own it)
[x ] CI is green, including the parity step
[x] Committed and tagged m12-ekf-in-c (verified 2026-12-18: tag → 7a345b5)