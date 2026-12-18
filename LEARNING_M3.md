M3 · Gyro bias and wheel speed

My plan (write before reading the new parts of ekf.py):

Add the gyro bias as a 5th state that the filter learns from GNSS, and add wheel speed as a second measurement.

What I learned:

A state that nothing measures can still be learned, through the links (correlations) the filter builds in P.
Learning needs motion: driving straight is enough, standing still is not.

Explain it (answer out loud, then write one line each):

Nothing measures the bias directly. How does the filter learn it? (look at F[2, 4] and at what GNSS fixes say about heading) F[2, 4] = −dt says the heading is predicted from gyro minus bias, so P links heading errors to bias errors. When GNSS fixes show the car drifting sideways, that heading error flows through the link into the bias.
Why does it take 20–30 s to learn, and why is that time the same for a bias of 0.004 and 0.01? The speed of learning is set by P, Q and R, not by the size of the bias: the filter removes the same share of the error every second. I measured within 10 %: 21 s for 0.004, 15 s for 0.01, 18 s for −0.006.
Why is the bias modelled as a slow random walk (q_bias) instead of a fixed constant? Real biases drift with temperature. With q_bias = 0 the bias variance would shrink to zero and the filter would stop learning, so it could never follow a change.
What would happen if the car only drove straight at constant speed? (hint: observability) It still works as long as the car moves: a heading error makes the car drift sideways, and GNSS sees that. I tested it: straight at 12 m/s, bias learned exactly (0.0040). Standing still is the real problem: heading no longer moves the position, so heading and bias are unobservable (heading RMSE 14.6°, bias 0.0011).
The wheel measures speed only. Why does it still improve the position a little (0.32 -> 0.27 m)? Better speed (RMSE 0.066 → 0.009 m/s) means the position along the road is predicted better between GNSS fixes.
Why does the wheel NIS average 1 while the GNSS NIS averages 2? NIS averages its degrees of freedom: the wheel gives one number, a GNSS fix gives two.
Why does update_wheel move only the speed at the start, but later also nudge x, y and heading? At the start P is diagonal, so K = P H'/S only has a speed entry (I got K = [0, 0, 0, 0.99, 0]). Predicting builds links between speed and position, so later a speed correction also moves them.

Experiments (predict first, then run):

python -m fusionlab.run --bias -0.006: does a negative bias work as well? → Works just as well: RMSE 0.274 m, bias learned −0.0060, within 10 % after 18 s.
EKFConfig(p0_bias=0.001): the filter is told the bias is almost certainly tiny. How long does it take to learn 0.004 now? Look at the bias panel of a plot or print r.est[::500, 4]. → Slower start: bias 0.0003 at 10 s, 0.0024 at 20 s, 0.0040 at 35 s; within 10 % after 28 s instead of 21 s; RMSE 0.33 m instead of 0.275 m.
EKFConfig(q_bias=1e-3): the bias may wander 100x faster. What happens to the bias estimate and the heading? Is the filter still consistent? → The estimate never settles; it wanders between 0.0015 and 0.0063. Heading RMSE 0.63° → 0.73°, position RMSE 0.275 → 0.417 m. Still consistent (NIS 1.95, 100 % within 2σ): it honestly trusts itself less, so it is less precise.
python -m fusionlab.run --no-wheel --seed 4 vs with the wheel: how much does the wheel help on a different drive? → 0.495 → 0.430 m with the wheel (−13 %); on seed 1 0.323 → 0.275 m (−15 %).

Done-checklist

[x] python -m pytest -q passes (26 tests), run twice (verified 2026-12-18: 26 passed / 26 passed)
[x] python scripts/plot_m3.py runs and I can explain all four panels (verified 2026-12-18: ✅ runs, writes docs/m3_bias_wheel.png 
[x] Committed and tagged m03-bias-wheel (verified 2026-12-18: tag on GitHub → 66d94da)