M4 · Fault injection and metrics

My plan (write before reading faults.py):

Break the recorded sensor data in five realistic ways, keep the truth untouched, and measure the error during and after each fault.

What I learned / differences from the reference:

Missing data is mostly harmless; wrong data that the filter believes is what hurts.
The NIS jumps for most faults, so it can be the detector, but a small fault hides inside normal noise.

Explain it (answer out loud, then write one line each):

-Why inject faults into recorded data instead of into the simulator's truth?
 A sensor fault does not move the car. The truth must stay right so I can measure the error, and the same drive can be compared with and without the fault.

-Why is a 20 s GNSS dropout almost harmless (0.5 m), when a 6 s jump costs 13 m? 
A dropout gives no information, so the filter dead-reckons on a good gyro (bias learned) and wheel. A jump gives wrong information that the filter believes and follows (max 12.9 m).The jump lasts 6 s, but the error is still 7 m 20 s later. 

-Why does the filter recover so slowly? (hint: what is K late in the run, from M2?)
 Late in the run P is small, so K is small and each honest fix only corrects a little. It takes many fixes to pull back (7.4 m RMSE in the 20 s after).

-Why does the wheel fault hurt the position so much, when the wheel only measures speed? And why is the error still growing at the moment the fault ends?
 The filter trusts the wheel (0.1 m/s) far more than GNSS for speed, so it believes the car is 15 % faster. Position is the integral of speed, so the error keeps adding up for as long as the fault lasts.The gyro bias step: the filter does learn the new bias in the end (it reaches ~0.02). Why does it take so long, and what does q_bias have to do with it? (M3) After M3 the filter thinks it knows the bias (tiny variance), so the bias gain is tiny. With q_bias = 1e-5 the variance grows back only slowly: 0.0048 at 60 s, 0.0097 at 80 s, 0.0175 at 100 s, 0.0204 at 120 s.
-Which fault can the NIS not show, and what could detect it instead? 
The dropout: no fixes means no NIS. A timeout (no accepted fix for 1 s) catches it, which is M5's status.

After the jump ends, why does the NIS stay above 2 for ~40 s? The estimate is still off, so honest fixes give big surprises until it has recovered. Mean NIS: 52 at 56–61 s, 29 at 60–65 s, 15 at 70–75 s, 9.5 at 80–85 s, 5.6 at 90–95 s.

Experiments (predict first, then run):

python -m fusionlab.run --scenario gnss_jump --no-wheel: does the wheel help or hurt here? → The wheel helps a lot: RMSE during 9.5 → 16.0 m and max 12.9 → 24.7 m without it. The wheel pins the speed, so the wrong fixes can only bend the position.
Make the jump 4 m instead of 40 m (copy the scenario in Python with Fault("gnss_jump", 50, 56, 4.0) and run it with apply_faults + run_filter). Is the max NIS still far above 2? Is a 4 m jump easy or hard to detect? → Max NIS 25.9, still far above 2. But a normal drive also reaches 15.8, so it stands out only about 2× from the noise: hard to detect. It does little damage (max 1.1 m).
EKFConfig(q_bias=1e-4) on gyro_bias_step: does a faster-wandering bias help the filter follow the step? What does it cost on the nominal drive? → Much better: RMSE during 16.2 → 3.5 m and the bias reaches 0.024. It costs a little on the nominal drive: 0.275 → 0.318 m.
Run plot_m4.py --seed 3: are the numbers similar? Which fault varies most between seeds? → Similar: jump 9.5 vs 10.1 m, drift 7.5 vs 7.7, wheel 16.5 vs 16.7, gyro 16.2 vs 16.1. The dropout varies most relative to its size: 0.53 vs 0.23 m.

Done-checklist

[x] python -m pytest -q passes (44 tests), run twice (verified 2026-12-18: 44 passed / 44 passed)
[x] python scripts/plot_m4.py runs and I can explain all six panels (verified 2026-12-18: ✅ runs, writes docs/m4_faults.png — explaining is yours)
[x] Committed and tagged m04-faults (verified 2026-12-18: tag → b3fc294)