## M1 · Simulator

**Why fix the seed?**
So I get the same noise every run. Then a test can check exact numbers, and if a result changes I know it was my code and not luck. It also lets me run two filters on exactly the same data, which is what makes the C vs Python parity test in M12 possible.

**Why is the IMU faster than GNSS?**
They do different jobs. The IMU is cheap to read and measures how the car moves (turn rate, acceleration), so it can follow the car at 100 Hz between fixes. GNSS needs a lot of signal processing and gives maybe 1–10 fixes a second.

- IMU: fast and smooth, but relative, so its errors add up.
- GNSS: slow and noisy, but absolute, so it never drifts.

The IMU predicts, GNSS corrects.

**What does 0.004 rad/s of gyro bias do over a minute?**
The heading error grows linearly: 0.004 × 60 = 0.24 rad, about 14°. The position error grows with time squared, because a wrong heading makes the car slide sideways faster and faster. On the gyro alone at 12 m/s that's roughly ½ · v · b · t² = ½ · 12 · 0.004 · 60² ≈ 86 m after one minute.

**Why trapezoid for the truth and Euler in the filter?**
The truth has to be more accurate than the filter's model. If the same model made the data and filtered it, the filter would look better than it really is (the "inverse crime"). Euler is what a real-time filter does one step at a time, and its small error is covered by the process noise, like on a real car.

## M2 · EKF: predict and GNSS update

**What's in the state, and why heading but not acceleration?**
[x, y, heading, speed]: the position I want, plus what I need to predict it. Acceleration and yaw rate come from the IMU every step, so I use them as inputs instead of estimating them.

**What does F linearise?**
The motion model around the current estimate: how a small error in each state becomes an error one step later.

- Heading error → position error: −v sin ψ dt (x) and v cos ψ dt (y). Bigger at higher speed.
- Speed error → position error along the heading: cos ψ dt (x) and sin ψ dt (y).

**P, S and K in words, and why K shrinks**

- P: how unsure the filter is about each state, and how the errors are linked.
- S: how big the next GNSS surprise should be (P seen from the measurement, plus the GNSS noise R).
- K: how much of the surprise to believe. Big when P is big compared with R.

As fixes come in, P shrinks, so K shrinks. It never gets to zero, because Q adds uncertainty at every prediction. It settles where the two balance.

**Why the Joseph form?**
The short form (I − KH)P subtracts matrices, and with rounding that can give a P that isn't symmetric or positive any more (negative variances). The Joseph form only adds positive terms, so P stays valid. It's also correct for any K, not only the optimal one.

**What is NIS, and why should it average 2?**
NIS = yᵀ S⁻¹ y: the surprise squared, divided by the surprise the filter expected. If the filter is honest, that follows a chi-square distribution with as many degrees of freedom as the measurement has dimensions. A GNSS fix is 2-D, so the average is 2.

**With the bias, why is the filter worse than raw GNSS, and why NIS ≈ 25?**
The filter thinks the gyro has no bias, so its heading slowly turns away while P still says the heading is fine. K is small, so it trusts its own prediction and corrects too little. I get 7.3 m error against 2.1 m for raw GNSS. The surprises are much bigger than S expects, so NIS goes to about 25, and only 12 % of the errors are inside its own 2σ. The filter is overconfident.

**Inflating the gyro noise to 0.1 fixes the RMSE. What does it cost?**
The filter stops trusting its heading and just follows GNSS. It can't smooth GNSS noise any more, and worse, it can't tell a good fix from a bad one. The gate in M5 needs a tight S, so a filter that believes GNSS completely would follow a 40 m jump straight away. The real fix is to estimate the bias, which is M3.

### Experiments (seed 1)

| Run | RMSE | Heading RMSE | Within 2σ | Mean NIS |
|---|---|---|---|---|
| Default (bias 0.004) | 7.28 m | 4.3° | 12 % | 25 |
| `--bias 0.01` | 18.19 m | 10.6° | 8 % | 148 |
| `sigma_gnss=0.5`, bias 0.004 | 2.74 m | 2.9° | 3.9 % | 46 |
| No bias, correct `sigma_gnss` | 0.26 m | 0.57° | 100 % | 1.96 |
| No bias, `sigma_gnss=0.5` | 0.35 m | 1.42° | 62 % | 17.6 |

**`--bias 0.01`:** 2.5× more bias gave about 2.5× more error (18 m). NIS went to 148, roughly the square, because NIS is a squared quantity.

**`sigma_gnss=0.5`:** right number, wrong reason.

- With the bias, RMSE dropped from 7.3 to 2.7 m, because trusting GNSS more hides the bias a bit. But only 3.9 % is within 2σ and NIS is 46, so it's even more overconfident.
- Without the bias it made things worse: RMSE 0.26 → 0.35 m, heading error more than doubled, within 2σ fell from 100 % to 62 %.

What I take from it: lying to the filter about the noise breaks it. Tuning R to hide a model error is hiding the problem, not fixing it.

**Removing `P = 0.5 * (P + Pᵀ)`:** nothing visible. The position changed by at most 3e-13 m, and P was never more than 6e-17 from symmetric. I still keep it as cheap insurance: over hours at 100 Hz, or in C with a different order of operations, rounding can build up, P can stop being positive, and then I get negative variances, NaN or a wrong gate decision.
