## M2 · EKF: predict and GNSS update

**My plan (write before reading ekf.py):**

- Keep a 4-state estimate [x, y, ψ, v]. Every IMU step (100 Hz): move it forward with the gyro and accelerometer, and grow the uncertainty P.
- Every GNSS fix (5 Hz): compare the fix with the predicted position, correct the state in proportion to how much I trust each side, and shrink P.
- Measure against the truth: RMSE, heading error, and whether the filter's own σ is honest (NIS, within 2σ).

**What I learned / differences from the reference:**

- A Kalman filter is only as good as its model.
  - With no gyro bias it is excellent: 0.26 m, better than raw GNSS at 2.10 m.
  - With a small bias it didn't model (0.004 rad/s), it is worse than raw GNSS: 7.28 m.
  - It is also confidently wrong. It claims 0.08° heading σ while it is about 4° off, and the NIS (about 25 instead of 2) is what gives it away.
- Inflating noise to hide a model error buys accuracy now and pays for it later. The filter starts following every bad fix.
- The fix belongs in the model: estimate the bias as a state (M3).

**Explain it (answer out loud, then write one line each):**

- What is in the state, and why is heading in it but not acceleration?
  - The state is x, y (position, m), ψ (heading, rad) and v (speed, m/s).
  - Heading is in the state because it is needed to turn speed into position (`x += v·cos ψ·dt`) and it accumulates over time.
  - Acceleration is not, because it is measured directly every IMU step and used as an input (control) to the prediction, like the gyro rate. Putting a measured input into the state would add a state with nothing to estimate.
- What does the Jacobian F linearise, and which entries change with heading and speed?
  - F is the derivative of the motion model f(x) (the four prediction equations) with respect to the state, taken at the current estimate. The EKF uses it to carry P through a nonlinear model: `P = F P Fᵀ + G Q Gᵀ`.
  - The entries that depend on the state:
    - `F[0,2] = −v sin ψ dt` and `F[1,2] = v cos ψ dt`: how a heading error turns into a position error, growing with speed;
    - `F[0,3] = cos ψ dt` and `F[1,3] = sin ψ dt`: how a speed error turns into a position error, along the current heading.
  - The rest is identity.
- What do P, S and K mean in words? Why does K get smaller as the run goes on?
  - **P:** how uncertain the filter believes its state is (covariance, with the correlations between the states).
  - **S** = H P Hᵀ + R: how big it expects the next innovation (fix minus prediction) to be, combining its own position uncertainty and the GNSS noise.
  - **K** = P Hᵀ S⁻¹: how far to move each state per metre of innovation, i.e. how much to trust the fix versus its own prediction. It also moves heading and speed through the correlations in P.
  - K shrinks because every fix makes P smaller. The prediction gets more trustworthy compared with a 1.5 m fix, so each new fix moves it less.
  - Measured (no bias): K for position was 0.918 at the first fix (P was 7 m), 0.141 at 5 s and 0.020 at 120 s.
- Why the Joseph form instead of the shorter (I − KH)P?
  - (I − KH)P is only correct when K is exactly the optimal gain, and it subtracts two similar matrices. Rounding can make P slightly non-symmetric or even lose positive-definiteness, and then later updates go wrong.
  - Joseph `(I−KH)P(I−KH)ᵀ + KRKᵀ` is a sum of two positive semi-definite terms, so P stays symmetric and positive. It is also correct for any K, which matters once the gain is modified (gating, inflation, M5–M6).
  - Measured: with the optimal K both forms agree to 1e-13 over 120 s. With K scaled by 0.9, the short form gives a different (wrong) covariance: final σ 0.311 m against Joseph's 0.300 m.
- What is the NIS, and why should it average 2 for a GNSS fix?
  - NIS = yᵀ S⁻¹ y: the innovation, measured in units of the uncertainty the filter expected.
  - If the filter's model is right, y is zero-mean Gaussian with covariance S, so the NIS is chi-square distributed with as many degrees of freedom as the measurement has dimensions. A GNSS fix has 2 (x, y), and the mean of χ²(2) is 2.
  - Measured with no bias: mean NIS 1.957 and 100 % of errors within 2σ.
- With the bias, why is the filter *worse* than raw GNSS, and why does its NIS jump to ~25?
  - The filter believes the gyro: σ_gyro = 0.003 rad/s and no bias state. Its heading σ shrinks to 0.08°, so its gain for heading becomes tiny (|K_heading| 0.0001 at 120 s).
  - The true bias of 0.004 rad/s keeps turning the estimated heading. Each fix only nudges the heading back a little, so the error settles at about 4–5° (heading RMSE 4.3°). At driving speed that sends the predicted track several metres off: RMSE 7.28 m against 2.10 m for raw GNSS.
  - The NIS jumps because the fixes are consistently several metres away from a prediction that the filter believes is accurate to about 0.3 m. Several metres in units of S is a huge NIS: mean 25.1, and only 12 % of errors within 2σ.
  - The model is wrong and the filter is overconfident, and the NIS is the alarm.
- Inflating the gyro noise to 0.1 fixes the RMSE. What does that cost? (hint: what will the filter do when GNSS itself goes wrong in M5?)
  - With σ_gyro 0.1, the filter no longer trusts its heading: heading σ stays about 1° and the heading gain is about 29× larger. Fixes can pull the bias-induced drift back, so the RMSE goes from 7.28 m to 0.53 m and the NIS is 1.97.
  - **Cost 1, worse when nothing is wrong:** with no bias, RMSE 0.44 m against 0.26 m. It follows GNSS noise.
  - **Cost 2, worse when GNSS is wrong:** I added a 10 m GNSS jump for 6 s at 60 s (no bias, no gating yet).
    - Inflated: max error 6.69 m and heading error up to 5.69°. It bends its heading to chase the jump.
    - Honest: 5.58 m and 0.53° of heading error.
  - In M5, a filter that believes GNSS over its own prediction is the one a bad fix can drag away. And because its S is large, its NIS for that fix is small, so the gate can't tell the fault apart either.

**Experiments (predict first, then run):**

- `python -m fusionlab.run --bias 0.01`: RMSE and NIS? Why?
  → Seed 1, bias 0.01 rad/s: RMSE 18.19 m, max 26.13 m, heading RMSE 10.6°, within 2σ 8.4 %, mean NIS 148.1.
  → For comparison:

    | Bias [rad/s] | RMSE | mean NIS |
    |---|---|---|
    | 0 | 0.264 m | 1.96 |
    | 0.004 | 7.28 m | 25.1 |
    | 0.01 | 18.19 m | 148.1 |

  → The heading error settles where the GNSS pull balances the drift, so it grows with the bias (4.3° → 10.6°), and the position error grows with it. The NIS grows roughly with the square of the error, because it is a squared distance in units of S.
- `EKFConfig(sigma_gnss=0.5)` on the default drive: does telling the filter GNSS is better than it really is help or hurt? Look at `within_2sigma`.
  → The RMSE falls (7.28 → 2.74 m), but only because the filter now follows the fixes harder, which partly hides the bias. `within_2sigma` collapses from 12.2 % to 3.9 % and the mean NIS rises to 46.0.
  → Without the bias, the same lie makes it worse: RMSE 0.264 → 0.353 m, heading RMSE 0.57° → 1.42°, and within 2σ 100 % → 61.8 %.
  → It hurts. Telling the filter GNSS is better than it is makes it follow GNSS noise and claim an accuracy it doesn't have. A lower RMSE on one drive doesn't make the filter right.
- Comment out `self.P = 0.5 * (self.P + self.P.T)` in both places: does anything change? Why keep it?
  → Over this 120 s drive, nothing visible: the largest asymmetry |P − Pᵀ| is 5.6e-17, the state differs by at most 3.4e-13, and P stays positive definite (smallest eigenvalue 1.07e-6).
  → Keep it as cheap insurance. Rounding makes P drift away from symmetric a little every step. Over long runs and with more states (M3: 5 states, lock-out inflation ×25 in M6), that grows. A non-symmetric P gives a non-symmetric S, a NIS that isn't a proper χ², and solvers that assume symmetry giving wrong answers.
  → It is one line per step and makes P symmetric to the last bit.

**Done-checklist**

- [x] `python -m pytest -q` passes (14 tests), run twice  *(verified 2026-12-21: 14 passed / 14 passed)*
- [x] `python scripts/plot_m2.py` runs and I can explain all four panels  *(✅ runs, writes docs/m2_ekf.png. Panels:*
  - *a 10 s zoom of the track, where the biased estimate sits metres off the fixes;*
  - *position error on a log scale for no bias / bias / inflated noise;*
  - *heading error, where the biased filter settles at about 5°;*
  - *the filter's 1σ, growing on predict and dropping at each fix.*
- [x] Committed and tagged `m02-ekf-gnss`  *(tag on GitHub, verified earlier)*