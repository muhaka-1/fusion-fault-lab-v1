M13 · The nav node on the bus

My plan (write before reading nav_node.c):

Wrap the C filter in a node on the bus: align from GNSS, use the IMU frame count as the clock, handle lost frames, publish NAV_STATE, and test it end to end.

What I learned:

The node's clock is the IMU frame count, so it can run at any speed and still match Python.
After a long IMU loss the safest thing is to start again from alignment.

Explain it (answer out loud, then write one line each):

Why can't the filter start at once? What does alignment measure, and why "≥ 1 s and ≥ 5 m"? GNSS gives position but not direction, and the gyro gives turn rate but not absolute heading, so the heading is unknown. Alignment measures it from the chord between two fixes. Requiring at least 1 s and 5 m makes the chord long compared with the 1.5 m GNSS noise, so its direction means something.
Why correct the chord direction by the gyro turn since the chord's midpoint? For a smooth curve the chord points the way the car was heading at its midpoint. The car has kept turning since then, so adding the gyro turn from the midpoint gives the heading now.
Why does alignment start the position uncertainty at sigma_gnss, not at p0_pos? The filter starts at a GNSS fix, so the position is exactly as good as one fix (1.5 m), not the generic 5 m. A too-wide P would give a too-big first gain and a too-loose gate.
The node's clock is the IMU frame count, not the wall clock. Name two things this makes possible. Replay at any speed (--speed 4) gives the same result, and the node is deterministic, matching the Python reference step by step, independent of OS scheduling jitter.
How does the node notice lost IMU frames, and how does it account for them in the prediction? From the IMU alive counter: a step of k > 1 means k − 1 frames were lost, so it predicts with dt = k × 10 ms.
Why must it align again after an IMU loss, instead of predicting across the gap? Why is the 100 ms IMU timeout (10 frames) safe with a counter that wraps at 15? The counter wraps every 15 frames, so after a long gap it can't say how many frames were lost, and there was no gyro data for that time anyway; predicting across it would put the car in the wrong place. A timeout of 10 frames is below 15, so any shorter loss is still counted correctly.
Sensor frames: why is the first frame after a resync (INITIAL) used here, while the cluster core waits for 3 good ECU frames? Sensor frames go into the EKF, where every measurement is gated individually, and the IMU needs every step for integration. The core puts ECU values straight on the display without such checks, so it waits for 3 good frames.
What does NAV_STATE's gnss_rejecting flag say that DEGRADED alone doesn't? That GNSS is there but disagrees (fixes rejected in the last second), not just missing. DEGRADED alone could also be a timeout, like a tunnel.
Why does sensorplay send "no fix" GNSS frames in a dropout instead of sending nothing? A real receiver keeps reporting "no fix". It tells the node that the receiver is alive but has no fix, which is different from a dead receiver or a broken bus, and it keeps the GNSS counter running.
sensorplay --speed 4 works. What would break if the node used the wall clock for dt? At 4× speed the frames come every 2.5 ms. With wall-clock dt the filter would predict 2.5 ms per step instead of 10 ms, so the car would seem to move four times too slowly and the results would no longer match Python.
In the end-to-end jump test, three programs react. Which one decides what the driver sees? nav estimates and reports DEGRADED, cluster_core decides what to show (the amber lamp, R12), display_term only draws. The core decides.

Experiments (predict first, then run):

Four windows (nav, cluster_core, display_term, sensorplay --scenario gnss_jump). Watch the display between 50 and 56 s. What does POSITIONING show, and the heading? → POSITIONING turns amber with DEGRADED at about 50.2 s (within ~0.2 s), and the heading stays shown, because DEGRADED is still usable. Back to OK and the lamp off at about 58 s. The error during the jump stays at 0.11 m.
sensorplay --scenario gnss_dropout --plot: what happens to pos_std and the status during the 20 s tunnel? When does it go UNAVAILABLE, and why then? → It never goes UNAVAILABLE: DEGRADED from 40.9 s, and pos_std grows from 0.34 m to only 1.57 m by the end of the tunnel, far below the 5 m limit, because gyro and wheel dead-reckon well. NOMINAL again at 60.3 s.
sensorplay --scenario gyro_bias_step --speed 4: when does the recovery happen (recoveries in the output)? Compare with M6. → One recovery, at about 67.3 s (UNAVAILABLE for 0.4 s while P is inflated, then DEGRADED, NOMINAL at 69.5 s), the same time as M6 (67.2 s). The bias is learned as 0.0241; max error 31.9 m, 0.22 m at the end.
Start nav --no-gating, then play gnss_jump. What error do you see during the jump? → 13.0 m during the jump instead of 0.11 m, and the status stays DEGRADED (the monitor still sees it, but the filter uses the fixes).
sensorplay --imu-gap 30:31: what does nav -v print, and how long until NOMINAL again? → nav -v: t=29.99 status UNAVAILABLE (IMU lost), then t=31.00 status ALIGNING when the IMU returns, then t=32.00 status NOMINAL. NOMINAL again 1.0 s after the IMU is back.
Start sensorplay before nav, then nav 5 s later. Does nav still align? Why? → Yes: it aligned 1.2 s after starting and ended 0.23 m off. The node needs no history: the first IMU frame is just a resync (INITIAL), and alignment only needs the next two fixes that are 1 s and 5 m apart.

Done-checklist

[x] unit_tests says 68/68, and the system and parity tests pass in WSL (22) (verified 2026-12-18: 68/68 (406 checks); system + parity 22 passed)
[x] I ran the four-window setup and saw the jump rejected on the display
[x] I ran sensorplay --plot and can explain both panels (verified 2026-12-18: ✅ runs with nav on the bus: 1188 estimates, RMSE 0.28 m, NOMINAL 100 % — explaining is yours)
[x] CI is green
[x] Committed and tagged m13-nav-node (verified 2026-12-18: tag → e07b6a4)