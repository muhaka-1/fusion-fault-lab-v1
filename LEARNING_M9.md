M9 · Cluster core: inputs

My plan (write before reading cluster_core.c):

A core that decides every lamp from debounced inputs, gets its time from outside, and is tested with a fake bench and a timing-diagram tool.

What I learned:

Debouncing by counting samples turns contact bounce into a small delay instead of a flicker.
Logic that never reads the clock itself can be tested exactly, millisecond by millisecond.

Explain it (answer out loud, then write one line each):

Why debounce by counting samples instead of waiting a fixed time after the first change? 
Counting requires the new level to be held for 3 samples in a row; a fixed wait after the first change would accept a level that bounced back during the wait. It is also deterministic and easy to test.

Why does one agreeing sample reset the counter in debounce_step? What would bounce do without it? 
A sample that agrees with the current stable level resets the count, so new–old–new never adds up to 3. Without it, bounce samples would be summed over time and a chattering contact would eventually toggle the output.

Why does the hazard toggle on the rising edge of the debounced level, not on the level itself?
 The button is momentary. On the level it would toggle every tick while held; on the edge it toggles once per press.

Why is "left and right at once" treated as no indicator instead of picking one side?
 A real stalk can't do both, so it is a fault. Picking a side is a guess that could signal the wrong way to other drivers.

Why must the indicator start lit, and why restart the phase when the side changes? 
The driver (and other road users) must see the signal at once, not after up to 333 ms of "off". A new side starts its own cycle lit for the same reason.
90 blinks a minute gives a period of 667 ms. Where does blink_lit get its time from, and why is the core not allowed to read the clock itself? From now_ms, passed in by the caller. The core stays pure logic: tests can run fake time exactly, and the same code runs on Linux and QNX.
After an input fault (R10), why reset the debouncer and the hazard state instead of continuing? 
I don't know what happened while the inputs were lost, so the old state is stale. Starting clean is safer than trusting it.

Why does a corrupted INPUTS frame not refresh the timeout, even though a frame did arrive? 
A stream of corrupt frames would otherwise keep the board "alive" forever while no valid data arrives, and the fault would never be shown.
Why does core_tick restart its 50 ms grid after a stall instead of sending the missed frames?
 Missed frames would carry old states and come as a burst. The display needs the current state, not a replay.
The gauges show -- in M9. Which rule says so, and why not show 0? R13, never stale. There is no ECU data yet, and 0 km/h would be a believable wrong value (the car looks stopped).

Experiments (predict first, then run):

cluster_sim 0:- 200:L 3000:-: count the columns of one blink. Do you get 90 per minute? 
→ On 6–7 columns, off 6–7: a period of about 13.3 columns × 50 ms = 667 ms, so 90 per minute. The lamp lights one column (≤ 50 ms) after the stalk.
cluster_sim 0:- 200:~L 1000:- 1200:L 1220:- 1240:L 1260:- 2000:-: which presses light the indicator, and why does the 20 ms tap pattern never get through?
 → The bouncy press at 200 ms lights the indicator. The 20 ms taps never do: each is only 2 samples, and debounce needs 3 in a row.
cluster_sim 0:- 200:H 300:- 1000:H 1050:- 2000:-: is the second press (50 ms) long enough? 
Try 20 ms instead. → 50 ms is long enough (5 samples), so the hazards turn off at about 1.05 s. 20 ms is only 2 samples: missed, and the hazards stay on.
cluster_sim 0:- 200:D 600:DX 650:D 1500:-: why is there no INPUT FAULT for a 50 ms gap? How long must the gap be? 
→ No INPUT FAULT for 50 ms, because R10's timeout is 100 ms. With a 150 ms gap: INPUT FAULT, the dipped beam drops (debouncer reset) and comes back about 3 samples after the frames return. The gap must be over 100 ms.

Set DEBOUNCE_SAMPLES to 1 in cluster_core.h and rebuild. Which tests fail? 
Then run cluster_sim 0:- 200:~R 1500:-. Undo afterwards. → 4 tests fail (debounce_needs_three_stable_samples, debounce_ignores_bounce, debounce_bits_are_independent, indicator_starts_lit). In the ~R demo the lamp lights one column earlier; the bounce itself is invisible at 50 ms per column, but the tests see every 10 ms sample. (In M14 the bench sees it as a double toggle of the hazards.)
Change BLINK_ON_MS to 400. Which test catches it? → blink_90_per_minute_half_duty and left_indicator_blinks fail.

Done-checklist

[x] unit_tests says 36/36 in WSL (verified 2026-12-18: 36/36 (275 checks); cluster_sim runs)
[x] I can read the cluster_sim diagram and point to each rule R1-R5, R10 in it
[x] CI is green (the C jobs now also run cluster_sim)
[x] Committed and tagged m09-cluster-inputs (verified 2026-12-18: tag → 3c75b05)