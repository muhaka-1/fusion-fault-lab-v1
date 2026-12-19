M10 · Cluster core: ECU and nav supervision

My plan (write before reading on_engine):

Check every ECU and nav frame (E2E, range, rate), time them out, recover only after 3 good frames, and never show a stale value.

What I learned:

"Never stale" means a timeout must not be refreshed by frames I don't trust.
Every check has a twin: range catches impossible values, rate catches impossible changes.

Explain it (answer out loud, then write one line each):

R13 says "never stale". Why is -- safer than showing the last good speed for a few seconds? 
The last speed looks normal, so the driver can't tell it's old: the car could be braking hard while the gauge shows 80. -- is honest.
Why does a rejected frame not refresh ecu_last_ms? What would happen with a corrupt stream if it did? 
The ECU would look alive forever with no valid data and never time out. In the demo a corrupt second gave 25 CRC rejections and one timeout, so the fault was shown.

What does the alive counter catch that the CRC can't, in the ECU case? Describe the real fault. 
The ECU software hangs while its CAN controller keeps resending the last frame: valid CRC, frozen values. The counter repeats, so it times out and shows --.

Why both a range check and a rate check? 
Give a value each one catches that the other misses. Range: a steady 400 km/h (a constant value passes the rate check once re-anchored). Rate: a jump from 50 to 120 km/h in one 20 ms frame (in range, but physically impossible).

Why is the rate limit multiplied by last_delta (the number of frames since the last good one)? 
If frames were lost, more time has passed, so a bigger change is possible: 10 km/h per 20 ms frame that actually elapsed.
After a rate rejection the core re-anchors. 

Why does a real jump (150 km/h that stays) get accepted one frame later, while a single spike never shows? 
After a rejection the next frame becomes the new reference. A real 150 comes again and is accepted 20 ms later; after a spike the next frame is the normal value, so the spike is never shown.

Why 3 good frames after a fault (R8) instead of the first good one? 
One good frame may be a fluke (intermittent wiring). Waiting for 3 avoids the gauge flickering between -- and a value.

Why the 500 ms start-up grace, and why is the ECU DATA lamp off while the first frames sync? 
The ECU boots after the cluster, and the first frame is INITIAL (unconfirmed). Without the grace every key-on would flash a false red fault (ecu_start_up_has_no_false_fault).
CHECK ENGINE only from a valid frame (R9). Why turn it off when the ECU is lost, instead of keeping the last state?
 With the ECU lost I don't know the MIL state, and keeping it would be a stale value. The red ECU DATA lamp already tells the driver something is wrong. (You could argue for keeping it on to be safe: that would be a design decision to write down.)

Nav: why is the heading hidden for UNAVAILABLE but shown for DEGRADED?
 DEGRADED is still usable with less confidence (amber). UNAVAILABLE means σ is too big for the heading to mean anything (red). ALIGNING hides it too, because it isn't known yet.
The nav timeout is 300 ms and the ECU timeout 100 ms. Why different? 
NAV_STATE comes every 100 ms and ENGINE every 20 ms; each timeout is a few missed frames of its own message (3 and 5).

Experiments (predict first, then run):

cluster_sim 0:- 1000:ecu=off 1080:ecu=ok 2000:-: an 80 ms gap. Does the gauge go to --? Then 120 ms. → 80 ms: no --, the 100 ms timeout isn't reached. 120 ms: -- and red ECU DATA at 1.10 s, values back at 1.20 s.

cluster_sim 0:- 1000:speed=60 1020:speed=70 1040:speed=80 1060:speed=95 2000:-: which steps pass the rate check? → The +10 steps (60, 70, 80) pass. 80 → 95 (+15 > 10 per frame) is rejected once (rate 1), then re-anchored and shown at 1.10 s.

cluster_sim 0:- 1000:mil=1 1500:ecu=corrupt 2000:ecu=ok 2500:-: what does CHECK ENGINE do, and when? → CHECK ENGINE on at 1.00 s, off at 1.60 s together with -- and red ECU DATA, on again at 2.10 s after 3 good frames. Stats: 25 CRC rejections, 1 sequence, 1 timeout.

cluster_sim 0:- 1000:nav=aligning 1500:nav=degraded 2000:nav=nominal 2500:-: lamp and heading each time? → ALIGNING → amber, heading --; DEGRADED → amber, heading shown; NOMINAL → lamp off. Each change shows at the same moment.
Set ECU_RECOVER_FRAMES to 1. Which test fails? Run the demo: what changes after each fault? Undo. → Only ecu_start_up_has_no_false_fault fails; in the demo the values come back with the very first good frame after each fault.
Remove the if (s == E2E_INITIAL) ... line in on_engine. Which tests fail, and why? Undo. → The same test fails. The first, not yet confirmed frame is shown at 0.05 s instead of waiting.

Done-checklist

[x] unit_tests says 49/49 in WSL (verified 2026-12-18: 49/49 (329 checks))
[x] CI is green (all 8 jobs, including Windows)
[x] Committed and tagged m10-cluster-supervision (verified 2026-12-18: tag → d332804)