M16 · Dashboard

My plan (write before reading app.js):

Serve a static page from the same FastAPI backend. Build it with plain HTML/CSS/JS and no framework.
Give it one tab per job: Bench, Live, Scenario lab, History and Benchmark.
The page only calls /api/.... It draws what comes back and decides nothing.
Test the page against the API as a contract, so a renamed endpoint or element breaks a test, not the page.

What I learned / differences from the reference:

A dashboard is a second display, so the cluster's rules apply to it too. R13 means it must not show a stale value as if it were fresh.
A chart's scale can hide the story. With the y-axis set by the 2σ band, one recovery spike flattened the whole error line.
Test the page by reading it as text: every endpoint it calls and every element id it looks up must exist.

Explain it (answer out loud, then write one line each):

The dashboard is served by the same backend as the API. What would change if it were a separate server on another port? (Hint: what does a browser say about a page on :3000 calling :8000?)
A different port is a different origin. The browser would block the page's fetch to :8000 unless the backend sent CORS headers (Access-Control-Allow-Origin, via CORSMiddleware).
It would also mean two servers to start, absolute URLs in the page, and two versions that can drift apart. One server means one origin, one process and one version number.
Why does the page decide nothing about the car? What would go wrong if the dashboard computed "position DEGRADED" itself from NAV_STATE instead of drawing CLUSTER_B?
cluster_core is the only decider (R1–R13). If the page applied R12 itself, there would be two implementations that can disagree. For example, the core says NAV DATA LOST after 300 ms of silence (R11), while the page still shows the last NAV_STATE as DEGRADED.
The dashboard would then show something the driver never saw. The bench and the screen would no longer measure the same thing.
The cluster panel greys out when the last CLUSTER frame is older than 0.5 s. Which cluster rule does that copy, and why would a dashboard that kept showing the last speed be dangerous on a real bench?
It copies R13, "a value is never shown stale", in the spirit of R7, R10 and R11 (silence leads to a fault indication).
Suppose cluster_core crashes during a test and the dashboard keeps showing "35 km/h, position OK". The engineer believes the system is fine while nothing is being decided at all.
Why no framework and no CDN? Name one thing you gain and one thing you give up.
Gain: no build step and no npm. It works offline on a bench PC or the Pi, and three small files are easy to read and test.
Give up: components, state management and ready-made charts. I wrote the DOM updates and the SVG chart by hand, and with many more views innerHTML templates get hard to maintain.
test_every_endpoint_the_page_calls_exists reads app.js as text. What kind of mistake does it catch that no Python test of the API could? What can it not catch?
Catches: the page and the API drifting apart, such as a renamed or removed route, or a typo like /api/run/ in the JS. The API's own tests still pass in that case, because they test the routes, not who calls them.
Can't catch: wrong JSON fields being read, a wrong HTTP method, or logic errors in the drawing. Paths built in ways the regex doesn't recognise are also missed. Field names are covered by test_a_scenario_run_has_every_field_the_chart_reads; the rest needs a browser.
The Bench tab survives a page reload during a drive. Which endpoint makes that possible, and what did the page show after a reload before it existed?
GET /api/bench returns running, id and elapsed_s. resumeBench() calls it at start-up and follows the run.
Without it, a reloaded page showed an idle Start button while a drive was going. Pressing it gave 409, and the result appeared only in History.
Live polls /api/bus twice a second, and only while Live or Bench is open. Why not every 10 ms like the bus itself? Why stop polling on the other tabs?
A person can't read 100 updates a second. Each request costs an HTTP round-trip, JSON encoding and Python time under the GIL, on the same server that runs the bench.
The tap already keeps the latest value plus all counts, so nothing is lost between polls. On the other tabs the data would be fetched and thrown away, and that load would compete with a running drive.
In the scenario chart the y-axis follows the error, not the 2σ band. What did the chart look like before, and which M6 mechanism made the band jump to about 1800 m?
Before, the y-axis ran to 2000 m. On gnss_drift with gating+recovery the whole error line (max 37 m) was a flat stripe at the bottom.
The cause is the M6 lock-out recovery: P is set from DPD and position σ is inflated ×25, so 2σ spikes to about 1800 m for a moment. Now the axis follows the error and the band is clipped.
On gnss_drift with gating+recovery, the 2σ band shrinks back after the recovery while the error is still about 30 m, and the status turns NOMINAL. What does that say about the filter's honesty, and which number in the metrics table shows it?
The filter is overconfident. After the recovery it accepts the drifting GNSS again and believes it, so it claims a few metres of σ while it is 30 m off. It is wrong and thinks it is right, the worst case for a safety system.
The numbers that show it: share of time inside 2σ is 0.710, where an honest filter gives about 0.95. Also time NOMINAL is 0.638 while rmse_during_gnss_drift_m is 17.8 m, worse than with no fault handling at all (7.5 m).
Off, gating and gating+recovery always get the same three colors, in every tab. Why does color follow the mode and not the order the runs finished in? Why does every status also carry its name?
If colour followed finish order, blue could mean "off" in one chart and "gating" in the next. The reader would have to re-learn the legend every time and could mix up results. Fixed colours let you recognise a mode across the Lab, Benchmark and History.
Status carries its name because colour alone fails for colour-blind readers and in print. Green, amber and red also sit close to the mode colours, so the word decides.
esc() wraps everything the server sends before it goes into innerHTML. Give one value in this project that could break the page without it.
The error of a failed run is the exception text, which can contain < or quotes, for example TypeError: '<' not supported between instances….
Unescaped, it would break or inject into the History table. Scenario names and check names from the server go through the same path.
Why does the Benchmark tab scale each bar to its own row and not to one scale for the whole table?
The values span three orders of magnitude, from 0.28 m (gnss_jump, gating) to 209.85 m (gyro_bias_step, gating).
On one scale, every row except gyro_bias_step would be invisible slivers. The question per row is "which mode is best for this fault", so each row gets its own scale and the number is always printed next to the bar.

Experiments (predict first, then run):

Start the backend in WSL, open http://127.0.0.1:8000/, start a bench drive in the Bench tab and switch to Live at about 25 s. What does the Navigation card say, and which flags are on? → At 26.0 s the status is DEGRADED, σ 0.42 m, GNSS rejects 3, recoveries 0. Flags: gnss_alarm, gnss_rejecting. → The cluster shows the amber POS lamp and "position: DEGRADED", with the heading still shown (28.2°), as R12 says.
Reload the page in the middle of a drive. Does the progress bar come back? Now start a second drive from benchctl bench while the page is driving. What does each side say? → Yes. Reloaded at 7 s, after 1.5 s the bar was back: "run 6: 8 of ~41 s". → benchctl said 409: a bench drive is already running; wait for it to finish (exit 2). → The page said nothing and kept following run 6, which ended with 26 of 26.
Scenario lab, gyro_bias_step, all three modes. Which mode has the largest error, and when does the gating+recovery line drop? Compare with the M6 table in the Benchmark tab. → gating has the largest error by far: max 454 m at 120 s, still climbing at the end, with no recovery. The gate rejects the GNSS that could have fixed the bias. → off: max 24.9 m. → gating+recovery: the error peaks at 31.8 m at 67.4 s, then one recovery drops it below 5 m by 67.6 s. → RMSE during the fault with seed 1 is 16.25 / 211.99 / 7.57 m. The Benchmark tab (mean over 10 seeds) gives 16.13 / 209.85 / 7.77 m.
Stop the backend while Live is open. What does the page show? Start it again: does the page recover without a reload? → Within 5 s the header chip turned red: "backend not reachable". → The cluster and bus panels kept their last picture. The page skips failed polls, so they freeze instead of showing "no data". They had already gone stale here because the drive had ended. → After a restart the chips turned green again within 8 s, and Live showed "Bus tap is on, but nothing has been heard yet". It recovered without a reload.
Open the browser's developer tools (F12), Network tab. How many requests per second does Live make, and how big is one /api/bus answer? How big is GET /api/runs/{id} for a scenario? → In 10 s there were 20 × /api/bus (2 per second) and 2 × /api/health (every 5 s). → /api/bus is about 1.8 kB during a drive and 43 bytes with nothing on the bus. → GET /api/runs/1 (a scenario, with the series) is 35 kB, while the whole list of 5 runs is 4.5 kB. That is why the list leaves the series out (M15).
Change MAX_AGE in app.js to 5 s, reload, and kill cluster_core during a drive. What does the cluster panel show for the next 5 s, and why is that a lie? → With 0.5 s, the "no frame for 0.6 s" mark came 0.67 s after the kill. → With 5 s it came after 5.18 s. For those 5 s the panel showed the last picture undimmed, as if the cluster were alive, while nothing was deciding anything. → That breaks R13. It is the same lie the real cluster avoids with R7 and R11 (100 ms and 300 ms timeouts).
In History, tick the same scenario with two different seeds and compare. How much of the difference is the seed? → This is gnss_jump with gating, seeds 1 and 2. With the same filter, the seed alone changes:
RMSE: 0.285 → 0.398 m
max: 1.74 → 2.18 m
RMSE during the jump: 0.07 → 0.37 m → gnss_reject_rate (0.055 vs 0.053) and nominal_share (0.932 for both) barely move. → So a difference under about 0.5 m between two runs is noise. It is why M6 averages 10 seeds before it compares modes.

Done-checklist

[x] pytest -q tests/test_dashboard.py: 12 passed; the whole pytest -q passes (verified 2026-12-19: 161 passed here; in your WSL 21 passed + 1 skipped, the skip being the node check)
[x] system tests in WSL: 14 passed (verified 2026-12-19: 14 passed on Linux, part of the 161)
[x] I drove the bench from the Bench tab and watched the GNSS jump in Live (✅ works: run 6, 26 of 26, DEGRADED + flags at 26 s — doing it yourself is yours)
[x] CI is green, including the JavaScript check
[x] Committed and tagged m16-dashboard