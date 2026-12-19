M15 · Backend and benchctl

My plan (write before reading backend.py):

Put a small FastAPI layer in front of what already exists: run.py for scenarios, bench.py for the bench drive. Store every run in SQLite. Add a read-only tap on the bus and a standard-library CLI (benchctl) that talks to the API.

What I learned:

Long work belongs in a job, not in a request. The POST returns an id and the client polls.
The server has to survive a run that fails, and it has to clean up processes it started even when it is stopped in the middle of a drive.
Strict JSON has no NaN, so every result passes through clean() before it is stored.

Explain it (answer out loud, then write one line each):

Why does POST /api/runs/bench answer 202 with an id instead of waiting 41 s and returning the result?
A 41 s request would hit client and proxy timeouts (benchctl uses 10 s). It would also block a worker and give the caller nothing to look at while it waits. 202 Accepted means "started". The id lets any client poll the run, and the run survives a client that disconnects.
What would go wrong with two bench drives on one bus at the same time? How does the backend stop it, and why is the lock released in finally?
Two benches would both send IMU, WHEEL, ENGINE and INPUTS frames on the same ids. The alive counters would interleave and the target would see WRONG_SEQUENCE and REPEATED faults that neither bench injected. Each bench would also read the other's reactions, so the checks would be meaningless.
bench_lock.acquire(blocking=False) makes the second POST fail with 409.
The lock is released in finally so it is also released when the drive raises an exception. Otherwise one failed run would block every later bench until the server restarted.
A run raises an exception halfway. What does the client see, and why must the server not crash?
work() catches it and calls fail_run, so the client polling GET /api/runs/{id} sees status: failed with error: "TypeName: message", and benchctl exits with code 1.
The server keeps going because it is shared: other runs, the history and the bus tap must not die because one job broke.
Why are runs left running after a restart marked failed at start-up? What would the dashboard show otherwise?
The thread that would have finished the run died with the old process, so nothing will ever update that row. Without mark_stale() the dashboard would show the run as "running" forever, with a spinner that never stops. It is marked failed with "server restarted during the run", which is the truth.
Stopping the backend mid-drive used to leave nav and cluster_core running. Why is that dangerous for the next drive, and how does stop_all() fix it? Why can't the job thread's finally do it alone?
The orphaned nav and cluster_core stay on the multicast bus. The next drive starts a second pair, so two navs publish NAV_STATE and two cores publish cluster frames, and the bench measures a mix of both.
bench.py records every process it starts in _LIVE, and the lifespan's shutdown calls stop_all(), which stops all of them.
The job thread is a daemon thread. When the server process exits, daemon threads are simply killed, so their finally never runs.
Why does clean() turn NaN into None? (Hint: what does strict JSON say about NaN, and which metric is NaN when there is no wheel?)
JSON (RFC 8259) has no NaN or Infinity. Python's json.dumps writes NaN, which browsers' JSON.parse and strict parsers reject.
mean_wheel_nis is NaN when there are no wheel updates. The same goes for rmse_after_* and max_nis_during_* when there is no sample. As null, these values mean "no value".
Why does the list of runs leave out the time series, but GET /api/runs/{id} include it?
The series is the large part of a run: about 600 points × several channels. A list of 50 runs would be megabytes for a table that only shows a summary line. The series is only needed when you open one run to plot it.
The bus tap counts 50 BAD_CRC and 50 REPEATED for ENGINE during a bench drive. Where do the 50s come from? Why exactly one WRONG_SEQUENCE?
ENGINE is sent at 50 Hz, and each fault lasts 1 s, so each produces 50 frames:
"ecu corrupt" (16–17 s) flips a bit after the CRC is computed: 50 BAD_CRC.
"ecu freeze" (19–20 s) keeps the alive counter: 50 REPEATED.
The single WRONG_SEQUENCE comes after the corruption. The corrupted frames still advanced the counter, so the first good frame jumps 51 mod 15 = 6 steps, which is more than max_delta 3. The receiver then re-syncs.
"ecu drop" sends nothing and does not advance the counter, so it leaves no count behind. The same is true of "inputs drop".
Why does the bus tap decode only frames that passed the E2E check?
A frame with a bad CRC or a stale counter carries values nobody can trust. Showing them would be the same "stale or corrupt value on the display" mistake that R6/R7 forbid in the cluster.
The tap still counts these frames and keeps the last good value with its own age (value_age_s).
Why does the backend listen on 127.0.0.1 by default? What changes with --host 0.0.0.0?
The API has no login and can start processes and delete history, so by default only this computer can reach it.
0.0.0.0 listens on every network interface. Anyone on the LAN who can reach the port can then start bench drives and delete runs. Use it only on a trusted network, or behind authentication.
benchctl uses only the standard library. Why is that useful? How do the tests run it without a network?
It runs on any Python with no venv and no pip. That matters here, because Git Bash's venv has no fastapi. It can also be copied to another machine.
Api takes a transport(method, path, body) function. The tests pass one that calls the FastAPI TestClient directly, so no socket is opened.
400 vs 404 vs 409 vs 422: which does the API answer when, and why do they differ?
422: FastAPI/pydantic rejects a body that breaks the schema (wrong type, bounce_ms > 100, limit > 500) before my code runs.
400: my code rejects a value that is well-formed but unknown (a scenario or mode name).
404: the run id doesn't exist.
409: the request is valid, but the server's current state doesn't allow it (a bench is already running, or you tried to delete a run that is still running). Retrying later can succeed.
The client reacts differently to each: fix the request, fix the name, stop looking, or wait.

Experiments (predict first, then run):

Start the backend, run benchctl scenario gnss_jump three times with the same seed. Same numbers? Now with --mode off. Compare with docs/results.md (M6). → The three runs are identical: RMSE 0.285 m, max 1.738 m, RMSE during the jump 0.070 m, detected after 0.000 s. The seed fixes all the noise. → With --mode off: RMSE 4.055 m, max 12.946 m, 9.468 m during the jump. → results.md gives 4.16 / 13.3 / 9.67 (off) and 0.41 / 2.3 / 0.28 (gated). These are means over 10 seeds, so they are close but not equal to seed 1.
benchctl bench --no-wait twice in a row. What does the second one say? → The first prints started run 5. The second prints benchctl: 409: a bench drive is already running; wait for it to finish and exits with code 2.
Start a bench drive, then stop the backend with Ctrl+C in the middle. Start it again and run benchctl runs. What does the interrupted run say? → During the drive there was 1 nav and 1 cluster_core; after Ctrl+C there were 0 of each, so stop_all() worked. After the restart, run 6 shows failed: server restarted during the run.
Open http://127.0.0.1:8000/docs, try POST /api/runs/bench with "bounce_ms": 500. What comes back and who said no: your code or FastAPI? → HTTP 422, less_than_equal, "Input should be less than or equal to 100", at ["body","bounce_ms"]. FastAPI/pydantic said no, from Field(le=100.0). My code never ran. → For comparison, an unknown scenario gets 400 from my code, and run 999 gets 404.
benchctl bus --watch during a bench drive: watch the counts for ENGINE and INPUTS grow at 13-23 s and 31-32 s. → ENGINE's counts grew to BAD_CRC 50, WRONG_SEQUENCE 1, REPEATED 50 and then stayed there. → The drop at 13 s and the "implausible" fault at 22 s added no counts. A drop sends nothing and keeps the counter; implausible frames pass E2E, and the cluster rejects them by value (R6). → INPUTS showed no bad counts at 31–32 s, for the same reason: a drop is silence, and the core sees it by timeout (R10), not by E2E. → The task text expects counts to grow at 31–32 s. They don't, because a drop is silence and leaves no E2E count.
Open data/fusionlab.db with sqlite3 and run SELECT id, kind, status, passed, total FROM runs;. → Run 1 is missing because I deleted it (204).
2|scenario|done||
3|scenario|done||
4|scenario|done||
5|bench|done|26|26
6|bench|failed||

→ passed/total are NULL for scenarios and for the failed bench.

Done-checklist

[x] pytest -q tests/test_store.py tests/test_backend.py tests/test_benchctl.py: 23 passed (verified 2026-12-19: 23 passed)
[x] system tests in WSL: 14 passed (includes the bench through the backend) (verified 2026-12-19: 14 passed on Linux)
[x] backend + benchctl: one scenario and one bench run in the history, and I can explain show (✅ history has scenarios 2–4 and bench 5 with 26 of 26 — explaining show is yours
[x] CI is green
[x] Committed and tagged m15-backend (verified 2026-12-19: tag on GitHub → 0d20231)