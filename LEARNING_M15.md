## M15 · Backend and benchctl

**My plan (write before reading backend.py):**

-

**What I learned / differences from the reference:**

-

**Explain it (answer out loud, then write one line each):**

- Why does POST /api/runs/bench answer 202 with an id instead of waiting 41 s and returning the result?
- What would go wrong with two bench drives on one bus at the same time? How does the backend stop it,
  and why is the lock released in `finally`?
- A run raises an exception halfway. What does the client see, and why must the server not crash?
- Why are runs left `running` after a restart marked `failed` at start-up? What would the dashboard
  show otherwise?
- Stopping the backend mid-drive used to leave `nav` and `cluster_core` running. Why is that dangerous for
  the next drive, and how does `stop_all()` fix it? Why can't the job thread's `finally` do it alone?
- Why does `clean()` turn NaN into None? (Hint: what does strict JSON say about NaN, and which metric is
  NaN when there is no wheel?)
- Why does the list of runs leave out the time series, but `GET /api/runs/{id}` include it?
- The bus tap counts 50 BAD_CRC and 50 REPEATED for ENGINE during a bench drive. Where do the 50s come
  from? Why exactly one WRONG_SEQUENCE?
- Why does the bus tap decode only frames that passed the E2E check?
- Why does the backend listen on 127.0.0.1 by default? What changes with `--host 0.0.0.0`?
- `benchctl` uses only the standard library. Why is that useful? How do the tests run it without a network?
- 400 vs 404 vs 409 vs 422: which does the API answer when, and why do they differ?

**Experiments (predict first, then run):**

- Start the backend, run `benchctl scenario gnss_jump` three times with the same seed. Same numbers? Now
  with `--mode off`. Compare with `docs/results.md` (M6).
- `benchctl bench --no-wait` twice in a row. What does the second one say?
- Start a bench drive, then stop the backend with Ctrl+C in the middle. Start it again and run
  `benchctl runs`. What does the interrupted run say?
- Open http://127.0.0.1:8000/docs, try `POST /api/runs/bench` with `"bounce_ms": 500`. What comes back and
  who said no: your code or FastAPI?
- `benchctl bus --watch` during a bench drive: watch the counts for ENGINE and INPUTS grow at 13-23 s
  and 31-32 s.
- Open `data/fusionlab.db` with `sqlite3` and run `SELECT id, kind, status, passed, total FROM runs;`.

**Done-checklist**

- [ ] `pytest -q tests/test_store.py tests/test_backend.py tests/test_benchctl.py`: 23 passed
- [ ] system tests in WSL: 14 passed (includes the bench through the backend)
- [ ] backend + benchctl: one scenario and one bench run in the history, and I can explain `show`
- [ ] I answered the questions above without notes
- [ ] CI is green
- [ ] Committed and tagged `m15-backend`
