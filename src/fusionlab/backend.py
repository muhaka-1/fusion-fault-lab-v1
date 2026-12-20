"""M15: the backend. A small web API in front of everything built so far.
M16: the dashboard. The same server serves a web page that uses only this API.

    python -m fusionlab.backend                      # http://127.0.0.1:8000, history in data/fusionlab.db
    python -m fusionlab.backend --no-tap             # without listening to the bus

    GET    /                           the dashboard (M16): Bench, Live, Scenario lab, History, Benchmark

    GET    /api/health                 version, database, is the C target built, is the bus tap on
    GET    /api/scenarios              the M4 scenarios and the M6 fault-handling modes
    POST   /api/runs/scenario          run the Python filter on a scenario        -> 202 {"id": ...}
    POST   /api/runs/bench             drive the M14 bench against the C target    -> 202 {"id": ...}
    GET    /api/runs?kind=&limit=      history, newest first
    GET    /api/runs/{id}              one run: parameters, summary, checks, time series
    DELETE /api/runs/{id}              forget a finished run
    GET    /api/bus                    the last frame of every message on the bus, decoded and E2E-checked
    GET    /api/bench                  is a bench drive running right now, and how far has it got (M16)
    GET    /api/benchmark              the M6 benchmark table (docs/results.json) as rows (M16)

Runs are jobs: the POST answers at once with an id, the work goes on in a background thread, and
the client polls GET /api/runs/{id} until the status is 'done' or 'failed'. Only one bench drive
at a time, because two benches on one bus would fight over the same frames.

The backend decides nothing about the car. It starts the same code the command line starts
(run.py, bench.py) and stores what comes back. The dashboard decides nothing either: it is a
static page (web/) that calls the API above, so everything it shows can also be had with benchctl.
"""
from __future__ import annotations

import argparse
import json
import pathlib
import re
import threading
import time
import traceback
from contextlib import asynccontextmanager
from dataclasses import asdict
from typing import Callable

from fastapi import FastAPI, HTTPException, Query, Response
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import __version__
from . import canbus as cb
from .bench import BUILD, STANDARD, run_bench, stop_all
from .benchmark import MODES
from .faults import SCENARIOS
from .run import metrics, run_scenario
from .store import Store, clean

VERSION = __version__
SERIES_EVERY = 20          # keep every 20th filter step (5 Hz) in the stored time series
WEB = pathlib.Path(__file__).parent / "web"                       # the dashboard: html, css, js
RESULTS = pathlib.Path(__file__).resolve().parents[2] / "docs" / "results.json"   # written by M6


def load_benchmark(path: pathlib.Path) -> dict:
    """The M6 benchmark table as rows: {"scenario", "mode", metric: value, ...}, in file order."""
    if not path.exists():
        return {"available": False, "seeds": None, "rows": [],
                "hint": "run python -m fusionlab.benchmark to write docs/results.json"}
    data = json.loads(path.read_text(encoding="utf-8"))
    rows = []
    for key, m in data.items():
        scenario, _, mode = key.partition("|")
        rows.append({"scenario": scenario, "mode": mode, **m})
    md = path.with_suffix(".md")
    found = re.search(r"Mean over (\d+) seeds", md.read_text(encoding="utf-8")) if md.exists() else None
    return {"available": True, "seeds": int(found.group(1)) if found else None, "rows": clean(rows)}


# ---- request bodies ---------------------------------------------------------------------------
class ScenarioRequest(BaseModel):
    scenario: str = "nominal"
    seed: int = Field(1, ge=0, le=1_000_000)
    mode: str = "gating+recovery"


class BenchRequest(BaseModel):
    seed: int = Field(1, ge=0, le=1_000_000)
    bounce_ms: float = Field(15.0, ge=0.0, le=100.0)
    spawn: bool = True             # start nav and cluster_core for the drive


# ---- the real work ----------------------------------------------------------------------------
def scenario_job(p: dict) -> tuple[dict, list | None]:
    """Python filter on one scenario (M4-M6). Returns the metrics and a thinned time series."""
    m = MODES[p["mode"]]
    res = run_scenario(p["scenario"], p["seed"], m["cfg"], gating=m["gating"])
    k = slice(None, None, SERIES_EVERY)
    series = {"t": res.t[k], "err": res.pos_err[k], "std": res.pos_std[k],
              "status": [str(s) for s in res.status[::SERIES_EVERY]],
              "faults": [{"kind": f.kind, "t0": f.t_start, "t1": f.t_end} for f in res.faults]}
    return {**metrics(res), "series": series}, None


def bench_job(p: dict, bus_port: int | None = None) -> tuple[dict, list]:
    """The M14 bench drive against the C target. Returns a summary and the PASS/FAIL checks."""
    checks, rec, _ = run_bench(STANDARD, p["seed"], p["bounce_ms"], spawn=p["spawn"], port=bus_port)
    summary = {"script": STANDARD.name, "duration_s": STANDARD.duration,
               "cluster_frames": len(rec.cluster), "nav_poses": len(rec.poses),
               "actions": [{"t": t, "do": c} for t, c in rec.actions]}
    return summary, [asdict(c) for c in checks]


# ---- listening to the bus ---------------------------------------------------------------------
class BusTap:
    """A background reader that keeps the last frame of every message id, decoded, with its E2E
    result, and counts the results per id. Read-only: it never sends anything."""

    def __init__(self, port: int | None = None):
        self.cfg = cb.BusConfig(port=port) if port else None
        self.lock = threading.Lock()
        self.last: dict[int, dict] = {}
        self.counts: dict[int, dict[str, int]] = {}
        self.rx: dict[int, cb.E2ERx] = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.error: str | None = None

    def start(self) -> None:
        try:
            self.bus = cb.Bus(self.cfg)
        except OSError as e:                     # no multicast here: the API still works
            self.error = f"bus tap off: {e}"
            return
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
            self.bus.close()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _loop(self) -> None:
        while not self._stop.is_set():
            r = self.bus.recv()
            if r is None:
                continue
            can_id, p = r
            rx = self.rx.setdefault(can_id, cb.E2ERx(max_delta=3))
            st = rx.check(can_id, p)
            value = None
            if st in ("OK", "OK_SOME_LOST", "INITIAL") and can_id in cb.DECODERS:
                value = cb.DECODERS[can_id](p)            # decode only frames that passed the check
            with self.lock:
                c = self.counts.setdefault(can_id, {})
                c[st] = c.get(st, 0) + 1
                entry = self.last.setdefault(can_id, {})
                entry.update(t=time.monotonic(), e2e=st)
                if value is not None:
                    entry["value"], entry["t_value"] = value, entry["t"]

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            msgs = {}
            for can_id, e in sorted(self.last.items()):
                msgs[cb.NAMES.get(can_id, f"0x{can_id:03x}")] = {
                    "id": f"0x{can_id:03x}", "age_s": round(now - e["t"], 3), "e2e": e["e2e"],
                    "value": e.get("value"),
                    "value_age_s": round(now - e["t_value"], 3) if "t_value" in e else None,
                    "counts": dict(self.counts.get(can_id, {}))}
        return {"running": self.running, "error": self.error, "messages": clean(msgs)}


# ---- the app ----------------------------------------------------------------------------------
Runner = Callable[[dict], tuple]


def create_app(db: str = "data/fusionlab.db", tap: bool = True, bus_port: int | None = None,
               runners: dict[str, Runner] | None = None,
               results: pathlib.Path | str | None = None) -> FastAPI:
    """Build the API. `runners` replaces the real jobs (tests use fast fakes); `results` points at
    another benchmark file (tests)."""
    results = pathlib.Path(results) if results else RESULTS
    store = Store(db)
    store.mark_stale()
    jobs = runners or {"scenario": scenario_job, "bench": lambda p: bench_job(p, bus_port)}
    bus = BusTap(bus_port)
    bench_lock = threading.Lock()                     # one bench drive at a time

    @asynccontextmanager
    async def lifespan(_app):
        if tap:
            bus.start()                               # start listening when the server starts ...
        yield
        bus.stop()                                    # ... and stop when it stops,
        stop_all()                                    # with any nav / cluster_core a cut-off drive left

    app = FastAPI(title="fusion-fault-lab backend", version=VERSION, lifespan=lifespan)
    app.state.store, app.state.bus = store, bus

    def launch(kind: str, params: dict, lock: threading.Lock | None = None) -> int:
        run_id = store.create_run(kind, params)

        def work():
            error = None
            try:
                summary, checks = jobs[kind](params)
            except Exception as e:                    # the run fails, the server goes on
                error = f"{type(e).__name__}: {e}"
                traceback.print_exc()
            finally:
                # free the bench BEFORE the result is visible: a client that sees 'done' or 'failed'
                # and starts the next drive at once must not get 409 (M17: this was the other way
                # round, and on a slow disk the gap was wide enough to hit)
                if lock is not None:
                    lock.release()
            if error is None:
                store.finish_run(run_id, summary, checks)
            else:
                store.fail_run(run_id, error)

        threading.Thread(target=work, daemon=True, name=f"{kind}-{run_id}").start()
        return run_id

    @app.get("/api/health")
    def health():
        return {"version": VERSION, "db": store.path,
                "target_built": all((BUILD / n).exists() for n in ("nav", "cluster_core")),
                "bus_tap": bus.running, "bus_error": bus.error}

    @app.get("/api/scenarios")
    def scenarios():
        return {"scenarios": [{"name": n, "faults": [{"kind": f.kind, "t0": f.t_start, "t1": f.t_end,
                                                      "magnitude": f.magnitude} for f in fl]}
                              for n, fl in SCENARIOS.items()],
                "modes": list(MODES), "bench_steps": len(STANDARD.steps)}

    @app.post("/api/runs/scenario", status_code=202)
    def start_scenario(req: ScenarioRequest):
        if req.scenario not in SCENARIOS:
            raise HTTPException(400, f"unknown scenario {req.scenario!r}; try one of {list(SCENARIOS)}")
        if req.mode not in MODES:
            raise HTTPException(400, f"unknown mode {req.mode!r}; try one of {list(MODES)}")
        return {"id": launch("scenario", req.model_dump())}

    @app.post("/api/runs/bench", status_code=202)
    def start_bench(req: BenchRequest):
        if not bench_lock.acquire(blocking=False):
            raise HTTPException(409, "a bench drive is already running; wait for it to finish")
        return {"id": launch("bench", req.model_dump(), bench_lock)}

    @app.get("/api/runs")
    def list_runs(kind: str | None = Query(None, pattern="^(scenario|bench)$"),
                  limit: int = Query(50, ge=1, le=500)):
        return store.list_runs(kind, limit)

    @app.get("/api/runs/{run_id}")
    def get_run(run_id: int):
        r = store.get_run(run_id)
        if r is None:
            raise HTTPException(404, f"no run {run_id}")
        return r

    @app.delete("/api/runs/{run_id}", status_code=204)
    def delete_run(run_id: int):
        r = store.get_run(run_id)
        if r is None:
            raise HTTPException(404, f"no run {run_id}")
        if r["status"] == "running":
            raise HTTPException(409, "the run is still going; delete it when it has finished")
        store.delete_run(run_id)
        return Response(status_code=204)

    @app.get("/api/bus")
    def bus_state():
        return bus.snapshot()

    @app.get("/api/bench")
    def bench_state():
        """The dashboard asks this after a reload, so it can pick up a drive that is already going."""
        ids = store.running("bench")
        if not ids:
            return {"running": False, "id": None, "elapsed_s": None, "duration_s": STANDARD.duration}
        r = store.get_run(ids[-1])
        return {"running": True, "id": r["id"], "elapsed_s": round(time.time() - r["created"], 1),
                "duration_s": STANDARD.duration}

    @app.get("/api/benchmark")
    def benchmark_table():
        return load_benchmark(results)

    # ---- the dashboard (M16): static files, no build step, no internet needed -------------------
    app.mount("/static", StaticFiles(directory=WEB), name="static")

    @app.get("/", include_in_schema=False)
    def dashboard():
        return FileResponse(WEB / "index.html")

    return app


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m fusionlab.backend", description=__doc__.split("\n\n")[0])
    ap.add_argument("--db", default="data/fusionlab.db", help="SQLite file for the run history")
    ap.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = only this computer can reach it")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--bus-port", type=int, default=None, help="bus port (default: CANBUS_PORT or 42424)")
    ap.add_argument("--no-tap", action="store_true", help="do not listen to the bus")
    a = ap.parse_args(argv)
    import uvicorn
    print(f"fusion-fault-lab backend {VERSION}: dashboard http://{a.host}:{a.port}/  "
          f"API docs http://{a.host}:{a.port}/docs  (history: {a.db})")
    uvicorn.run(create_app(a.db, tap=not a.no_tap, bus_port=a.bus_port), host=a.host, port=a.port, log_level="warning")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
