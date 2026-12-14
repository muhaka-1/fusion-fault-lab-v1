"""M15: benchctl, the command line for the backend. Only the standard library, so it runs anywhere.

    python -m fusionlab.benchctl health
    python -m fusionlab.benchctl scenarios
    python -m fusionlab.benchctl scenario gnss_jump [--mode gating] [--seed 3] [--no-wait]
    python -m fusionlab.benchctl bench [--no-spawn] [--bounce-ms 40] [--no-wait]
    python -m fusionlab.benchctl runs [--kind bench]
    python -m fusionlab.benchctl show 7
    python -m fusionlab.benchctl rm 7
    python -m fusionlab.benchctl bus [--watch]

The backend must be running (python -m fusionlab.backend). --url points somewhere else.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request


class ApiError(Exception):
    pass


class Api:
    """GET/POST/DELETE against the backend. `transport(method, path, body) -> (status, json)` can be
    swapped (the tests talk to the app directly, without a network)."""

    def __init__(self, url: str = "http://127.0.0.1:8000", transport=None):
        self.url = url.rstrip("/")
        self.transport = transport or self._http

    def _http(self, method: str, path: str, body: dict | None):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                raw = r.read()
                return r.status, (json.loads(raw) if raw else None)
        except urllib.error.HTTPError as e:
            raw = e.read()
            return e.code, (json.loads(raw) if raw else None)
        except (urllib.error.URLError, ConnectionError, TimeoutError) as e:
            raise ApiError(f"cannot reach the backend at {self.url} ({getattr(e, 'reason', e)}). "
                           "Start it with: python -m fusionlab.backend") from None

    def call(self, method: str, path: str, body: dict | None = None):
        status, data = self.transport(method, path, body)
        if status >= 400:
            detail = data.get("detail") if isinstance(data, dict) else data
            raise ApiError(f"{status}: {detail}")
        return data


# ---- printing ---------------------------------------------------------------------------------
def _when(ts) -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ts)) if ts else "-"


def _what(r: dict) -> str:
    p = r["params"]
    if r["kind"] == "scenario":
        return f"{p['scenario']} ({p['mode']}, seed {p['seed']})"
    return f"standard drive (seed {p['seed']}, bounce {p['bounce_ms']:g} ms{'' if p['spawn'] else ', no spawn'})"


def _result(r: dict) -> str:
    if r["status"] != "done":
        return r["status"] + (f": {r['error']}" if r.get("error") else "")
    if r["kind"] == "bench":
        return f"{r['passed']} of {r['total']} checks passed"
    s = r["summary"]
    return f"RMSE {s['rmse_m']:.2f} m, max {s['max_err_m']:.1f} m"


def fmt_runs(runs: list[dict]) -> str:
    if not runs:
        return "no runs yet"
    lines = [f"{'id':>4}  {'started':19s}  {'kind':8s}  {'what':42s}  result"]
    for r in runs:
        lines.append(f"{r['id']:>4}  {_when(r['created'])}  {r['kind']:8s}  {_what(r):42s}  {_result(r)}")
    return "\n".join(lines)


def fmt_run(r: dict) -> str:
    took = f", took {r['finished'] - r['created']:.1f} s" if r.get("finished") else ""
    lines = [f"run {r['id']}: {r['kind']} {_what(r)}", f"started {_when(r['created'])}{took}",
             f"result: {_result(r)}"]
    if r["kind"] == "bench" and r.get("checks"):
        w = max(len(c["name"]) for c in r["checks"])
        lines.append("")
        lines += [f"  {'PASS' if c['passed'] else 'FAIL'}  {c['name']:{w}s}  {c['measured']:>28s}  (limit {c['limit']})"
                  for c in r["checks"]]
    elif r["kind"] == "scenario" and r.get("summary"):
        s = r["summary"]
        keys = ["rmse_m", "max_err_m", "heading_rmse_deg", "within_2sigma", "mean_nis", "gnss_reject_rate",
                "nominal_share", "recoveries"] + sorted(k for k in s if k.startswith(("rmse_during", "detect_delay")))
        lines.append("")
        for k in keys:
            v = s.get(k)
            lines.append(f"  {k:32s} {'-' if v is None else (f'{v:.3f}' if isinstance(v, float) else v)}")
    return "\n".join(lines)


def fmt_bus(b: dict) -> str:
    if not b.get("running"):
        return "bus tap is off" + (f" ({b['error']})" if b.get("error") else "")
    if not b["messages"]:
        return "bus tap is on, but nothing has been heard yet (is anything running?)"
    lines = [f"{'message':10s} {'id':6s} {'age':>7s}  {'E2E':13s} value"]
    for name, m in b["messages"].items():
        bad = {k: v for k, v in m["counts"].items() if k not in ("OK", "INITIAL")}
        val = "" if m["value"] is None else ", ".join(f"{k}={v}" for k, v in list(m["value"].items())[:4])
        extra = f"   [{', '.join(f'{k} {v}' for k, v in bad.items())}]" if bad else ""
        lines.append(f"{name:10s} {m['id']:6s} {m['age_s']:6.2f}s  {m['e2e']:13s} {val}{extra}")
    return "\n".join(lines)


def wait_for(api: Api, run_id: int, poll: float = 0.5, out=sys.stdout) -> dict:
    """Poll until the run has finished, printing a dot per second."""
    t0 = time.monotonic()
    last_dot = 0
    while True:
        r = api.call("GET", f"/api/runs/{run_id}")
        if r["status"] != "running":
            print(file=out)
            return r
        if time.monotonic() - t0 >= last_dot + 1:
            last_dot += 1
            print(".", end="", flush=True, file=out)
        time.sleep(poll)


# ---- command line -----------------------------------------------------------------------------
def main(argv=None, api: Api | None = None, out=sys.stdout) -> int:
    ap = argparse.ArgumentParser(prog="python -m fusionlab.benchctl", description="Command line for the backend.")
    ap.add_argument("--url", default="http://127.0.0.1:8000")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("health")
    sub.add_parser("scenarios")
    s = sub.add_parser("scenario", help="run the Python filter on a scenario")
    s.add_argument("name")
    s.add_argument("--mode", default="gating+recovery")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--no-wait", action="store_true")
    b = sub.add_parser("bench", help="drive the bench against the C target (~40 s)")
    b.add_argument("--seed", type=int, default=1)
    b.add_argument("--bounce-ms", type=float, default=15.0)
    b.add_argument("--no-spawn", action="store_true", help="use the nav / cluster_core already running")
    b.add_argument("--no-wait", action="store_true")
    r = sub.add_parser("runs")
    r.add_argument("--kind", choices=["scenario", "bench"])
    r.add_argument("--limit", type=int, default=20)
    sh = sub.add_parser("show")
    sh.add_argument("id", type=int)
    rm = sub.add_parser("rm")
    rm.add_argument("id", type=int)
    bu = sub.add_parser("bus", help="what is on the bus right now")
    bu.add_argument("--watch", action="store_true", help="refresh every second (Ctrl+C to stop)")
    a = ap.parse_args(argv)
    api = api or Api(a.url)
    p = lambda *x: print(*x, file=out)
    try:
        if a.cmd == "health":
            h = api.call("GET", "/api/health")
            p(f"backend {h['version']}, history in {h['db']}")
            p(f"C target built: {'yes' if h['target_built'] else 'no (build it in WSL/Linux to run the bench)'}")
            p(f"bus tap: {'on' if h['bus_tap'] else 'off'}" + (f" ({h['bus_error']})" if h.get("bus_error") else ""))
        elif a.cmd == "scenarios":
            sc = api.call("GET", "/api/scenarios")
            for x in sc["scenarios"]:
                f = ", ".join(f"{q['kind']} {q['t0']:g}-{q['t1']:g} s" for q in x["faults"]) or "no faults"
                p(f"  {x['name']:16s} {f}")
            p("modes: " + ", ".join(sc["modes"]))
        elif a.cmd in ("scenario", "bench"):
            if a.cmd == "scenario":
                body = {"scenario": a.name, "mode": a.mode, "seed": a.seed}
            else:
                body = {"seed": a.seed, "bounce_ms": a.bounce_ms, "spawn": not a.no_spawn}
            run_id = api.call("POST", f"/api/runs/{a.cmd}", body)["id"]
            p(f"started run {run_id}")
            if a.no_wait:
                return 0
            res = wait_for(api, run_id, out=out)
            p(fmt_run(res))
            return 0 if res["status"] == "done" and (res["kind"] != "bench" or res["passed"] == res["total"]) else 1
        elif a.cmd == "runs":
            p(fmt_runs(api.call("GET", f"/api/runs?limit={a.limit}" + (f"&kind={a.kind}" if a.kind else ""))))
        elif a.cmd == "show":
            p(fmt_run(api.call("GET", f"/api/runs/{a.id}")))
        elif a.cmd == "rm":
            api.call("DELETE", f"/api/runs/{a.id}")
            p(f"deleted run {a.id}")
        elif a.cmd == "bus":
            while True:
                text = fmt_bus(api.call("GET", "/api/bus"))
                if not a.watch:
                    p(text)
                    break
                p("\033[2J\033[H" + text)
                time.sleep(1.0)
    except ApiError as e:
        print(f"benchctl: {e}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        p()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
