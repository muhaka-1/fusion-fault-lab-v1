"""M16: the dashboard. The page is plain HTML/JS served by the backend, so these tests check the
contract between the page and the API: every endpoint the JavaScript calls exists, every element it
looks up is in the HTML, the data it draws has the fields it reads, and nothing is fetched from the
internet. The JavaScript itself is syntax-checked with node when node is installed."""
import json
import math
import pathlib
import re
import shutil
import subprocess
import threading
import time

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("httpx")
from fastapi.testclient import TestClient  # noqa: E402

from fusionlab.backend import RESULTS, WEB, create_app, load_benchmark, scenario_job  # noqa: E402

JS = (WEB / "app.js").read_text(encoding="utf-8")
HTML = (WEB / "index.html").read_text(encoding="utf-8")
CSS = (WEB / "style.css").read_text(encoding="utf-8")
TABS = ["bench", "live", "lab", "history", "benchmark"]


@pytest.fixture
def gate():
    return threading.Event()


@pytest.fixture
def client(gate):
    def fake_bench(p):
        gate.wait(5)
        return {"cluster_frames": 800, "nav_poses": 400, "actions": []}, []
    app = create_app(":memory:", tap=False, runners={"scenario": scenario_job, "bench": fake_bench})
    with TestClient(app) as c:
        yield c


def _wait(c, run_id, timeout=30.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        r = c.get(f"/api/runs/{run_id}").json()
        if r["status"] != "running":
            return r
        time.sleep(0.05)
    raise AssertionError("run did not finish")


def test_the_server_serves_the_page_and_its_files(client):
    r = client.get("/")
    assert r.status_code == 200 and r.headers["content-type"].startswith("text/html")
    for tab in TABS:
        assert f'data-tab="{tab}"' in r.text and f'id="tab-{tab}"' in r.text
    assert client.get("/static/app.js").headers["content-type"].split(";")[0] in ("text/javascript", "application/javascript")
    assert client.get("/static/style.css").headers["content-type"].startswith("text/css")
    assert client.get("/static/nope.js").status_code == 404
    assert "/" not in client.get("/openapi.json").json()["paths"]          # the page is not part of the API


def _api_paths_in_js():
    """Every /api/... path the page calls, with ${...} template parts turned into a placeholder."""
    found = set(re.findall(r'["`](/api/[^"`?]*)', JS))
    return {re.sub(r"\$\{[^}]*\}", "{x}", p) for p in found}


def test_every_endpoint_the_page_calls_exists(client):
    routes = [re.sub(r"\{[^}]*\}", "{x}", p) for p in client.get("/openapi.json").json()["paths"]]
    used = _api_paths_in_js()
    assert {"/api/health", "/api/bus", "/api/bench", "/api/benchmark", "/api/scenarios", "/api/runs/{x}"} <= used
    for p in used:
        assert p in routes, f"app.js calls {p}, which the backend does not have"


def test_every_element_the_script_looks_up_is_in_the_page():
    ids = set(re.findall(r'id="([^"]+)"', HTML)) | {"hist-chart", "hist-metrics", "cross", "hit"}   # made by the script
    wanted = set(re.findall(r'\$\("#([\w-]+)', JS))
    missing = wanted - ids
    assert not missing, f"app.js looks up elements that do not exist: {sorted(missing)}"


def test_the_page_needs_nothing_from_the_internet():
    for name, text in (("index.html", HTML), ("app.js", JS), ("style.css", CSS)):
        assert not re.search(r"""(src|href|url|fetch)\s*[=(]\s*["'`]?https?://""", text), f"{name} loads something from the internet"
        assert "cdn" not in text.lower(), name


def test_the_page_escapes_what_it_shows():
    # error texts, run errors and scenario names come from the server; they go through esc() or textContent
    assert "const esc = " in JS
    assert "innerHTML = e.message" not in JS and "${r.error}" not in JS


def test_a_scenario_run_has_every_field_the_chart_reads(client):
    rid = client.post("/api/runs/scenario", json={"scenario": "gnss_jump", "mode": "gating", "seed": 1}).json()["id"]
    r = _wait(client, rid)
    series = r["summary"]["series"]
    for key in ("t", "err", "std", "status", "faults"):
        assert key in series, key
    n = len(series["t"])
    assert n > 100 and len(series["err"]) == len(series["std"]) == len(series["status"]) == n
    assert set(series["status"]) <= {"NOMINAL", "DEGRADED", "UNAVAILABLE", "ALIGNING"}
    assert series["faults"] == [{"kind": "gnss_jump", "t0": 50.0, "t1": 56.0}]
    for key in ("rmse_m", "max_err_m", "within_2sigma", "rmse_during_gnss_jump_m", "detect_delay_gnss_jump_s"):
        assert key in r["summary"], key
    assert "series" not in client.get("/api/runs").json()[0]["summary"]    # the list stays small (M15)


def test_bench_state_lets_a_reloaded_page_find_a_running_drive(client, gate):
    s = client.get("/api/bench").json()
    assert s["running"] is False and s["id"] is None and s["duration_s"] == 40.0
    rid = client.post("/api/runs/bench", json={"seed": 1}).json()["id"]
    s = client.get("/api/bench").json()
    assert s["running"] is True and s["id"] == rid and 0 <= s["elapsed_s"] < 5
    gate.set()
    _wait(client, rid)
    assert client.get("/api/bench").json()["running"] is False


@pytest.mark.skipif(not RESULTS.exists(), reason="docs/results.json not written yet")
def test_the_benchmark_endpoint_gives_the_m6_table(client):
    b = client.get("/api/benchmark").json()
    assert b["available"] is True and b["seeds"] == 10
    assert len(b["rows"]) == 18                                             # 6 scenarios x 3 modes
    assert {r["mode"] for r in b["rows"]} == {"off", "gating", "gating+recovery"}
    row = next(r for r in b["rows"] if r["scenario"] == "gnss_jump" and r["mode"] == "gating")
    # the same number as the README table and docs/results.md
    assert round(row["rmse_during_gnss_jump_m"], 2) == 0.28
    text = json.dumps(b)
    assert "NaN" not in text and "Infinity" not in text


def test_a_missing_benchmark_is_not_an_error(tmp_path):
    b = load_benchmark(tmp_path / "results.json")
    assert b["available"] is False and b["rows"] == [] and "fusionlab.benchmark" in b["hint"]


def test_benchmark_nan_becomes_null(tmp_path):
    p = tmp_path / "results.json"
    p.write_text('{"nominal|off": {"rmse_m": 0.4, "mean_wheel_nis": NaN}}', encoding="utf-8")
    (tmp_path / "results.md").write_text("Mean over 3 seeds. Position error ...\n", encoding="utf-8")
    b = load_benchmark(p)
    assert b["seeds"] == 3 and b["rows"] == [{"scenario": "nominal", "mode": "off", "rmse_m": 0.4, "mean_wheel_nis": None}]
    assert not any(isinstance(v, float) and math.isnan(v) for v in b["rows"][0].values())


@pytest.mark.skipif(shutil.which("node") is None, reason="node is not installed")
def test_the_javascript_parses():
    r = subprocess.run(["node", "--check", str(WEB / "app.js")], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_the_web_files_ship_with_the_package():
    toml = (pathlib.Path(__file__).resolve().parents[1] / "pyproject.toml").read_text(encoding="utf-8")
    assert re.search(r'fusionlab\s*=\s*\[\s*"web/\*"\s*\]', toml), "add web/* to [tool.setuptools.package-data]"
