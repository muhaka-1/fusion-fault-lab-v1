"""M15: the backend API. Fast fakes stand in for the bench (the real bench drive against the C
target is in tests/test_system.py); the scenario runs are real (the Python filter, ~1 s)."""
import random
import threading
import time

import pytest

import fusionlab

pytest.importorskip("fastapi")
pytest.importorskip("httpx")
from fastapi.testclient import TestClient  # noqa: E402

from fusionlab import canbus as cb  # noqa: E402
from fusionlab.backend import create_app, scenario_job  # noqa: E402


def _wait(c, run_id, timeout=30.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        r = c.get(f"/api/runs/{run_id}").json()
        if r["status"] != "running":
            return r
        time.sleep(0.05)
    raise AssertionError("run did not finish")


CHECK = {"name": "dip on -> dip_lit", "rule": "R1", "limit": "<= 120 ms", "measured": "48 ms", "passed": True}


@pytest.fixture
def gate():
    return threading.Event()


@pytest.fixture
def client(gate):
    def fake_bench(p):
        gate.wait(5)                                       # holds the bench "running" until the test says go
        if p["seed"] == 13:
            raise RuntimeError("cluster_core crashed")
        return {"cluster_frames": 800}, [CHECK, {**CHECK, "name": "b", "passed": False}]
    app = create_app(":memory:", tap=False, runners={"scenario": scenario_job, "bench": fake_bench})
    with TestClient(app) as c:
        yield c


def test_health_and_scenarios(client):
    h = client.get("/api/health").json()
    assert h["version"] == fusionlab.__version__ and h["bus_tap"] is False
    sc = client.get("/api/scenarios").json()
    assert "gnss_jump" in [s["name"] for s in sc["scenarios"]] and sc["modes"] == ["off", "gating", "gating+recovery"]


def test_a_scenario_run_is_a_job_that_stores_metrics_and_series(client):
    r = client.post("/api/runs/scenario", json={"scenario": "gnss_jump", "mode": "gating+recovery", "seed": 1})
    assert r.status_code == 202
    run = _wait(client, r.json()["id"])
    assert run["status"] == "done" and run["kind"] == "scenario"
    s = run["summary"]
    assert s["max_during_gnss_jump_m"] < 2.0                    # the gate holds, as in M5
    assert len(s["series"]["t"]) == len(s["series"]["err"]) == len(s["series"]["status"]) > 500
    assert s["series"]["faults"] == [{"kind": "gnss_jump", "t0": 50.0, "t1": 56.0}]


def test_the_api_gives_the_same_numbers_as_the_command_line(client):
    from fusionlab.benchmark import MODES
    from fusionlab.run import metrics, run_scenario
    m = MODES["gating"]
    direct = metrics(run_scenario("gnss_jump", 2, m["cfg"], gating=m["gating"]))
    run = _wait(client, client.post("/api/runs/scenario", json={"scenario": "gnss_jump", "mode": "gating",
                                                                "seed": 2}).json()["id"])
    assert run["summary"]["rmse_m"] == pytest.approx(direct["rmse_m"], rel=1e-12)


@pytest.mark.parametrize("body", [{"scenario": "nope"}, {"scenario": "nominal", "mode": "fast"}])
def test_unknown_scenario_or_mode_is_refused(client, body):
    r = client.post("/api/runs/scenario", json=body)
    assert r.status_code == 400 and "try one of" in r.json()["detail"]


def test_bad_types_are_refused_before_anything_runs(client):
    assert client.post("/api/runs/bench", json={"bounce_ms": 500}).status_code == 422
    assert client.get("/api/runs").json() == []


def test_only_one_bench_at_a_time_and_a_running_run_cannot_be_deleted(client, gate):
    first = client.post("/api/runs/bench", json={"seed": 1})
    assert first.status_code == 202
    i = first.json()["id"]
    assert client.post("/api/runs/bench", json={"seed": 2}).status_code == 409
    assert client.delete(f"/api/runs/{i}").status_code == 409
    gate.set()
    run = _wait(client, i)
    assert (run["status"], run["passed"], run["total"]) == ("done", 1, 2)
    assert run["checks"][0]["name"] == CHECK["name"]
    assert client.post("/api/runs/bench", json={"seed": 3}).status_code == 202     # free again


def test_a_crashing_run_is_stored_as_failed_and_frees_the_bench(client, gate):
    gate.set()
    run = _wait(client, client.post("/api/runs/bench", json={"seed": 13}).json()["id"])
    assert run["status"] == "failed" and "cluster_core crashed" in run["error"]
    assert client.post("/api/runs/bench", json={"seed": 1}).status_code == 202


def test_history_list_filter_show_and_delete(client, gate):
    gate.set()
    a = _wait(client, client.post("/api/runs/scenario", json={"scenario": "nominal"}).json()["id"])
    b = _wait(client, client.post("/api/runs/bench", json={}).json()["id"])
    assert [r["id"] for r in client.get("/api/runs").json()] == [b["id"], a["id"]]
    assert [r["id"] for r in client.get("/api/runs?kind=bench").json()] == [b["id"]]
    assert client.get("/api/runs?kind=other").status_code == 422
    assert client.delete(f"/api/runs/{a['id']}").status_code == 204
    assert client.get(f"/api/runs/{a['id']}").status_code == 404
    assert client.delete(f"/api/runs/{a['id']}").status_code == 404


def _multicast_ok(port):
    try:
        b = cb.Bus(cb.BusConfig(port=port))
        b.close()
        return True
    except OSError:
        return False


def test_the_bus_tap_decodes_good_frames_and_counts_bad_ones():
    port = 47000 + random.randrange(2000)
    if not _multicast_ok(port):
        pytest.skip("UDP multicast on loopback not available here")
    with TestClient(create_app(":memory:", tap=True, bus_port=port)) as c:
        bus, tx = cb.Bus(cb.BusConfig(port=port)), cb.E2ETx()
        time.sleep(0.1)
        for k in range(6):
            p = cb.enc_engine(1800, 42.0, False, True)
            tx.protect(cb.ENGINE, p)
            if k == 3:
                p[4] ^= 1                                    # one frame damaged on the wire
            bus.send(cb.ENGINE, p)
            time.sleep(0.02)
        time.sleep(0.2)
        bus.close()
        m = c.get("/api/bus").json()["messages"]["ENGINE"]
    assert m["value"]["speed_kph"] == pytest.approx(42.0) and m["value"]["rpm"] == 1800
    assert m["counts"]["BAD_CRC"] == 1
    # The frame after the damaged one is fine, but its counter skipped one: OK_SOME_LOST, not OK.
    assert m["counts"]["OK_SOME_LOST"] == 1 and m["e2e"] == "OK"


def test_a_finished_drive_has_already_freed_the_bench(client, gate):
    """M17: the status may only say done/failed once the lock is free, so start-after-finish never 409s."""
    gate.set()
    for seed in (1, 13, 2, 13, 3):                     # 13 makes the fake bench crash
        r = client.post("/api/runs/bench", json={"seed": seed})
        assert r.status_code == 202, f"seed {seed}: {r.status_code} {r.text}"
        run = _wait(client, r.json()["id"])
        assert run["status"] == ("failed" if seed == 13 else "done")

