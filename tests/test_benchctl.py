"""M15: benchctl, talking to the real app without a network."""
import io

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("httpx")
from fastapi.testclient import TestClient  # noqa: E402

from fusionlab.backend import create_app, scenario_job  # noqa: E402
from fusionlab.benchctl import Api, ApiError, fmt_bus, fmt_runs, main  # noqa: E402


@pytest.fixture
def api():
    def fake_bench(p):
        return {"cluster_frames": 1}, [{"name": "ecu drop -> ecu_fault_dashes", "rule": "R7", "limit": "<= 200 ms",
                                        "measured": "99 ms", "passed": True}]
    app = create_app(":memory:", tap=False, runners={"scenario": scenario_job, "bench": fake_bench})
    with TestClient(app) as c:
        def transport(method, path, body):
            r = c.request(method, path, json=body)
            return r.status_code, (r.json() if r.content else None)
        yield Api(transport=transport)


def run(api, *argv):
    out = io.StringIO()
    code = main(list(argv), api=api, out=out)
    return code, out.getvalue()


def test_scenario_waits_and_prints_the_metrics(api):
    code, out = run(api, "scenario", "gnss_jump", "--mode", "gating")
    assert code == 0 and "run 1: scenario gnss_jump (gating, seed 1)" in out and "rmse_m" in out


def test_bench_prints_every_check_and_exit_code_follows_the_result(api):
    code, out = run(api, "bench")
    assert code == 0 and "PASS  ecu drop -> ecu_fault_dashes" in out and "1 of 1 checks passed" in out


def test_runs_show_and_rm(api):
    run(api, "scenario", "nominal", "--no-wait")
    code, out = run(api, "runs")
    assert code == 0 and "nominal (gating+recovery, seed 1)" in out
    code, out = run(api, "rm", "999")
    assert code == 2                                                    # an error is an error


def test_errors_from_the_backend_are_readable():
    a = Api(transport=lambda m, p, b: (400, {"detail": "unknown scenario 'x'"}))
    with pytest.raises(ApiError, match="400: unknown scenario 'x'"):
        a.call("POST", "/api/runs/scenario", {"scenario": "x"})


def test_an_unreachable_backend_says_how_to_start_it():
    with pytest.raises(ApiError, match="python -m fusionlab.backend"):
        Api("http://127.0.0.1:9").call("GET", "/api/health")


def test_formatting_of_an_empty_history_and_the_bus():
    assert fmt_runs([]) == "no runs yet"
    assert fmt_bus({"running": False, "error": "no multicast", "messages": {}}) == "bus tap is off (no multicast)"
    b = {"running": True, "error": None, "messages": {"ENGINE": {
        "id": "0x200", "age_s": 0.01, "e2e": "OK", "value": {"rpm": 1500, "speed_kph": 50.0},
        "counts": {"OK": 99, "BAD_CRC": 2}}}}
    text = fmt_bus(b)
    assert "ENGINE" in text and "rpm=1500" in text and "BAD_CRC 2" in text
