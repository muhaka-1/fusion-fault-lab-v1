"""M15: the run history in SQLite."""
import json
import math

import numpy as np

from fusionlab.store import Store, clean


def test_a_new_run_is_running_until_it_finishes(tmp_path):
    st = Store(tmp_path / "h.db")
    i = st.create_run("scenario", {"scenario": "nominal", "seed": 1})
    r = st.get_run(i)
    assert r["status"] == "running" and r["params"]["scenario"] == "nominal" and r["summary"] is None
    assert st.running("scenario") == [i]
    st.finish_run(i, {"rmse_m": 0.3})
    r = st.get_run(i)
    assert r["status"] == "done" and r["summary"]["rmse_m"] == 0.3 and r["finished"] >= r["created"]
    assert st.running("scenario") == []


def test_checks_are_stored_in_order_and_counted():
    st = Store(":memory:")
    i = st.create_run("bench", {"seed": 1})
    checks = [{"name": f"c{k}", "rule": "R1", "limit": "<= 1", "measured": "0", "passed": k != 1} for k in range(3)]
    st.finish_run(i, {"frames": 10}, checks)
    r = st.get_run(i)
    assert (r["passed"], r["total"]) == (2, 3)
    assert [c["name"] for c in r["checks"]] == ["c0", "c1", "c2"] and r["checks"][1]["passed"] is False


def test_a_failed_run_keeps_its_error():
    st = Store(":memory:")
    i = st.create_run("bench", {})
    st.fail_run(i, "FileNotFoundError: nav not built")
    r = st.get_run(i)
    assert r["status"] == "failed" and "nav not built" in r["error"]


def test_list_is_newest_first_filtered_and_without_the_series():
    st = Store(":memory:")
    a = st.create_run("scenario", {"n": 1})
    b = st.create_run("bench", {"n": 2})
    c = st.create_run("scenario", {"n": 3})
    st.finish_run(c, {"rmse_m": 1.0, "series": {"t": [0, 1, 2]}})
    assert [r["id"] for r in st.list_runs()] == [c, b, a]
    assert [r["id"] for r in st.list_runs("scenario")] == [c, a]
    assert "series" not in st.list_runs(limit=1)[0]["summary"]           # the list stays small
    assert st.get_run(c)["summary"]["series"]["t"] == [0, 1, 2]           # one run has it all


def test_delete_removes_the_run_and_its_checks():
    st = Store(":memory:")
    i = st.create_run("bench", {})
    st.finish_run(i, {}, [{"name": "x", "rule": "R", "limit": "l", "measured": "m", "passed": True}])
    assert st.delete_run(i) and st.get_run(i) is None
    assert st.db.execute("SELECT COUNT(*) FROM checks").fetchone()[0] == 0
    assert not st.delete_run(i)


def test_runs_cut_off_by_a_restart_are_marked_failed(tmp_path):
    st = Store(tmp_path / "h.db")
    i = st.create_run("bench", {})
    st.close()
    st2 = Store(tmp_path / "h.db")                                         # the history survives ...
    assert st2.mark_stale() == 1                                           # ... and the orphan is closed
    assert st2.get_run(i)["status"] == "failed"


def test_clean_makes_results_json_safe():
    out = clean({"a": float("nan"), "b": np.float64(1.5), "c": np.array([1.0, np.inf]), "d": (1, 2)})
    assert out == {"a": None, "b": 1.5, "c": [1.0, None], "d": [1, 2]}
    json.dumps(out, allow_nan=False)                                       # strict JSON accepts it
    assert not math.isnan(out["b"])
