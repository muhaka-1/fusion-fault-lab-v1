"""M14: the bench's own parts, without any C process. The bench measures the target, so it must be
right itself: a bench that cannot fail proves nothing. The full drive against the real processes
is in tests/test_system.py."""
import json

import pytest

from fusionlab import canbus as cb
from fusionlab.bench import (EXPECT, IMPLAUSIBLE_KPH, STANDARD, Check, InputBoard, Record, Script, Step,
                             ecu_values, evaluate, hold_violations, parse, protect, reaction_ms,
                             report_md, speed_errors, write_report)
from fusionlab.sim import SimConfig, simulate


# ---- the ECU ---------------------------------------------------------------------------------
def test_ecu_speed_is_the_vehicle_speed_and_rpm_is_plausible():
    assert ecu_values(0.0) == (0.0, 800.0)                       # standing still: idle
    kph, rpm = ecu_values(12.0)
    assert kph == pytest.approx(43.2) and 800 < rpm < 3000
    assert all(ecu_values(v)[1] <= 8000 for v in range(0, 80))  # never above the core's range (R6)


# ---- the input board -------------------------------------------------------------------------
@pytest.mark.parametrize("seed", range(6))
def test_bounce_reads_the_old_level_once_then_settles(seed):
    b = InputBoard(bounce_ms=15, seed=seed)
    b.set("dip", True, 0.0)
    first_two = [bool(b.sample(t) & cb.IN_DIP_SWITCH) for t in (0.0, 0.01)]
    assert sorted(first_two) == [False, True]                    # one sample chatters back
    assert all(b.sample(t) & cb.IN_DIP_SWITCH for t in (0.02, 0.03, 0.04, 0.5))


def test_without_bounce_the_edge_is_clean():
    b = InputBoard(bounce_ms=0)
    b.set("left", True, 0.0)
    assert b.sample(0.0) == cb.IN_STALK_LEFT


def test_a_button_press_is_released_after_the_hold_time():
    b = InputBoard(bounce_ms=0)
    b.press("hazard", 1.0, 0.15)
    assert b.sample(1.05) & cb.IN_HAZARD_BTN
    assert not b.sample(1.16) & cb.IN_HAZARD_BTN


# ---- CAN fault injection ---------------------------------------------------------------------
def _two_frames(mode):
    tx, rx = cb.E2ETx(), cb.E2ERx()
    first = protect(tx, cb.ENGINE, cb.enc_engine(1500, 50, False, True))
    rx.check(cb.ENGINE, first)
    second = protect(tx, cb.ENGINE, cb.enc_engine(1500, 50, False, True), mode)
    return second, (None if second is None else rx.check(cb.ENGINE, second))


def test_a_healthy_frame_is_ok():
    assert _two_frames("ok")[1] == "OK"


def test_drop_sends_nothing():
    assert _two_frames("drop")[0] is None


def test_a_corrupted_frame_fails_the_crc():
    assert _two_frames("corrupt")[1] == "BAD_CRC"


def test_a_frozen_counter_is_seen_as_repeated_from_the_second_frame():
    """The sender hangs after the first frozen frame, which still carries a new counter. So the
    receiver can only tell from the second one: freezing costs one frame period more to detect."""
    tx, rx = cb.E2ETx(), cb.E2ERx()
    frame = lambda mode: protect(tx, cb.ENGINE, cb.enc_engine(1500, 50, False, True), mode)
    rx.check(cb.ENGINE, frame("ok"))
    assert rx.check(cb.ENGINE, frame("freeze")) == "OK"
    assert rx.check(cb.ENGINE, frame("freeze")) == "REPEATED"
    assert rx.check(cb.ENGINE, frame("freeze")) == "REPEATED"


def test_the_implausible_ecu_frame_carries_a_speed_above_the_range():
    d = cb.dec_engine(cb.enc_engine(2000, IMPLAUSIBLE_KPH, False, True))
    assert d["speed_kph"] == pytest.approx(IMPLAUSIBLE_KPH) and d["speed_kph"] > 300


# ---- the script --------------------------------------------------------------------------------
def test_every_command_of_the_standard_drive_is_valid():
    for s in STANDARD.steps:
        parse(s.do)


@pytest.mark.parametrize("cmd", ["stalk up", "ecu broken", "hazard now", "fly"])
def test_bad_commands_are_refused(cmd):
    with pytest.raises(ValueError):
        parse(cmd)


def test_the_standard_drive_is_consistent():
    ts = [s.t for s in STANDARD.steps]
    assert ts == sorted(ts) and ts[-1] < STANDARD.duration
    for s in STANDARD.steps:
        assert s.expect is None or (s.expect in EXPECT and s.within_ms > 0 and s.rule)
    assert all(h.expect in EXPECT and h.t0 < h.t1 for h in STANDARD.holds)


# ---- measuring ---------------------------------------------------------------------------------
A_OFF = {"speed_kph": 50.0, "rpm": 1500, "left": False, "right": False, "dip": False, "main": False,
         "check_engine": False, "ecu_fault": False, "pos_amber": False, "pos_red": False,
         "input_fault": False, "hazard": False}
B_OK = {"heading_deg": 90.0, "pos_text": "OK", "pos_std_m": 0.5}


def _snaps(lit_from: float, until: float = 1.0):
    """CLUSTER frames every 50 ms; the dipped-beam lamp is on from `lit_from`."""
    ts = [k * 0.05 for k in range(int(round(until / 0.05)) + 1)]
    return [(t, {**A_OFF, "dip": t >= lit_from - 1e-9}, B_OK) for t in ts]


def test_reaction_time_is_action_to_first_frame_showing_it():
    assert reaction_ms(_snaps(0.15), 0.10, "dip_lit") == pytest.approx(50.0)
    assert reaction_ms(_snaps(5.0), 0.10, "dip_lit") is None   # never shown: no number, a FAIL


def test_a_hold_counts_every_frame_that_breaks_it():
    snaps = _snaps(0.0)
    snaps[8] = (snaps[8][0], {**A_OFF, "dip": False}, B_OK)     # one frame drops out
    assert hold_violations(snaps, 0.0, 1.0, "dip_lit") == (1, 21)


def test_speed_is_only_compared_while_the_ecu_is_healthy():
    snaps = [(t / 10, {**A_OFF, "speed_kph": 10.0}, B_OK) for t in range(30)]
    errs = speed_errors(snaps, [(0.0, "ok"), (1.0, "drop"), (2.0, "ok")], lambda t: 10 / 3.6, quiet_s=0.5)
    # counted: 0.5-0.9 s and 2.5-2.9 s. Left out: the first 0.5 s after every change of ECU mode
    # (start-up included) and the whole drop.
    assert len(errs) == 5 + 5 and max(errs) == pytest.approx(0.0, abs=1e-9)


def test_the_bench_fails_when_the_cluster_says_nothing():
    """With no frames from the target every reaction check must FAIL, not pass by default."""
    data = simulate(SimConfig(duration=5.0))
    sc = Script("tiny", 5.0, (Step(1.0, "dip on", "dip_lit", 120, "R1"),))
    rec = Record(actions=[(1.0, "dip on")], ecu_modes=[(0.0, "ok")])
    checks = evaluate(sc, rec, data)
    assert checks and not any(c.passed for c in checks)
    assert checks[0].measured == "never"


def test_report_is_written_as_markdown_and_json(tmp_path):
    checks = [Check("a", "R1", "<= 1 ms", "0 ms", True), Check("b", "R2", "<= 1 ms", "never", False)]
    write_report(tmp_path / "r.md", STANDARD, checks, seed=1, bounce_ms=15)
    md = (tmp_path / "r.md").read_text()
    assert "1 of 2 checks passed" in md and "| b | R2 |" in md and "**FAIL**" in md
    j = json.loads((tmp_path / "r.json").read_text())
    assert j["passed"] == 1 and j["total"] == 2 and j["checks"][1]["measured"] == "never"
    assert report_md(STANDARD, checks, 1, 15).startswith("# Bench report")
