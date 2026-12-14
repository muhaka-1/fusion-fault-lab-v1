"""M14: the bench. One program plays the whole car around the C target and measures it.

    python3 -m fusionlab.bench list                 the standard test drive, step by step
    python3 -m fusionlab.bench run --spawn          start nav + cluster_core, drive, report
    python3 -m fusionlab.bench run                  use the nav / cluster_core already running

The bench is everything that is not the target: the vehicle (the M1 simulator), its sensors
(IMU, wheel, GNSS, with the M4 faults), the engine ECU (speed and rpm from the vehicle) and the
input board (stalk and switches, with contact bounce). It sends their frames on the bus, injects
CAN faults (drop, corrupt, freeze the alive counter, implausible values), and listens to what the
target sends back: NAV_* from nav, CLUSTER_A/B from cluster_core.

From what crosses the bus it measures two things against requirements:
  * reaction time: from an action (a switch, an ECU fault) to the first CLUSTER frame showing it
  * accuracy: the speed needle against the vehicle, the nav position against the truth
The result is a table of checks, each PASS or FAIL, with the rule it comes from.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import random
import signal
import subprocess
import threading
import time
from dataclasses import asdict, dataclass, field

import numpy as np

from . import canbus as cb
from .faults import Fault, apply_faults
from .sim import SimConfig, simulate

ROOT = pathlib.Path(__file__).resolve().parents[2]
BUILD = ROOT / "target" / "build"


# ---- the engine ECU ---------------------------------------------------------------------------
GEARS = ((20.0, 110.0), (40.0, 60.0), (60.0, 42.0), (90.0, 32.0), (math.inf, 25.0))   # up to km/h, rpm per km/h
IMPLAUSIBLE_KPH = 400.0          # above the core's 300 km/h range limit (R6)


def ecu_values(v_mps: float) -> tuple[float, float]:
    """(speed km/h, rpm) that the ECU reports for a vehicle speed: a five-speed gearbox, idle 800."""
    kph = max(0.0, v_mps * 3.6)
    ratio = next(r for top, r in GEARS if kph <= top)
    return kph, max(800.0, kph * ratio)


# ---- the input board, with contact bounce -----------------------------------------------------
SWITCHES = {"left": cb.IN_STALK_LEFT, "right": cb.IN_STALK_RIGHT, "hazard": cb.IN_HAZARD_BTN,
            "dip": cb.IN_DIP_SWITCH, "main": cb.IN_MAIN_BEAM, "flash": cb.IN_FLASH}


class InputBoard:
    """Raw switch levels as the board samples them every 10 ms.

    A real contact chatters for 5-15 ms when it changes. Sampled every 10 ms that shows up as one
    or two samples that read the wrong level just after the change. The model: for `bounce_ms`
    after a change, the samples alternate between the new and the old level (starting with a
    random one), then settle on the new level. The core must debounce this (rule R1)."""

    def __init__(self, bounce_ms: float = 15.0, seed: int = 0):
        self.bounce_s = bounce_ms / 1000.0
        self.rng = random.Random(seed)
        self.level = {k: False for k in SWITCHES}
        self.prev = dict(self.level)
        self.changed = {k: -math.inf for k in SWITCHES}
        self.phase = {k: 0 for k in SWITCHES}
        self.samples = {k: 0 for k in SWITCHES}
        self.release: dict[str, float] = {}

    def set(self, name: str, on: bool, t: float) -> None:
        if self.level[name] == on:
            return
        self.prev[name], self.level[name], self.changed[name] = self.level[name], on, t
        self.phase[name], self.samples[name] = self.rng.randrange(2), 0

    def press(self, name: str, t: float, hold: float) -> None:
        """A momentary button (hazard, flash): pressed now, released `hold` seconds later."""
        self.set(name, True, t)
        self.release[name] = t + hold

    def sample(self, t: float) -> int:
        for name, t_rel in list(self.release.items()):
            if t >= t_rel:
                self.set(name, False, t_rel)
                del self.release[name]
        bits = 0
        for name, bit in SWITCHES.items():
            lv = self.level[name]
            if t - self.changed[name] < self.bounce_s:
                k = self.samples[name]
                self.samples[name] += 1
                lv = self.level[name] if (k + self.phase[name]) % 2 == 0 else self.prev[name]
            bits |= bit if lv else 0
        return bits


# ---- CAN fault injection ----------------------------------------------------------------------
CAN_MODES = ("ok", "drop", "corrupt", "freeze")


def protect(tx: cb.E2ETx, can_id: int, payload: bytearray, mode: str = "ok") -> bytearray | None:
    """Add CRC and alive counter, then break the frame the way `mode` says.
    drop: nothing is sent. corrupt: one bit flips on the wire, after the CRC was computed.
    freeze: the sender hangs and repeats its alive counter. Returns the frame, or None."""
    if mode == "drop":
        return None
    ctr = tx.counter
    tx.protect(can_id, payload)
    if mode == "freeze":
        tx.counter = ctr
    elif mode == "corrupt":
        payload[4] ^= 0x01
    elif mode != "ok":
        raise ValueError(f"unknown CAN fault mode: {mode}")
    return payload


# ---- the test drive ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Step:
    t: float                      # drive time [s]
    do: str                       # a command, see parse()
    expect: str | None = None     # what the cluster must show (a key of EXPECT) ...
    within_ms: float | None = None  # ... and how fast
    rule: str = ""                # where the requirement comes from


@dataclass(frozen=True)
class Hold:
    t0: float
    t1: float
    expect: str
    rule: str
    what: str


@dataclass(frozen=True)
class Script:
    name: str
    duration: float
    steps: tuple[Step, ...]
    holds: tuple[Hold, ...] = ()
    sensor_faults: tuple[Fault, ...] = ()
    jump: tuple[float, float] | None = None      # GNSS jump window: the estimate must not follow it
    settle: tuple[tuple[float, float], ...] = ()  # windows left out of the nav accuracy check


def _ok(v):                       # value present (not "--")
    return v is not None


EXPECT = {
    "left_lit": lambda a, b: a["left"],
    "hazard_on": lambda a, b: a["hazard"],
    "hazard_off": lambda a, b: not a["hazard"],
    "dip_lit": lambda a, b: a["dip"],
    "check_engine": lambda a, b: a["check_engine"],
    "check_engine_off": lambda a, b: not a["check_engine"],
    "ecu_fault_dashes": lambda a, b: a["ecu_fault"] and not _ok(a["speed_kph"]) and not _ok(a["rpm"]),
    "ecu_values_back": lambda a, b: not a["ecu_fault"] and _ok(a["speed_kph"]) and _ok(a["rpm"]),
    "input_fault": lambda a, b: a["input_fault"] and not a["dip"],
    "inputs_back": lambda a, b: not a["input_fault"] and a["dip"],
    "pos_amber": lambda a, b: a["pos_amber"],
    "pos_red": lambda a, b: a["pos_red"] and not _ok(b["heading_deg"]),
    "pos_ok": lambda a, b: b["pos_text"] == "OK" and not a["pos_amber"] and not a["pos_red"],
    "speed_in_range": lambda a, b: not _ok(a["speed_kph"]) or a["speed_kph"] <= 300.0,
}

# Reaction limits: what the rules allow, plus the core's 10 ms tick and 50 ms output period.
#   switch:        30 ms debounce + bounce + 10 ms tick + 50 ms output      -> 120 ms
#   ECU lost:      100 ms timeout + 10 ms tick + 50 ms output               -> 200 ms
#   ECU back:      3 good frames x 20 ms + 50 ms output                     -> 150 ms
#   IMU lost:      nav's 100 ms timeout + 100 ms NAV_STATE + core + output  -> 400 ms
STANDARD = Script(
    name="standard",
    duration=40.0,
    sensor_faults=(Fault("gnss_jump", 25.0, 28.0, 40.0),),
    jump=(25.0, 28.0),
    settle=((25.0, 31.0), (34.0, 38.0)),
    steps=(
        Step(3.0, "dip on", "dip_lit", 120, "R1, R5"),
        Step(4.0, "stalk left", "left_lit", 120, "R1, R4"),
        Step(5.5, "stalk off"),
        Step(7.0, "hazard", "hazard_on", 120, "R1, R2"),
        Step(9.0, "hazard", "hazard_off", 120, "R2"),
        Step(11.0, "mil on", "check_engine", 120, "R9"),
        Step(12.0, "mil off", "check_engine_off", 120, "R9"),
        Step(13.0, "ecu drop", "ecu_fault_dashes", 200, "R7, R13"),
        Step(14.0, "ecu ok", "ecu_values_back", 150, "R8"),
        Step(16.0, "ecu corrupt", "ecu_fault_dashes", 200, "R6, R7"),
        Step(17.0, "ecu ok", "ecu_values_back", 150, "R8"),
        Step(19.0, "ecu freeze", "ecu_fault_dashes", 200, "R6, R7"),
        Step(20.0, "ecu ok", "ecu_values_back", 150, "R8"),
        Step(22.0, "ecu implausible", "ecu_fault_dashes", 200, "R6"),
        Step(23.0, "ecu ok", "ecu_values_back", 150, "R8"),
        Step(25.0, "mark GNSS jumps 40 m", "pos_amber", 1500, "R12 (nav DEGRADED)"),
        Step(28.0, "mark GNSS jump ends", "pos_ok", 3000, "R12"),
        Step(31.0, "inputs drop", "input_fault", 200, "R10"),
        Step(32.0, "inputs ok", "inputs_back", 150, "R1, R10"),
        Step(34.0, "imu drop", "pos_red", 400, "R12 (nav UNAVAILABLE)"),
        Step(35.0, "imu ok", "pos_ok", 3000, "nav aligns again (M13)"),
    ),
    holds=(
        Hold(7.2, 9.0, "hazard_on", "R1, R2", "one press of a bouncing button toggles the hazards once"),
        Hold(0.0, 40.0, "speed_in_range", "R6, R13", "an implausible speed never reaches the needle"),
    ),
)
SCRIPTS = {"standard": STANDARD}


def parse(cmd: str) -> tuple[str, str]:
    """Split a command and check it. Returns (what, argument)."""
    w = cmd.split()
    what, arg = w[0], " ".join(w[1:])
    if what == "stalk" and arg in ("left", "right", "off"):
        return what, arg
    if what in ("hazard", "flash") and not arg:
        return what, arg
    if what in ("dip", "main", "mil") and arg in ("on", "off"):
        return what, arg
    if what == "ecu" and arg in CAN_MODES + ("implausible",):
        return what, arg
    if what in ("inputs", "imu", "wheel", "gnss") and arg in CAN_MODES:
        return what, arg
    if what == "mark":
        return what, arg
    raise ValueError(f"bad bench command: {cmd!r}")


# ---- results ----------------------------------------------------------------------------------
@dataclass
class Check:
    name: str
    rule: str
    limit: str
    measured: str
    passed: bool


@dataclass
class Record:
    """Everything the bench saw, in drive time (seconds since the drive started)."""
    actions: list = field(default_factory=list)     # (t, command)
    cluster: list = field(default_factory=list)     # (t, "A" | "B", decoded frame)
    poses: list = field(default_factory=list)       # (step, x, y, status, flags)
    ecu_modes: list = field(default_factory=list)   # (t, mode)


def snapshots(frames):
    """(t, a, b): what the cluster shows after each frame, once both halves have arrived."""
    a = b = None
    out = []
    for t, kind, d in sorted(frames, key=lambda f: f[0]):
        if kind == "A":
            a = d
        else:
            b = d
        if a is not None and b is not None:
            out.append((t, a, b))
    return out


def reaction_ms(snaps, t_action: float, expect: str) -> float | None:
    """Time from the action to the first cluster state that shows the expected result."""
    pred = EXPECT[expect]
    for t, a, b in snaps:
        if t >= t_action and pred(a, b):
            return (t - t_action) * 1000.0
    return None


def hold_violations(snaps, t0: float, t1: float, expect: str) -> tuple[int, int]:
    """(frames that broke the expectation, frames checked) in [t0, t1]."""
    pred = EXPECT[expect]
    inside = [(a, b) for t, a, b in snaps if t0 <= t <= t1]
    return sum(not pred(a, b) for a, b in inside), len(inside)


def speed_errors(snaps, ecu_modes, v_of_t, quiet_s: float = 0.5) -> list[float]:
    """|needle - vehicle| in km/h, on frames where the ECU has been healthy for `quiet_s`."""
    out = []
    for t, a, _ in snaps:
        mode, since = "ok", -math.inf
        for tm, m in ecu_modes:
            if tm <= t:
                mode, since = m, tm
        if mode != "ok" or t - since < quiet_s or not _ok(a["speed_kph"]):
            continue
        out.append(abs(a["speed_kph"] - v_of_t(t) * 3.6))
    return out


def evaluate(script: Script, rec: Record, data) -> list[Check]:
    snaps = snapshots(rec.cluster)
    checks: list[Check] = []
    act = iter(rec.actions)
    for st in script.steps:
        t_act = next((t for t, c in act if c == st.do), None)
        if st.expect is None:
            continue
        ms = None if t_act is None else reaction_ms(snaps, t_act, st.expect)
        checks.append(Check(f"{st.do} -> {st.expect}", st.rule, f"<= {st.within_ms:.0f} ms",
                            "never" if ms is None else f"{ms:.0f} ms",
                            ms is not None and ms <= st.within_ms))
    for h in script.holds:
        bad, n = hold_violations(snaps, h.t0, h.t1, h.expect)
        checks.append(Check(h.what, h.rule, "0 bad frames", f"{bad} of {n}", n > 0 and bad == 0))

    tt, vv = data.t, data.truth[:, 3]
    err = speed_errors(snaps, rec.ecu_modes, lambda t: float(np.interp(t, tt, vv)))
    worst = max(err) if err else math.nan
    checks.append(Check("speed needle follows the vehicle", "R6, R13", "<= 1.0 km/h",
                        f"max {worst:.2f} km/h on {len(err)} frames", bool(err) and worst <= 1.0))

    e = nav_errors(rec, data)
    aligned = [r for r in e if r[2] != "ALIGNING"]
    t_align = aligned[0][0] if aligned else math.inf
    checks.append(Check("nav aligns from GNSS", "M13", "<= 3.0 s",
                        "never" if not aligned else f"{t_align:.1f} s", t_align <= 3.0))
    calm = [r[1] for r in aligned if not any(a <= r[0] <= b for a, b in script.settle) and r[0] > t_align + 2.0]
    rmse = math.sqrt(sum(x * x for x in calm) / len(calm)) if calm else math.nan
    checks.append(Check("nav position error (no faults)", "M2-M6", "RMSE <= 1.0 m",
                        f"RMSE {rmse:.2f} m on {len(calm)} poses", bool(calm) and rmse <= 1.0))
    if script.jump:
        j = [r[1] for r in aligned if script.jump[0] <= r[0] <= script.jump[1]]
        jm = max(j) if j else math.nan
        checks.append(Check("40 m GNSS jump does not pull the estimate", "M5", "max <= 2.0 m",
                            f"max {jm:.2f} m", bool(j) and jm <= 2.0))
    return checks


def nav_errors(rec: Record, data):
    """(t, error m, status) for every pose received."""
    out = []
    for step, x, y, st, _ in rec.poses:
        if step < len(data.truth):
            tr = data.truth[step]
            out.append((float(data.t[step]), float(math.hypot(x - tr[0], y - tr[1])), st))
    return out


# ---- the bench itself -------------------------------------------------------------------------
class Bench:
    def __init__(self, script: Script = STANDARD, seed: int = 1, bounce_ms: float = 15.0,
                 bus_cfg: cb.BusConfig | None = None, log=None):
        clean = simulate(SimConfig(seed=seed, duration=max(script.duration, 1.0)))
        self.data = apply_faults(clean, list(script.sensor_faults))
        self.gnss_slots = {int(i) for i in clean.gnss_idx}
        self.gnss_at = {int(i): k for k, i in enumerate(self.data.gnss_idx)}
        self.wheel_at = {int(i): k for k, i in enumerate(self.data.wheel_idx)}
        self.script, self.log = script, log or (lambda s: None)
        self.board = InputBoard(bounce_ms, seed)
        self.bus = cb.Bus(bus_cfg)
        self.tx = {i: cb.E2ETx() for i in (cb.IMU, cb.WHEEL, cb.GNSS, cb.ENGINE, cb.INPUTS)}
        self.rx = {i: cb.E2ERx(max_delta=3) for i in (cb.NAV_STATE, cb.NAV_POSE, cb.NAV_DIAG,
                                                      cb.CLUSTER_A, cb.CLUSTER_B)}
        self.mode = {i: "ok" for i in self.tx}
        self.ecu_implausible, self.mil = False, False
        self.rec = Record(ecu_modes=[(0.0, "ok")])
        self.lock = threading.Lock()
        self.sent = -1
        self.nav_state = None
        self.t0 = 0.0
        self._stop = threading.Event()

    # commands --------------------------------------------------------------------------------
    def apply(self, cmd: str, t: float) -> None:
        what, arg = parse(cmd)
        b = self.board
        if what == "stalk":
            b.set("left", arg == "left", t)
            b.set("right", arg == "right", t)
        elif what == "hazard":
            b.press("hazard", t, 0.15)
        elif what == "flash":
            b.press("flash", t, 0.5)
        elif what in ("dip", "main"):
            b.set(what, arg == "on", t)
        elif what == "mil":
            self.mil = arg == "on"
        elif what == "ecu":
            self.ecu_implausible = arg == "implausible"
            self.mode[cb.ENGINE] = "ok" if arg == "implausible" else arg
            self.rec.ecu_modes.append((t, arg))
        elif what != "mark":
            self.mode[{"inputs": cb.INPUTS, "imu": cb.IMU, "wheel": cb.WHEEL, "gnss": cb.GNSS}[what]] = arg

    def _send(self, can_id: int, payload: bytearray) -> None:
        frame = protect(self.tx[can_id], can_id, payload, self.mode[can_id])
        if frame is not None:
            self.bus.send(can_id, frame)

    # threads ---------------------------------------------------------------------------------
    def _recv_loop(self) -> None:
        while not self._stop.is_set():
            r = self.bus.recv()
            if r is None or r[0] not in self.rx:
                continue
            can_id, p = r
            t = time.monotonic() - self.t0
            if self.rx[can_id].check(can_id, p) not in ("OK", "OK_SOME_LOST", "INITIAL"):
                continue                       # check first, decode only trusted frames
            if can_id in (cb.CLUSTER_A, cb.CLUSTER_B):
                with self.lock:
                    self.rec.cluster.append((t, "A" if can_id == cb.CLUSTER_A else "B", cb.DECODERS[can_id](p)))
            elif can_id == cb.NAV_STATE:
                with self.lock:
                    self.nav_state = cb.dec_nav_state(p)
            elif can_id == cb.NAV_POSE:
                with self.lock:
                    if self.nav_state is not None:
                        pose = cb.dec_nav_pose(p)
                        step = (max(self.sent, 0) // 10) * 10
                        self.rec.poses.append((step, pose["x"], pose["y"], self.nav_state["status"],
                                               tuple(self.nav_state["flag_names"])))

    def run(self) -> Record:
        d, sc = self.data, self.script
        n = min(len(d.t), int(round(sc.duration / d.cfg.dt)) + 1)
        steps = sorted(sc.steps, key=lambda s: s.t)
        k = 0
        rx = threading.Thread(target=self._recv_loop, daemon=True)
        self.t0 = time.monotonic()
        rx.start()
        try:
            for i in range(n):
                delay = self.t0 + d.t[i] - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                t = time.monotonic() - self.t0
                while k < len(steps) and steps[k].t <= d.t[i] + 1e-9:
                    self.apply(steps[k].do, t)
                    self.rec.actions.append((t, steps[k].do))
                    self.log(f"t={d.t[i]:5.1f} s  {steps[k].do}")
                    k += 1
                with self.lock:
                    self.sent = i
                self._send(cb.IMU, cb.enc_imu(float(d.gyro[i]), float(d.acc[i])))
                self._send(cb.INPUTS, cb.enc_inputs(self.board.sample(t)))
                if i % 2 == 0:
                    kph, rpm = ecu_values(float(d.truth[i, 3]))
                    if self.ecu_implausible:
                        kph = IMPLAUSIBLE_KPH
                    self._send(cb.ENGINE, cb.enc_engine(rpm, kph, self.mil, True))
                if i in self.wheel_at:
                    self._send(cb.WHEEL, cb.enc_wheel(float(d.wheel[self.wheel_at[i]])))
                if i in self.gnss_at:
                    g = d.gnss[self.gnss_at[i]]
                    self._send(cb.GNSS, cb.enc_gnss(True, float(g[0]), float(g[1])))
                elif i in self.gnss_slots:
                    self._send(cb.GNSS, cb.enc_gnss(False))
            time.sleep(0.1)
        finally:
            self._stop.set()
            rx.join(timeout=1.0)
            self.bus.close()
        return self.rec


# ---- report -----------------------------------------------------------------------------------
def report_md(script: Script, checks: list[Check], seed: int, bounce_ms: float) -> str:
    n_ok = sum(c.passed for c in checks)
    lines = [f"# Bench report: `{script.name}` drive",
             "",
             f"{script.duration:g} s drive, seed {seed}, contact bounce {bounce_ms:g} ms. "
             f"**{n_ok} of {len(checks)} checks passed.**",
             "",
             "| Check | Rule | Limit | Measured | Result |",
             "|---|---|---|---|---|"]
    for c in checks:
        lines.append(f"| {c.name} | {c.rule} | {c.limit} | {c.measured} | {'PASS' if c.passed else '**FAIL**'} |")
    lines += ["", "Reaction times are measured on the bus: from the first frame the bench sends after the "
              "action to the first CLUSTER frame that shows the result. The core sends CLUSTER frames every "
              "50 ms, so each time is accurate to about one frame.", ""]
    return "\n".join(lines)


def write_report(path: pathlib.Path, script: Script, checks: list[Check], seed: int, bounce_ms: float) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(report_md(script, checks, seed, bounce_ms), encoding="utf-8")
    path.with_suffix(".json").write_text(json.dumps(
        {"script": script.name, "seed": seed, "bounce_ms": bounce_ms,
         "passed": sum(c.passed for c in checks), "total": len(checks),
         "checks": [asdict(c) for c in checks]}, indent=2), encoding="utf-8")


def plot(path: pathlib.Path, script: Script, rec: Record, data) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    snaps = snapshots(rec.cluster)
    t = np.array([s[0] for s in snaps])
    fig, ax = plt.subplots(4, 1, figsize=(11, 9), sharex=True,
                           gridspec_kw={"height_ratios": [1.2, 1.3, 0.6, 1]})
    for tm, m in rec.ecu_modes:
        if m != "ok":
            end = next((t2 for t2, m2 in rec.ecu_modes if t2 > tm), script.duration)
            ax[0].axvspan(tm, end, color="tab:red", alpha=0.12)
            ax[0].text(tm + 0.1, 3, m, fontsize=7, color="tab:red")
    ax[0].plot(data.t, data.truth[:, 3] * 3.6, "k-", lw=1, label="vehicle (truth)")
    sp = np.array([np.nan if s[1]["speed_kph"] is None else s[1]["speed_kph"] for s in snaps])
    ax[0].plot(t, sp, ".", ms=2, color="tab:blue", label="speed needle (CLUSTER_A)")
    ax[0].set(ylabel="km/h", ylim=(0, 70), yticks=range(0, 61, 10), title="the bench drives, breaks things, and watches the cluster")
    ax[0].legend(fontsize=8, loc="lower left")

    rows = [("left", "left"), ("right", "right"), ("hazard", "hazard"), ("dip", "dipped beam"),
            ("check_engine", "CHECK ENGINE"), ("ecu_fault", "ECU DATA fault"), ("input_fault", "INPUTS fault")]
    for k, (key, label) in enumerate(rows):
        on = np.array([s[1][key] for s in snaps])
        ax[1].fill_between(t, k, k + 0.8, where=on, step="post", lw=0,
                           color="tab:orange" if "fault" in key else "tab:green")
    ax[1].set(yticks=[k + 0.4 for k in range(len(rows))], yticklabels=[r[1] for r in rows], ylim=(-0.2, len(rows)))
    for tm, cmd in rec.actions:
        for a_ in ax[:2]:
            a_.axvline(tm, color="0.75", lw=0.6, zorder=0)
        ax[0].text(tm, 69, cmd.replace("mark ", ""), fontsize=6, rotation=90, va="top", ha="right", color="0.35")

    color = np.array([2 if s[1]["pos_red"] else 1 if s[1]["pos_amber"] else 0 for s in snaps])
    for v, c, lab in ((0, "tab:green", "OK"), (1, "orange", "amber"), (2, "tab:red", "red")):
        ax[2].fill_between(t, 0, 1, where=color == v, step="post", color=c, label=lab)
    ax[2].set(yticks=[], ylabel="POSITIONING")
    ax[2].legend(fontsize=7, loc="upper left", ncol=3)

    e = [r for r in nav_errors(rec, data) if r[2] != "ALIGNING"]
    if script.jump:
        ax[3].axvspan(*script.jump, color="0.9", label="GNSS jumps 40 m")
    imu = [tm for tm, c in rec.actions if c.startswith("imu ")]
    if len(imu) >= 2:
        ax[3].axvspan(imu[0], imu[1], color="mistyrose", label="IMU silent (nav UNAVAILABLE, then aligns again)")
    if e:
        ax[3].plot([r[0] for r in e], [r[1] for r in e], color="tab:red", lw=1, label="nav position error")
    ax[3].set(yscale="log", xlabel="drive time [s]", ylabel="m", ylim=(0.01, 100))
    ax[3].legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ---- starting the target ----------------------------------------------------------------------
_LIVE: set = set()        # every process this module started and has not stopped yet


def stop_all() -> None:
    """Stop every target process still running (the backend calls this when it shuts down, so a
    drive cut off halfway does not leave a second nav or cluster_core on the bus)."""
    stop_target({str(i): p for i, p in enumerate(list(_LIVE))})


def start_target(port: int | None = None, display: bool = False) -> dict:
    """Start nav and cluster_core (and display_term) on the bus. Returns the processes."""
    env = dict(os.environ)
    if port is not None:
        env["CANBUS_PORT"] = str(port)
    names = ["nav", "cluster_core"] + (["display_term"] if display else [])
    procs = {}
    for n in names:
        exe = BUILD / n
        if not exe.exists():
            stop_target(procs)
            raise FileNotFoundError(f"{exe} not found: build the C target first "
                                    "(cmake -S target -B target/build && cmake --build target/build)")
        procs[n] = subprocess.Popen([str(exe)] + (["--plain"] if n == "display_term" else []), env=env,
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        _LIVE.add(procs[n])
    time.sleep(0.3)                                  # let them join the bus
    return procs


def stop_target(procs: dict) -> None:
    for p in procs.values():
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in procs.values():
        try:
            p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            p.kill()
        _LIVE.discard(p)


def run_bench(script: Script = STANDARD, seed: int = 1, bounce_ms: float = 15.0, spawn: bool = False,
              port: int | None = None, log=None):
    """Drive the script against the target. Returns (checks, record, sim data)."""
    procs = start_target(port) if spawn else {}
    try:
        b = Bench(script, seed, bounce_ms, cb.BusConfig(port=port) if port else None, log)
        rec = b.run()
    finally:
        stop_target(procs)
    return evaluate(script, rec, b.data), rec, b.data


# ---- command line -----------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python3 -m fusionlab.bench", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="print the standard drive")
    r = sub.add_parser("run", help="drive the standard script against the target")
    r.add_argument("--spawn", action="store_true", help="start nav and cluster_core for the run")
    r.add_argument("--port", type=int, default=None, help="bus port (default: CANBUS_PORT or 42424)")
    r.add_argument("--seed", type=int, default=1)
    r.add_argument("--bounce-ms", type=float, default=15.0, help="contact bounce of the switches")
    r.add_argument("--report", default="docs/m14_bench.md", help="where to write the report (and .json)")
    r.add_argument("--plot", action="store_true", help="also write docs/m14_bench.png")
    a = ap.parse_args(argv)
    sc = STANDARD
    if a.cmd == "list":
        print(f"{sc.name}: {sc.duration:g} s drive; sensor faults: "
              + ", ".join(f"{f.kind} {f.t_start:g}-{f.t_end:g} s" for f in sc.sensor_faults))
        for s in sc.steps:
            exp = f"-> {s.expect} within {s.within_ms:g} ms  ({s.rule})" if s.expect else ""
            print(f"  {s.t:5.1f} s  {s.do:22s} {exp}")
        for h in sc.holds:
            print(f"  {h.t0:5.1f}-{h.t1:g} s  always {h.expect}  ({h.rule}): {h.what}")
        return 0
    print(f"bench: {sc.name} drive, {sc.duration:g} s in real time"
          + (" (starting nav and cluster_core)" if a.spawn else " (nav and cluster_core must be running)"))
    checks, rec, data = run_bench(sc, a.seed, a.bounce_ms, a.spawn, a.port, log=print)
    if not rec.cluster:
        print("no CLUSTER frames received: is cluster_core running on this bus? (or use --spawn)")
    print()
    w = max(len(c.name) for c in checks)
    for c in checks:
        print(f"  {'PASS' if c.passed else 'FAIL'}  {c.name:{w}s}  {c.measured:>28s}  (limit {c.limit}, {c.rule})")
    n_ok = sum(c.passed for c in checks)
    print(f"\n{n_ok} of {len(checks)} checks passed")
    out = ROOT / a.report if not os.path.isabs(a.report) else pathlib.Path(a.report)
    write_report(out, sc, checks, a.seed, a.bounce_ms)
    print(f"wrote {out} and {out.with_suffix('.json').name}")
    if a.plot:
        png = out.with_suffix(".png")
        plot(png, sc, rec, data)
        print(f"wrote {png}")
    return 0 if n_ok == len(checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
