"""M17: who is on the bus? The first thing to run when the bench and the target are on two machines.

    python -m fusionlab.buscheck                        # listen 3 s, list every message and its sender
    python -m fusionlab.buscheck --expect CLUSTER_A,NAV_STATE --seconds 5

With everything on one PC the bus is the loopback interface and just works. With the target on a
Raspberry Pi the frames have to cross a real network, and multicast fails silently: no error, just
nothing heard. This tool listens like any node (same CANBUS_GROUP / CANBUS_PORT / CANBUS_IF) and
prints, per message: how many frames, the rate, the E2E result and which IP address sent it. So you
can see at once whether the Pi's frames arrive, and from which address.

Exit code: 0 when every --expect'ed message was heard (or, with no --expect, anything at all), else 1.
"""
from __future__ import annotations

import argparse
import socket
import struct
import sys
import time
from dataclasses import dataclass, field

from . import canbus as cb


@dataclass
class MsgStats:
    name: str
    frames: int = 0
    first: float = 0.0
    last: float = 0.0
    e2e: dict = field(default_factory=dict)
    senders: set = field(default_factory=set)

    def rate_hz(self) -> float:
        span = self.last - self.first
        return (self.frames - 1) / span if self.frames > 1 and span > 0 else 0.0


def open_rx(cfg: cb.BusConfig) -> socket.socket:
    """A receive socket joined to the bus group, exactly like canbus.Bus does it."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    s.bind(("", cfg.port))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                 struct.pack("4s4s", socket.inet_aton(cfg.group), socket.inet_aton(cfg.iface)))
    s.settimeout(0.1)
    return s


def listen(cfg: cb.BusConfig, seconds: float) -> dict[str, MsgStats]:
    """Listen for `seconds` and count every frame by message name."""
    rx = open_rx(cfg)
    stats: dict[str, MsgStats] = {}
    checkers: dict[int, cb.E2ERx] = {}
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            try:
                data, (addr, _port) = rx.recvfrom(64)
            except (socket.timeout, OSError):
                continue
            frame = cb.unpack(data)
            now = time.monotonic()
            name = cb.NAMES.get(frame[0], f"0x{frame[0]:03x}") if frame else "malformed"
            st = stats.setdefault(name, MsgStats(name, first=now))
            st.frames += 1
            st.last = now
            st.senders.add(addr)
            if frame:
                rxc = checkers.setdefault(frame[0], cb.E2ERx(max_delta=3))
                res = rxc.check(frame[0], frame[1])
                st.e2e[res] = st.e2e.get(res, 0) + 1
    finally:
        rx.close()
    return stats


HINTS = """Nothing was heard. Check, in this order:
  1. Is anything sending? On the target: cluster_core and nav running (scripts/pi/run_target.sh).
  2. CANBUS_IF on BOTH machines must be the address of the network card that connects them
     (here: {iface}). 127.0.0.1 only works when everything runs on one machine.
  3. Same subnet: frames are sent with TTL 1, so they never pass a router.
  4. WSL2 in its default NAT mode does not pass multicast to the LAN. Use networkingMode=mirrored
     in %UserProfile%\\.wslconfig (Windows 11 22H2+), or run the bench from Windows Python.
  5. A firewall on either side must let UDP port {port} in."""


def report(stats: dict[str, MsgStats], cfg: cb.BusConfig, seconds: float, out=sys.stdout) -> None:
    print(f"bus {cfg.group}:{cfg.port} on interface {cfg.iface}, listened {seconds:.1f} s", file=out)
    if not stats:
        print(HINTS.format(iface=cfg.iface, port=cfg.port), file=out)
        return
    print(f"{'message':10s} {'frames':>7s} {'rate':>8s}  {'E2E':24s} sender", file=out)
    for st in sorted(stats.values(), key=lambda s: s.name):
        e2e = ", ".join(f"{k} {n}" for k, n in sorted(st.e2e.items(), key=lambda kv: -kv[1]))
        print(f"{st.name:10s} {st.frames:7d} {st.rate_hz():6.1f}/s  {e2e:24s} {', '.join(sorted(st.senders))}", file=out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m fusionlab.buscheck", description=__doc__.split("\n\n")[0])
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--expect", default="", help="comma-separated message names that must be heard, e.g. CLUSTER_A,NAV_STATE")
    ap.add_argument("--port", type=int, default=None, help="bus port (default: CANBUS_PORT or 42424)")
    a = ap.parse_args(argv)
    cfg = cb.BusConfig()
    if a.port:
        cfg.port = a.port
    stats = listen(cfg, a.seconds)
    report(stats, cfg, a.seconds)
    expect = [n.strip() for n in a.expect.split(",") if n.strip()]
    unknown = [n for n in expect if n not in cb.NAMES.values()]
    if unknown:
        print(f"unknown message names: {', '.join(unknown)} (known: {', '.join(sorted(cb.NAMES.values()))})")
        return 2
    missing = [n for n in expect if n not in stats]
    if missing:
        print(f"MISSING: {', '.join(missing)}")
        return 1
    return 0 if stats else 1


if __name__ == "__main__":
    sys.exit(main())
