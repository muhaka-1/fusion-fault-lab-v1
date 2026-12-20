"""M17: buscheck lists who is on the bus. Uses a private port so it cannot hear a real bench."""
import io
import random
import threading
import time

import pytest

from fusionlab import buscheck
from fusionlab import canbus as cb


@pytest.fixture(autouse=True)
def _needs_multicast():
    from test_system import _multicast_ok
    if not _multicast_ok():
        pytest.skip("UDP multicast on loopback not available here")


def _sender(cfg, stop, can_id, period):
    bus = cb.Bus(cfg)
    tx = cb.E2ETx()
    try:
        while not stop.is_set():
            bus.send(can_id, tx.protect(can_id, cb.enc_imu(0.01, 0.2)))
            time.sleep(period)
    finally:
        bus.close()


def test_buscheck_counts_rate_e2e_and_sender():
    cfg = cb.BusConfig(port=random.randint(43000, 43999))
    stop = threading.Event()
    th = threading.Thread(target=_sender, args=(cfg, stop, cb.IMU, 0.01), daemon=True)
    th.start()
    try:
        stats = buscheck.listen(cfg, 1.0)
    finally:
        stop.set()
        th.join(2)
    st = stats["IMU"]
    assert 60 <= st.frames <= 110                      # about 100 Hz for 1 s
    assert 60 <= st.rate_hz() <= 110
    assert st.e2e.get("OK", 0) >= st.frames - 2        # INITIAL once, then OK
    assert st.senders == {cfg.iface}
    out = io.StringIO()
    buscheck.report(stats, cfg, 1.0, out)
    assert "IMU" in out.getvalue() and "127.0.0.1" in out.getvalue()


def test_silence_explains_what_to_check():
    cfg = cb.BusConfig(port=random.randint(44000, 44999))
    stats = buscheck.listen(cfg, 0.3)
    assert stats == {}
    out = io.StringIO()
    buscheck.report(stats, cfg, 0.3, out)
    text = out.getvalue()
    assert "Nothing was heard" in text and "CANBUS_IF" in text and "mirrored" in text and str(cfg.port) in text


def test_expect_sets_the_exit_code(monkeypatch):
    port = random.randint(45000, 45999)
    monkeypatch.setenv("CANBUS_PORT", str(port))
    assert buscheck.main(["--seconds", "0.2", "--expect", "CLUSTER_A"]) == 1
    assert buscheck.main(["--seconds", "0.2", "--expect", "NOT_A_MESSAGE"]) == 2
