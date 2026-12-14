"""M15: run history in SQLite.

Every run the backend starts (a Python scenario or a bench drive against the C target) becomes one
row in `runs`; a bench run's PASS/FAIL checks go in `checks`. Plain sqlite3 from the standard
library: one file, no server, easy to open with any SQLite browser.
"""
from __future__ import annotations

import json
import math
import pathlib
import sqlite3
import threading
import time

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
    id       INTEGER PRIMARY KEY AUTOINCREMENT,
    kind     TEXT NOT NULL,                 -- 'scenario' or 'bench'
    status   TEXT NOT NULL,                 -- 'running', 'done' or 'failed'
    created  REAL NOT NULL,                 -- unix time
    finished REAL,
    params   TEXT NOT NULL,                 -- JSON: what was asked for
    summary  TEXT,                          -- JSON: what came out
    passed   INTEGER,                       -- checks passed (bench), NULL otherwise
    total    INTEGER,
    error    TEXT
);
CREATE TABLE IF NOT EXISTS checks (
    run_id   INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
    idx      INTEGER NOT NULL,
    name     TEXT NOT NULL,
    rule     TEXT NOT NULL,
    lim      TEXT NOT NULL,
    measured TEXT NOT NULL,
    passed   INTEGER NOT NULL,
    PRIMARY KEY (run_id, idx)
);
"""


def clean(obj):
    """Make a result JSON-safe: NaN and infinity become None (JSON has no NaN), numpy numbers
    become plain numbers, tuples become lists."""
    if hasattr(obj, "tolist") and not isinstance(obj, (str, bytes)):
        obj = obj.tolist()                               # numpy array or scalar -> Python
    if isinstance(obj, dict):
        return {str(k): clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj


class Store:
    def __init__(self, path: str | pathlib.Path = "data/fusionlab.db"):
        self.path = str(path)
        if self.path != ":memory:":
            pathlib.Path(self.path).parent.mkdir(parents=True, exist_ok=True)
        # one connection, shared by the web server and the job threads, guarded by a lock
        self.db = sqlite3.connect(self.path, check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.db.execute("PRAGMA foreign_keys = ON")
        self.lock = threading.Lock()
        with self.lock, self.db:
            self.db.executescript(SCHEMA)

    def close(self) -> None:
        self.db.close()

    # writing ---------------------------------------------------------------------------------
    def create_run(self, kind: str, params: dict) -> int:
        with self.lock, self.db:
            cur = self.db.execute("INSERT INTO runs (kind, status, created, params) VALUES (?, 'running', ?, ?)",
                                  (kind, time.time(), json.dumps(clean(params))))
            return int(cur.lastrowid)

    def finish_run(self, run_id: int, summary: dict, checks: list[dict] | None = None) -> None:
        passed = total = None
        with self.lock, self.db:
            if checks is not None:
                passed, total = sum(bool(c["passed"]) for c in checks), len(checks)
                self.db.executemany(
                    "INSERT INTO checks (run_id, idx, name, rule, lim, measured, passed) VALUES (?, ?, ?, ?, ?, ?, ?)",
                    [(run_id, i, c["name"], c["rule"], c["limit"], c["measured"], int(bool(c["passed"])))
                     for i, c in enumerate(checks)])
            self.db.execute("UPDATE runs SET status = 'done', finished = ?, summary = ?, passed = ?, total = ? "
                            "WHERE id = ?", (time.time(), json.dumps(clean(summary)), passed, total, run_id))

    def fail_run(self, run_id: int, error: str) -> None:
        with self.lock, self.db:
            self.db.execute("UPDATE runs SET status = 'failed', finished = ?, error = ? WHERE id = ?",
                            (time.time(), error, run_id))

    def delete_run(self, run_id: int) -> bool:
        with self.lock, self.db:
            return self.db.execute("DELETE FROM runs WHERE id = ?", (run_id,)).rowcount > 0

    def mark_stale(self) -> int:
        """Runs still 'running' when the server starts were cut off by a restart."""
        with self.lock, self.db:
            return self.db.execute("UPDATE runs SET status = 'failed', error = 'server restarted during the run' "
                                   "WHERE status = 'running'").rowcount

    # reading ---------------------------------------------------------------------------------
    @staticmethod
    def _row(r: sqlite3.Row, full: bool) -> dict:
        d = {k: r[k] for k in ("id", "kind", "status", "created", "finished", "passed", "total", "error")}
        d["params"] = json.loads(r["params"])
        summary = json.loads(r["summary"]) if r["summary"] else None
        if summary is not None and not full:
            summary = {k: v for k, v in summary.items() if k != "series"}   # the list stays small
        d["summary"] = summary
        return d

    def get_run(self, run_id: int) -> dict | None:
        with self.lock:
            r = self.db.execute("SELECT * FROM runs WHERE id = ?", (run_id,)).fetchone()
            if r is None:
                return None
            d = self._row(r, full=True)
            d["checks"] = [{"name": c["name"], "rule": c["rule"], "limit": c["lim"], "measured": c["measured"],
                            "passed": bool(c["passed"])}
                           for c in self.db.execute("SELECT * FROM checks WHERE run_id = ? ORDER BY idx", (run_id,))]
        return d

    def list_runs(self, kind: str | None = None, limit: int = 50) -> list[dict]:
        q, args = "SELECT * FROM runs", []
        if kind:
            q, args = q + " WHERE kind = ?", [kind]
        q += " ORDER BY id DESC LIMIT ?"
        with self.lock:
            return [self._row(r, full=False) for r in self.db.execute(q, args + [limit])]

    def running(self, kind: str) -> list[int]:
        with self.lock:
            return [r[0] for r in self.db.execute("SELECT id FROM runs WHERE kind = ? AND status = 'running'", (kind,))]
