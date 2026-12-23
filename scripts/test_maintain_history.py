"""Run with PYTHONPATH=src/pi_arm_tasks:src/pi_arm_websocket, on temporary SQLite only."""

from contextlib import closing
from datetime import datetime, timezone, timedelta
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch

import maintain_history as history
from pi_arm_tasks.execution.store import Store


NOW = datetime(2026, 12, 23, tzinfo=timezone.utc)


class HistoryTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.store = Store(self.root / history.DATABASE)
        self.addCleanup(self.store.close)
        self.conn = self.store.db

    def add(self, key, days=8, mode="manual", status="SUCCEEDED", **fields):
        finished = NOW - timedelta(days=days)
        doc = dict(run_id=key, status=status, mode=mode, hardware_type="real", name="普通动作",
                   started_at=(finished - timedelta(seconds=1)).isoformat(),
                   finished_at=finished.isoformat())
        doc.update(fields)
        self.store.put("runs", doc)

    def apply(self, **args):
        return history.maintain(self.root, now=NOW, apply=True, **args)

    def ids(self):
        return {r[0] for r in self.conn.execute("SELECT id FROM runs")}

    def test_cutoffs_experiments_and_bad_time(self):
        for mode, status, age in [("manual", "SUCCEEDED", 7), ("manual", "INTERRUPTED", 30),
                                  ("manual", "FAILED", 30), ("manual", "CANCELED", 30),
                                  ("sdk", "SUCCEEDED", 90), ("program", "FAILED", 90)]:
            name = mode + status
            self.add(name, age, mode, status)
            self.add("old" + name, age + 1, mode, status)
        self.add("ab", 100, "program", program_kind="ab")
        self.add("precision", 100, "sdk", name="绝对定位精度")
        self.add("direction", 100, "sdk", name="方向复核 CKD")
        self.add("pinned")
        self.add("nonreal", hardware_type="mock")
        self.add("missing", finished_at="")
        self.add("naive", finished_at="2023-01-01")
        self.add("future", -1)
        self.add("backwards", started_at=NOW.isoformat())
        self.add("stop", 100, status="FAILED", code=3006)
        self.add("stop-flag", 100, status="FAILED", stop_confirmed=False)
        self.add("event", 100, status="FAILED")
        self.store.event("event", "stop", {"confirmed": False})
        self.add("ab-raw", 100, "program")
        self.store.put("steps", dict(step_id="A1", run_id="ab-raw", status="SUCCEEDED", ab_sample={}))
        self.add("ab-legacy", 100, "program")
        self.store.snapshot("ab-legacy", {"snapshot": {"kind": "ab"}})
        (self.root / "history-keep.txt").write_text("# review\npinned # retain\n", encoding="utf-8")
        before = self.ids()
        plan = history.maintain(self.root, now=NOW)
        self.assertEqual(plan["eligible"], dict(manual_ok=1, manual_other=3, sdk=1, program=1))
        self.assertEqual(before, self.ids())
        self.assertFalse((self.root / "backups").exists())
        self.assertEqual(self.apply()["deleted"], 6)
        self.assertEqual(self.ids(), {k for k in before if not k.startswith("old")})
        self.assertEqual(self.apply(), dict(state="unchanged", eligible={}, deleted=0))

    def test_restorable_backup_and_request_replay(self):
        self.add("expired", 91, "program")
        self.add("retained", 2)
        for key in self.ids():
            self.store.snapshot(key, {"snapshot": {"kind": "steps", "name": "ordinary"}})
            self.store.event(key, "stop", {"confirmed": True})
            self.store.put("steps", dict(step_id=key+"1", run_id=key, status="SUCCEEDED"))
        self.conn.execute("INSERT INTO programs VALUES('1','p',1,'{}')")
        self.conn.commit()
        response = {"run_id": "expired", "step_id": "expired1"}
        self.store.request("old-request", {"p": 1}, response)
        old = self.store.run_export("expired")
        retained = self.store.run_export("retained")
        for name in ["points-real.json", "software-zero-can0.yaml", "kinematics/can0.yaml",
                     "calibration/field.json"]:
            p = self.root / name
            p.parent.mkdir(exist_ok=True)
            p.write_bytes(b"field-data")
        result = self.apply(release="V0.73")
        self.assertEqual(result["rows"], dict(events=1, steps=1, snapshots=1, runs=1))
        path = Path(result["backup"])
        self.assertTrue(history.verified(path))
        self.assertEqual((path / "kinematics/can0.yaml").read_bytes(), b"field-data")
        self.assertEqual((path / "points-real.json").read_bytes(), (self.root/"points-real.json").read_bytes())
        with closing(Store(path / history.DATABASE)) as backup:
            self.assertEqual(backup.run_export("expired"), old)
        self.assertEqual(self.store.run_export("retained"), retained)
        self.assertEqual(self.store.request("old-request", {"p": 1}), response)
        with self.assertRaises(ValueError):
            self.store.request("old-request", {"p": 2})
        self.assertEqual(self.conn.execute("SELECT name FROM programs").fetchone(), ("p",))

    def test_busy_bad_backup_and_conflicting_write(self):
        self.add("old")
        self.add("busy", status="PAUSED")
        self.assertEqual(self.apply()["state"], "busy")
        self.add("busy", days=0)
        self.store.put("steps", dict(step_id="1", run_id="busy", status="PENDING"))
        self.assertEqual(self.apply()["state"], "busy")
        self.store.put("steps", dict(step_id="1", run_id="busy", status="SUCCEEDED"))
        with patch.object(history, "verified", return_value=False), self.assertRaises(RuntimeError):
            self.apply()
        original = history.backup

        def concurrent(*args):
            result = original(*args)
            self.add("new", 1)
            return result

        with patch.object(history, "backup", side_effect=concurrent):
            self.assertEqual(self.apply()["state"], "changed")
        self.assertEqual(self.ids(), {"old", "busy", "new"})

    def test_delete_is_atomic(self):
        self.add("old")
        self.store.event("old", "stop", {"confirmed": True})
        self.conn.execute("CREATE TRIGGER abort_delete BEFORE DELETE ON runs "
                          "BEGIN SELECT RAISE(ABORT,'test failure'); END")
        before = self.store.run_export("old")
        with self.assertRaises(sqlite3.IntegrityError):
            self.apply()
        self.assertEqual(self.store.run_export("old"), before)

    def test_rotation_does_not_touch_other_or_protected_backups(self):
        def save(version):
            return Path(self.apply(release=version)["backup"])
        locked = save("V0.60")
        (locked / "KEEP").touch()
        foreign = locked.parent / "manual"
        foreign.mkdir()
        modified = save("V0.65")
        (modified / history.DATABASE).write_bytes(b"do not remove")
        previous = save("V0.70")
        recent = [save(v) for v in ("V0.71", "V0.72", "V0.73")]
        self.assertFalse(previous.exists())
        self.assertTrue(all(p.exists() for p in [foreign, locked, modified, *recent]))
        for i in range(4):
            self.add(str(i))
            self.apply()
        self.assertEqual(len(list(locked.parent.glob("auto-*"))), 3)
        self.assertTrue(all(history.verified(p) for p in recent))


if __name__ == "__main__":
    unittest.main()
