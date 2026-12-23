#!/usr/bin/env python3
"""实机执行历史维护。默认仅预览，独立于 ROS 和控制循环。"""

import argparse
from collections import Counter
from contextlib import closing
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import re
import shutil
import sqlite3
import tempfile

DATABASE = "execution-real.sqlite3"
ROOT = Path.home() / ".local" / "share" / "pi_arm"
FINAL = {"SUCCEEDED", "FAILED", "CANCELED", "INTERRUPTED"}
DAYS = {"manual_ok": 7, "manual_other": 30, "sdk": 90, "program": 90}
EXPERIMENT = re.compile(
    r"实验|正式|精度|重复定位|重复测试|A/B|标定|测量|采样|采集|光学|动捕|星影|跟踪仪|零位|"
    r"回差|方向复核|复测|复合总角|绳索系数|辨识|长期保留|POE|SQ216|encoder|experiment|calibrat|"
    r"precision|accuracy|repeatability|measurement|\[keep\]", re.I,
)
RELEASE = re.compile(r"V[0-9]+\.[0-9]+")
MANAGED = re.compile(r"(auto|release-V[0-9]+\.[0-9]+)-[0-9]{8}T[0-9]{12}Z")
RETAIN = 3


def keep_ids(root):
    path = root / "history-keep.txt"
    if path.is_symlink():
        raise ValueError("保留名单不能重定向")
    if not path.exists():
        return set()
    return {s for line in path.read_text(encoding="utf-8-sig").splitlines()
            if (s := line.partition("#")[0].strip())}


def category(run):
    mode = run["mode"]
    if (run.get("hardware_type") != "real" or mode not in ("manual", "sdk", "program")
            or run.get("program_kind") not in (None, "steps", "python")
            or run.get("keep") or run.get("code") == 3006 or run.get("stop_unconfirmed")
            or (run.get("status") in ("FAILED", "CANCELED") and run.get("stop_confirmed") is False)
            or EXPERIMENT.search(run.get("name", ""))):
        return None
    if mode == "manual":
        return "manual_ok" if run["status"] == "SUCCEEDED" else "manual_other"
    return mode


def plan(db, keep, now):
    """只检查终态。遇到仍在写入的任务，整轮顺延。"""
    blocked = set(keep)
    for key, kind, raw in db.execute("SELECT run_id,kind,document FROM events"):
        if kind == "stop" and json.loads(raw).get("confirmed") is not True:
            blocked.add(key)
    for key, raw in db.execute("SELECT id,document FROM snapshots"):
        doc = json.loads(raw).get("snapshot", {})
        if doc.get("kind") == "ab" or EXPERIMENT.search(doc.get("name", "")):
            blocked.add(key)
    candidates = {}
    for key, raw in db.execute("SELECT id,document FROM runs"):
        run = json.loads(raw)
        if run.get("status") not in FINAL:
            return None
        if key in blocked or run.get("run_id") != key:
            continue
        bucket = category(run)
        if not bucket:
            continue
        try:
            start, end = (datetime.fromisoformat(run[field]) for field in ("started_at", "finished_at"))
            if start <= end < now - timedelta(days=DAYS[bucket]):
                candidates[key] = bucket
        except (TypeError, KeyError, ValueError, OverflowError):
            continue  # 时间缺失、无时区或无效，保留原记录。
    if candidates:
        for key, raw in db.execute("SELECT run_id,document FROM steps"):
            step = json.loads(raw)
            if step.get("status") not in FINAL:
                return None
            if (step.get("capture") or "ab_sample" in step or step.get("code") == 3006
                    or step.get("run_id") != key or step.get("stop_unconfirmed")):
                candidates.pop(key, None)
    return candidates


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def verify_db(db):
    if db.execute("PRAGMA integrity_check").fetchall() != [("ok",)]:
        raise RuntimeError("实机历史库完整性检查失败")


def verified(folder):
    """仅轮换本工具生成、文件集合完整且内容未被修改的备份。额外文件也视为保留标记。"""
    if not MANAGED.fullmatch(folder.name) or folder.is_symlink() or not folder.is_dir():
        return False
    try:
        files = list(folder.rglob("*"))
        if any(f.is_symlink() for f in files) or (folder / "KEEP").exists():
            return False
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
        actual = {p.relative_to(folder).as_posix(): digest(p)
                  for p in files if p.is_file() and p != folder / "manifest.json"}
        return (manifest.get("format") == "pi_arm.history.v1" and manifest.get("id") == folder.name
                and DATABASE in actual and manifest.get("sha256") == actual)
    except (OSError, ValueError, AttributeError):
        return False


def rotate(current, release):
    parent = current.parent
    group = "release-" if release else "auto-"
    folders = sorted((p for p in parent.iterdir() if p.name.startswith(group) and MANAGED.fullmatch(p.name)),
                     key=lambda p: (p == current, p.name.rsplit("-", 1)[1]), reverse=True)
    retained = set()
    for folder in folders:
        if not verified(folder):
            continue
        key = folder.name.split("-")[1] if release else folder.name
        if len(retained) < RETAIN and key not in retained:
            retained.add(key)
        else:
            shutil.rmtree(folder)


def backup(db, root, release):
    """在线备份含 WAL 已提交内容。部署快照还包含实机零点、点位与标定资料。"""
    parent = root / "backups" / "history"
    if parent.resolve() != parent:
        raise ValueError("备份路径不能重定向")
    parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    prefix = f"release-{release}" if release else "auto"
    name = prefix + "-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    target = parent / name
    stage = Path(tempfile.mkdtemp(dir=parent, prefix=".pending-"))
    try:
        with closing(sqlite3.connect(stage / DATABASE)) as copy:
            db.backup(copy, pages=256)
            copy.execute("PRAGMA journal_mode=DELETE")
            verify_db(copy)
        if release:
            items = [root / "points-real.json", root / "points-real.json.v0.5.bak"]
            items.extend(root.glob("software-zero-*.yaml"))
            for directory in (root / "kinematics", root / "calibration"):
                if directory.is_symlink():
                    raise ValueError("标定目录不能重定向")
                items.extend(directory.rglob("*"))
            for p in items:
                if p.is_symlink():
                    raise ValueError("现场文件不能重定向")
                if p.is_file():
                    dest = stage / p.relative_to(root)
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(p, dest)
                    if digest(dest) != digest(p):
                        raise RuntimeError("备份期间现场文件已变化")
        hashes = {p.relative_to(stage).as_posix(): digest(p) for p in stage.rglob("*") if p.is_file()}
        manifest = dict(format="pi_arm.history.v1", id=name, sha256=hashes)
        (stage / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        stage.rename(target)
        if not verified(target):
            raise RuntimeError("备份校验失败，取消清理")
        return target
    finally:
        if stage.exists():
            shutil.rmtree(stage)


def maintain(root, *, apply=False, release=None, now=None):
    if release is not None and not RELEASE.fullmatch(release):
        raise ValueError("无效部署版本")
    root = root.expanduser().absolute()
    path = root / DATABASE
    if not path.is_file() or path.resolve() != path:
        raise ValueError("需要既有本地实机数据库")
    uri = path.as_uri() + ("?mode=rw" if apply else "?mode=ro")
    with closing(sqlite3.connect(uri, uri=True, timeout=0.25, isolation_level=None)) as db:
        db.execute("PRAGMA synchronous=FULL")
        version = db.execute("PRAGMA data_version").fetchone()
        keep = keep_ids(root)
        selected = plan(db, keep, now or datetime.now(timezone.utc))
        if selected is None:
            return {"state": "busy", "deleted": 0}
        result = dict(state="preview" if not apply else "unchanged",
                      eligible=dict(Counter(selected.values())), deleted=0)
        if not apply or (not selected and not release):
            return result
        snapshot = backup(db, root, release)
        result.update(backup=str(snapshot), state="backed_up")
        if selected:
            db.execute("CREATE TEMP TABLE expired(id TEXT PRIMARY KEY)")
            db.executemany("INSERT INTO expired VALUES(?)", ((k,) for k in selected))
            # 备份、校验和筛选都在写锁外。其他连接写入或保护名单变化时整轮顺延。
            with db:
                db.execute("BEGIN IMMEDIATE")
                if version != db.execute("PRAGMA data_version").fetchone() or keep != keep_ids(root):
                    return dict(result, state="changed")
                counts = {}
                for table, key in (("events", "run_id"), ("steps", "run_id"),
                                   ("snapshots", "id"), ("runs", "id")):
                    counts[table] = db.execute(
                        f"DELETE FROM {table} WHERE {key} IN (SELECT id FROM expired)"
                    ).rowcount
                if counts["runs"] != len(selected):
                    raise RuntimeError("计划与实际行数不符")
                # requests 保留原请求及受理结果，避免旧请求重复派发。
            result.update(state="cleaned", deleted=counts["runs"], rows=counts)
        rotate(snapshot, release)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=ROOT, help="实机数据目录")
    parser.add_argument("--apply", action="store_true", help="先备份并校验，再清理过期记录")
    parser.add_argument("--release", help="部署版本，如 V0.73。与 --apply 一起使用时保存完整部署备份")
    options = parser.parse_args()
    result = maintain(options.data_dir, apply=options.apply, release=options.release)
    print(json.dumps(result, ensure_ascii=False))
    return 75 if result["state"] in ("busy", "changed") else 0


if __name__ == "__main__":
    raise SystemExit(main())
