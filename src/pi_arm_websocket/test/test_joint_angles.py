"""旧版点位和步骤只在读取单级角时换算一次。"""
from copy import deepcopy
import json

import pytest

from pi_arm_websocket.joint_angles import point_archive, program_archive
from pi_arm_websocket.points import PointStore

SINGLE = [5, 20, -85.6, -12, 28, 7]
TOTAL = [5, 20, -171.2, -24, 56, 7]


def point():
    return dict(id="A", name="A", kind="joint", units="deg", revision=4, values=SINGLE.copy(),
                joint_angles_deg=SINGLE.copy(), pose_mm_deg=[10, 20, 30, 40, 50, 60],
                base_frame="base_link", tool_frame="tool0")


def test_existing_point_and_import_roundtrip(tmp_path):
    old = dict(schema_version=1, revision=8, points=[point()])
    store = PointStore(tmp_path / "points.json")
    store.path.write_text(json.dumps(old))
    updated = store.list()
    assert updated == dict(schema_version=2, revision=8, points=[
        dict(point(), values=TOTAL, joint_angles_deg=TOTAL)])
    assert point_archive(updated) == updated
    assert json.loads(store.path.read_text()) == old
    for version in (old, updated):
        other = PointStore(tmp_path / f"import-{version['schema_version']}.json")
        assert other.import_points(version, 0)["valid"]
        other.import_points(version, 0, commit=True)
        assert other.list()["points"][0]["values"] == TOTAL
    assert old["points"][0] == point()


def test_cartesian_point_keeps_pose_and_changes_only_joint_snapshot():
    data = dict(point(), kind="cartesian", units="mm,deg")
    new = point_archive(dict(schema_version=1, points=[data]))["points"][0]
    assert new == dict(data, joint_angles_deg=TOTAL)


def test_repeat_targets_snapshots_and_references():
    steps = [dict(type="movej", params=dict(target=SINGLE.copy())),
             dict(type="move", params=dict(targets=SINGLE.copy())),
             dict(type="movel", params=dict(target=SINGLE.copy())),
             dict(type="movej", point_id="A", point_snapshot=point())]
    old = dict(schema_version=1, steps=[dict(type="repeat", count=2, steps=steps)],
               ab_config=dict(start=point(), target=point()))
    before = deepcopy(old)
    new = program_archive(old)
    a, b, c, d = new["steps"][0]["steps"]
    assert a["params"]["target"] == b["params"]["targets"] == TOTAL
    assert c == steps[2]
    assert d["point_id"] == "A" and d["point_snapshot"]["values"] == TOTAL
    assert all(p["values"] == TOTAL for p in new["ab_config"].values())
    assert old == before and new["schema_version"] == 2 and program_archive(new) == new
    old.pop("schema_version")
    assert program_archive(old, stored=True) == new
    assert program_archive(old)["steps"] == old["steps"]


@pytest.mark.parametrize("bad", [True, float("nan"), 1e308])
def test_invalid_old_angle(bad):
    old = point()
    old["values"][2] = bad
    with pytest.raises(ValueError):
        point_archive(dict(schema_version=1, points=[old]))
