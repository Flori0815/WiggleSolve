"""Python API of the native core (the engine itself is tested in Rust)."""
import json
import math
from pathlib import Path

import pytest

import wigglesolve as ws

ROOT = Path(__file__).resolve().parents[3]
DEMOS = ROOT / "demos"
DEG = math.pi / 180


def flap():
    return ws.Mechanism.load(DEMOS / "dropped_hinge_flap.json")


def test_load_and_describe():
    m = flap()
    assert m.name.startswith("Dropped-Hinge Flap")
    assert m.actuator_ids() == ["gra_1", "gra_2"]
    assert m.actuator_limits("gra_1") == pytest.approx((0, 60 * DEG))
    assert "flap_split_rot" in m.joint_ids()
    assert "wing" in m.body_ids()
    assert len(m.node_transform("hinge_1")) == 16
    assert "Mechanism(name=" in repr(m)


def test_simulation_lifecycle_and_driving():
    m = flap()
    ref = m.node_position("flap_1_lug")
    r = m.start_simulation()
    assert isinstance(r, ws.SolveResult) and r and r.converged and r.error is None
    assert m.is_simulating
    assert m.drive("gra_1", 30 * DEG)
    assert m.actuator_value("gra_1") == pytest.approx(30 * DEG)
    assert m.joint_value("flap_split_rot") > 10 * DEG
    assert m.drive_to({"gra_1": 40 * DEG, "gra_2": 40 * DEG})
    assert abs(m.joint_value("flap_split_rot")) < 0.05 * DEG
    m.stop_simulation()
    assert not m.is_simulating
    assert m.node_position("flap_1_lug") == pytest.approx(ref)


def test_jam_reports_limiting_joints():
    m = flap()
    m.start_simulation()
    m.drive("gra_2", 0)
    r = m.drive_to({"gra_1": 60 * DEG, "gra_2": 0})
    assert r.converged or r.joints_at_limit  # either way the result says so
    assert "SolveResult(" in repr(r)


def test_groups_and_poses():
    m = ws.Mechanism.load(DEMOS / "widebody_wing.json")
    groups = m.actuator_groups()
    assert list(groups) == ["Leading edge", "Flaps", "Flaperon", "Aileron", "Spoilers"]
    m.start_simulation()
    assert m.drive_group("Spoilers", 1)
    assert m.group_fraction("Spoilers") == pytest.approx(1)
    name = m.capture_pose()
    assert name == "Pose 1" and m.pose_names() == ["Pose 1"]
    assert m.rename_pose("Pose 1", "Speedbrakes")
    assert m.pose_values("Speedbrakes")["spoiler1_actuator"] > 0
    assert m.blend_poses("Speedbrakes", "Neutral", 1)
    assert m.group_fraction("Spoilers") == pytest.approx(0, abs=1e-9)
    m.remove_pose("Speedbrakes")
    assert m.pose_names() == []


def test_json_round_trip():
    m = flap()
    m.capture_pose("Up")
    again = ws.Mechanism.from_json(m.to_json())
    assert again.pose_names() == ["Up"]
    assert json.loads(again.to_json())["name"] == m.name


def test_errors():
    with pytest.raises(ws.DefinitionError, match="missing field `system`"):
        ws.Mechanism.from_json('{"name": "x", "description": "", "actuators": [], "sequence": []}')
    assert issubclass(ws.DefinitionError, ValueError)
    with pytest.raises(KeyError, match="nope"):
        flap().drive("nope", 1)
    with pytest.raises(KeyError):
        flap().node_position("nope")
    with pytest.raises(OSError):
        ws.Mechanism.load(DEMOS / "missing.json")


def test_validate():
    assert ws.validate((DEMOS / "periscope.json").read_text()) == []
    issues = ws.validate('{"name": 1}')
    assert len(issues) == 1 and issues[0].startswith("[name]")


def test_comparator():
    m = flap()
    cmp = ws.SolverComparator(m)
    c = cmp.update(m, m.start_simulation())
    assert c["verdict"] == "agree"
    c = cmp.update(m, m.drive("gra_1", 20 * DEG))
    assert c["verdict"] == "agree" and c["tree"]["mobility"] == 0
    assert len(c["solution"]["bodies"]["flap_1"]) == 16 and len(c["solution"]["nodes"]["flap_1_lug"]) == 3
    assert set(c) >= {"tolerance", "allowedDeviation", "maxDeviation", "rmsDeviation", "bodies", "solution"}


def test_joint_frames():
    frames = flap().joint_frames()
    assert {"jointId": "gra_1", "type": "revolute", "axis": [0, 0, 1], "pivotNode": "gra_1_axis", "role": "actuator"} in frames


def test_generated_demos_match_files():
    for file, text in ws.generated_demos().items():
        assert (DEMOS / file).read_text() == text
    assert ws.__version__
