"""対戦CIの入力の解釈を固定する."""

from __future__ import annotations

import plan_matches
import pytest
from plan_matches import PlanError, make_plan

BASE = {"HEAD_SHA": "a" * 40, "REF_NAME": "develop"}


def test_empty_inputs_keep_single_short_match():
    """定期実行は入力を渡さない。1 試合・5 分のまま変えない."""
    plan = make_plan({**BASE, "MATCHES": "", "MATCH_DURATION": ""})
    assert [m["id"] for m in plan["matches"]] == ["a-1"]
    assert plan["half_duration"] == "2m30s"
    assert plan["match_max_duration"] == 750
    assert plan["builds"] == ["a" * 40]
    assert plan["rosbag_retention_days"] == 14


def test_existing_image_is_not_built():
    plan = make_plan({**BASE, "CRANE_IMAGE_TAG": "scenario-abc"})
    assert plan["builds"] == []
    assert plan["matches"][0]["condition"]["crane_tag"] == "scenario-abc"


def test_builds_once_for_many_matches():
    plan = make_plan({**BASE, "MATCHES": "10", "LABEL": "試し"})
    assert plan["builds"] == ["a" * 40]
    ids = [m["id"] for m in plan["matches"]]
    assert ids[0] == "a-01"
    assert len(set(ids)) == 10
    assert plan["matches"][0]["condition"]["name"] == "試し"


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("MATCHES", "0"),
        ("MATCHES", "257"),
        ("MATCHES", "x"),
        ("MATCHES", "-1"),
        ("MATCH_DURATION", "2.5"),
        ("ROSBAG_RETENTION_DAYS", "91"),
        ("CRANE_IMAGE_TAG", "ghcr.io/ibis-ssl/crane:x"),
        ("CRANE_IMAGE_TAG", "x\ny=1"),
        ("OPPONENT", "unknown"),
        ("OPPONENT", "../opponents/tigers"),
        ("OPPONENT_REF", "develop"),  # 相手が crane のときだけ使える
        ("ROBOT_MODEL", "orion9"),
        ("CM4_SIM_TAG", "a b"),
        ("CRANE_LAUNCH_ARGS", "planner=x"),
        ("CRANE_LAUNCH_ARGS", "sim:=false"),
        ("CRANE_LAUNCH_ARGS", "max_vel:=3 sim_port_offset:=1000"),
        ("BASELINE_OVERRIDES", "crane_launch_args=team:=ibis-blue"),
        ("BASELINE_OVERRIDES", "typo=1"),
        ("BASELINE_OVERRIDES", "opponent=tigers"),
        ("BASELINE_OVERRIDES", "robot_model"),
        ("BASELINE_OVERRIDES", "robot_model=legacy;robot_model=orion8"),
        # 変更側と同じ条件になる
        ("BASELINE_OVERRIDES", "robot_model="),
        ("BASELINE_OVERRIDES", "robot_model=orion"),
    ],
)
def test_rejects_invalid_values(name, value):
    with pytest.raises(PlanError):
        make_plan({**BASE, name: value})


def conditions_of(plan):
    return [m["condition"] for m in plan["matches"]]


def test_compares_with_ref_and_alternates_conditions():
    plan = make_plan(
        {**BASE, "MATCHES": "2", "BASELINE_REF": "main", "CM4_SIM_ARGS": "--seed 1"},
        resolve=lambda ref: {"main": "b" * 40}[ref],
    )
    assert [m["id"] for m in plan["matches"]] == ["a-1", "b-1", "a-2", "b-2"]
    assert plan["builds"] == ["a" * 40, "b" * 40]
    candidate, baseline, *_ = conditions_of(plan)
    assert baseline["crane_tag"] == "match-" + "b" * 40
    assert baseline["cm4_sim_args"] == candidate["cm4_sim_args"] == "--seed 1"


def test_both_conditions_play_same_opponent(tmp_path, monkeypatch):
    for name in ("tigers", "other"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "compose.yaml").touch()
    monkeypatch.setattr(plan_matches, "OPPONENTS_DIR", tmp_path)
    env = {**BASE, "BASELINE_OVERRIDES": "robot_model=legacy"}
    for value, expected in (("", "tigers"), ("other", "other")):
        plan = make_plan({**env, "OPPONENT": value})
        assert [c["opponent"] for c in conditions_of(plan)] == [expected] * 2


@pytest.mark.parametrize(
    ("ref", "sha"), [("", "d" * 40), ("feat/x", "e" * 40), ("same", "a" * 40)]
)
def test_opponent_crane_is_built_and_shared_by_both_conditions(ref, sha):
    refs = {"develop": "d" * 40, "feat/x": "e" * 40, "same": "a" * 40, "old": "b" * 40}
    env = {**BASE, "OPPONENT": "crane", "OPPONENT_REF": ref, "BASELINE_REF": "old"}
    plan = make_plan(env, resolve=refs.__getitem__)
    assert plan["builds"] == sorted({"a" * 40, "b" * 40, sha})
    assert [c["opponent_crane_tag"] for c in conditions_of(plan)] == [
        f"match-{sha}"
    ] * 2


def test_other_opponents_have_no_crane_tag():
    """キーを足すと、以前の結果と別の条件になってしまう."""
    (condition,) = conditions_of(make_plan(BASE))
    assert "opponent_crane_tag" not in condition


def test_overrides_only_change_listed_settings():
    plan = make_plan(
        {
            **BASE,
            "CRANE_LAUNCH_ARGS": "planner:=x  max_vel:=3",
            "CM4_SIM_ARGS": "--seed 1",
            "BASELINE_OVERRIDES": "crane_launch_args=planner:=y; robot_model=legacy",
        }
    )
    candidate, baseline = conditions_of(plan)
    assert plan["builds"] == ["a" * 40]
    assert candidate["crane_launch_args"] == "planner:=x max_vel:=3"
    assert baseline["crane_launch_args"] == "planner:=y"
    assert baseline["robot_model"] == "legacy"
    assert baseline["cm4_sim_args"] == "--seed 1"


def test_empty_override_restores_default():
    plan = make_plan(
        {
            **BASE,
            "CRANE_LAUNCH_ARGS": "a:=1",
            "BASELINE_OVERRIDES": "crane_launch_args=",
        }
    )
    assert [c["crane_launch_args"] for c in conditions_of(plan)] == ["a:=1", ""]


def test_compares_existing_images():
    env = {**BASE, "CRANE_IMAGE_TAG": "x", "BASELINE_OVERRIDES": "crane_image_tag=y"}
    plan = make_plan(env)
    assert plan["builds"] == []
    assert [c["crane_tag"] for c in conditions_of(plan)] == ["x", "y"]
    with pytest.raises(PlanError):
        make_plan({**env, "BASELINE_REF": "main"}, resolve=lambda _: "b" * 40)


def test_same_commit_as_baseline_is_rejected():
    with pytest.raises(PlanError):
        make_plan({**BASE, "BASELINE_REF": "x"}, resolve=lambda _: "a" * 40)


def test_total_matches_fit_in_matrix():
    env = {**BASE, "MATCHES": "129", "BASELINE_REF": "x"}
    with pytest.raises(PlanError):
        make_plan(env, resolve=lambda _: "b" * 40)


def test_unknown_ref_is_rejected():
    for ref in ("no-such-ref-xyz", "--all"):
        with pytest.raises(PlanError):
            make_plan({**BASE, "BASELINE_REF": ref})
