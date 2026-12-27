"""対戦CIの入力の解釈を固定する."""

from __future__ import annotations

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
    ],
)
def test_rejects_invalid_values(name, value):
    with pytest.raises(PlanError):
        make_plan({**BASE, name: value})
