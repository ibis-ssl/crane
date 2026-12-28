"""対戦の集計で、使えない試合が混ざらないことを固定する."""

from __future__ import annotations

import json
import re

import pytest
from scipy import stats
from summarize_matches import (
    Match,
    add_missing,
    collect_metrics,
    difference,
    find_baseline,
    find_changed_images,
    group_by_condition,
    load_matches,
    record_of,
    render,
)


def make_match(ours=0, theirs=0, *, completed=True, tag="match-x", number=1, **events):
    meta = {
        "id": f"a-{number}",
        "minutes": 10,
        "run_url": "https://example.com/1",
        "condition": {
            "key": "a",
            "name": "名前",
            "sha": "",
            "crane_tag": tag,
            "opponent": "tigers",
        },
        "images": {"sumatra:latest": "sha256:1"},
    }
    team = {"yellow_cards": 0, "events": {}}
    result = {
        "completed": completed,
        "note": "" if completed else "残り 10 秒",
        "ours": {**team, "score": ours, "events": events},
        "theirs": {**team, "score": theirs},
    }
    return Match(meta, result)


def test_excludes_incomplete_and_missing_matches():
    missing = make_match()
    missing.result = None
    matches = [make_match(2, 1), make_match(0, 9, completed=False), missing]
    (condition,) = group_by_condition(matches)
    assert record_of(condition) == (1, 0, 0)
    assert collect_metrics([condition])["失点"] == [[1]]
    text = render([condition], matches)
    assert "1 / 3" in text
    assert "2 試合は、集計から除きました" in text


def test_counts_fouls_but_not_progress_events():
    matches = [
        make_match(BOT_CRASH_UNIQUE=3, GOAL=1, PLACEMENT_SUCCEEDED=5),
        make_match(NEW_EVENT=1),
    ]
    metrics = collect_metrics(group_by_condition(matches))
    assert metrics["ibis: 衝突"] == [[3, 0]]
    assert metrics["ibis: NEW_EVENT"] == [[0, 1]]
    assert not any("GOAL" in k or "PLACEMENT" in k for k in metrics)


def test_groups_by_image_and_reports_changed_digest():
    matches = [make_match(), make_match(), make_match(tag="match-y")]
    matches[1].meta["images"] = {"sumatra:latest": "sha256:2"}
    assert [len(c.matches) for c in group_by_condition(matches)] == [2, 1]
    assert find_changed_images(matches) == {"sumatra:latest": ["sha256:1", "sha256:2"]}


def test_match_with_stopped_service_is_excluded():
    matches = [make_match(1, 0), make_match(5, 0)]
    matches[1].meta["stopped"] = ["cm4-sim"]
    (condition,) = group_by_condition(matches)
    assert collect_metrics([condition])["得点"] == [[1]]
    assert "途中で停止: cm4-sim" in render([condition], matches)


def test_different_harness_is_not_mixed():
    matches = [make_match(), make_match()]
    matches[0].meta["harness"], matches[1].meta["harness"] = "x", "y"
    assert len(group_by_condition(matches)) == 2


def test_different_opponent_is_not_mixed():
    matches = [make_match(number=1), make_match(number=2)]
    matches[1].meta["condition"]["opponent"] = "other"
    conditions = group_by_condition(matches)
    assert len(conditions) == 2
    assert "相手: other, tigers" in render(conditions, matches)


def test_no_difference_between_opponents():
    matches = [make_match(tag=t, number=i) for i, t in enumerate("xyz")]
    for match in matches:
        match.meta["condition"]["name"] = match.meta["condition"]["crane_tag"]
    matches[2].meta["condition"]["opponent"] = "other"
    conditions = group_by_condition(matches)
    text = render(conditions, matches, find_baseline(conditions, "x"))
    assert "y の差" in text
    assert "z の差" not in text


def test_no_difference_between_opponent_versions():
    matches = [make_match(tag=t, number=i) for i, t in enumerate("xyz")]
    for match, version in zip(matches, "112", strict=True):
        match.meta["condition"].update(
            name=match.meta["condition"]["crane_tag"],
            opponent="crane",
            opponent_crane_tag="match-" + version * 40,
        )
    conditions = group_by_condition(matches)
    text = render(conditions, matches, find_baseline(conditions, "x"))
    assert "crane match-111111111, crane match-222222222" in text
    assert "y の差" in text
    assert "z の差" not in text


def test_old_result_without_opponent_is_against_tigers(tmp_path):
    meta = make_match().meta
    del meta["condition"]["opponent"]
    (tmp_path / "match_meta.json").write_text(json.dumps(meta))
    assert load_matches([tmp_path])[0].meta["condition"]["opponent"] == "tigers"


def test_different_duration_is_not_mixed():
    matches = [make_match(), make_match()]
    matches[1].meta["minutes"] = 5
    assert len(group_by_condition(matches)) == 2


def test_no_valid_match_still_renders():
    matches = [make_match(completed=False)]
    assert "0 / 1" in render(group_by_condition(matches), matches)
    assert "1 つもありません" in render([], [])


def test_lost_match_is_reported():
    planned = [make_match(number=n).meta for n in (1, 2)]
    del planned[0]["run_url"], planned[0]["images"]
    found = make_match(1, 0, number=2)
    found.meta["harness"] = "x"
    matches = add_missing([found], planned)
    text = render(group_by_condition(matches), matches)
    assert "1 / 2" in text
    assert "⚠ 結果なし" in text


def test_loads_result_next_to_meta(tmp_path):
    match = make_match(1, 0)
    for name in ("x", "y"):
        (tmp_path / name).mkdir()
        (tmp_path / name / "match_meta.json").write_text(json.dumps(match.meta))
    (tmp_path / "x" / "match_result.json").write_text(json.dumps(match.result))
    assert [m.is_valid for m in load_matches([tmp_path])] == [True, False]


@pytest.mark.parametrize(
    ("a", "b"), [([1, 2, 4, 2, 0, 3], [0, 1, 0, 2, 1, 0]), ([5, 5], [1, 2, 9])]
)
def test_interval_matches_scipy(a, b):
    ci = stats.ttest_ind(a, b, equal_var=False).confidence_interval(0.95)
    low, high = re.search(r"（(.+)〜(.+)）", difference(a, b)).groups()
    assert float(low) == pytest.approx(ci.low, abs=0.006)
    assert float(high) == pytest.approx(ci.high, abs=0.006)


def test_no_interval_without_enough_information():
    assert difference([2], [1, 3]) == "+0.00"
    assert difference([2, 2], [1, 1]) == "+1.00"
    assert difference([], [1]) == "–"


def test_compares_against_baseline_condition():
    matches = [
        make_match(3, 0),
        make_match(1, 0),
        make_match(tag="y"),
        make_match(tag="y"),
    ]
    for m in matches[2:]:
        m.meta["condition"].update(key="b", name="変更前")
    conditions = group_by_condition(matches)
    baseline = find_baseline(conditions, None)
    assert baseline.info["name"] == "変更前"
    assert find_baseline(conditions, "y") is baseline
    text = render(conditions, matches, baseline)
    assert "| 得点 | 2.00 | 0.00 | +2.00（" in text
    assert "参考値" not in text

    matches[0].meta["images"] = {"sumatra:latest": "sha256:2"}
    matches.append(make_match(9, 9, completed=False))
    conditions = group_by_condition(matches)
    text = render(conditions, matches, find_baseline(conditions, None))
    assert "| 得点 | 2.00 | 0.00 | +2.00 |" in text
    assert "参考値" in text
