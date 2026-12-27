"""対戦の集計で、使えない試合が混ざらないことを固定する."""

from __future__ import annotations

import json

from summarize_matches import (
    Match,
    add_missing,
    collect_metrics,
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
        "condition": {"key": "a", "name": "名前", "sha": "", "crane_tag": tag},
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
