#!/usr/bin/env python3
"""対戦CIの結果をまとめて、Markdown と JSON に出す。

使用方法:
  ./scripts/match/summarize_matches.py <結果のディレクトリ>...

ディレクトリの下から match_meta.json を探し、同じ場所の match_result.json と組にする。
別々の実行の結果も `gh run download <run-id> -p 'match-result-*' -D <dir>` で落として並べれば、
同じイメージ・同じ設定の試合を 1 つの条件としてまとめる。

比較対象があれば、差と 95% 区間（試合を 1 標本とした Welch の t 検定の区間）も出す。scipy が要る。
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import Counter
from dataclasses import dataclass, field
from itertools import chain
from pathlib import Path

# 反則ではなく、試合の進行を表すイベント
PROGRESS_EVENTS = {
    "GOAL",
    "POSSIBLE_GOAL",
    "INVALID_GOAL",
    "PLACEMENT_SUCCEEDED",
}
EVENT_NAMES = {
    "BOT_KICKED_BALL_TOO_FAST": "球速超過",
    "BOT_CRASH_UNIQUE": "衝突",
    "BOT_CRASH_DRAWN": "衝突（両成敗）",
    "BALL_LEFT_FIELD_TOUCH_LINE": "タッチラインから出した",
    "BALL_LEFT_FIELD_GOAL_LINE": "ゴールラインから出した",
    "PLACEMENT_FAILED": "ボール配置の失敗",
    "MULTIPLE_FOULS": "反則の累積",
    "KEEPER_HELD_BALL": "キーパーの保持",
    "DEFENDER_TOO_CLOSE_TO_KICK_POINT": "再開時に近づきすぎ",
    "ATTACKER_TOO_CLOSE_TO_DEFENSE_AREA": "再開時に相手エリアへ近づきすぎ",
    "ATTACKER_DOUBLE_TOUCHED_BALL": "二度触り",
    "ATTACKER_TOUCHED_BALL_IN_DEFENSE_AREA": "相手エリア内で球に接触",
    "DEFENDER_IN_DEFENSE_AREA": "自陣エリアへの侵入",
    "BOT_DRIBBLED_BALL_TOO_FAR": "長すぎるドリブル",
    "BOT_TOO_FAST_IN_STOP": "停止中の速度超過",
    "BOT_INTERFERED_PLACEMENT": "ボール配置の妨害",
}


@dataclass
class Match:
    meta: dict
    result: dict | None

    @property
    def is_valid(self) -> bool:
        return (
            self.result is not None
            and self.result["completed"]
            and not self.meta.get("stopped")
        )


@dataclass
class Condition:
    info: dict
    matches: list[Match] = field(default_factory=list)

    @property
    def valid(self) -> list[Match]:
        return [m for m in self.matches if m.is_valid]


def load_matches(directories: list[Path]) -> list[Match]:
    matches = []
    for directory in directories:
        for path in sorted(directory.rglob("match_meta.json")):
            result_path = path.with_name("match_result.json")
            meta = json.loads(path.read_text(encoding="utf-8"))
            # 相手を選べるようになる前の結果は、すべて TIGERs との対戦
            meta["condition"].setdefault("opponent", "tigers")
            matches.append(
                Match(
                    meta,
                    json.loads(result_path.read_text(encoding="utf-8"))
                    if result_path.exists()
                    else None,
                )
            )
    return matches


def add_missing(matches: list[Match], planned: list[dict]) -> list[Match]:
    """ランナーごと落ちて何も残らなかった試合を、「結果なし」として加える。"""
    found = {m.meta["id"] for m in matches}
    # 対戦環境は同じ実行の中では同じなので、記録が残った試合から引き継ぐ
    known = {k: m.meta[k] for m in matches for k in ("harness",) if k in m.meta}
    missing = [Match({**known, **p}, None) for p in planned if p["id"] not in found]
    return sorted([*matches, *missing], key=lambda m: m.meta["id"])


def group_by_condition(matches: list[Match]) -> list[Condition]:
    """イメージ・相手・設定・試合時間・対戦環境が同じ試合をまとめる（名前と実行の違いは無視する）。"""
    conditions: dict[str, Condition] = {}
    for match in matches:
        info = match.meta["condition"]
        identity = {k: v for k, v in info.items() if k not in ("key", "name", "sha")}
        identity["minutes"] = match.meta["minutes"]
        identity["harness"] = match.meta.get("harness")
        key = json.dumps(identity, sort_keys=True)
        conditions.setdefault(key, Condition(info)).matches.append(match)
    return list(conditions.values())


def collect_metrics(conditions: list[Condition]) -> dict[str, list[list[float]]]:
    """指標名 -> 条件ごとの、有効な試合の値の一覧。"""
    results = [[m.result for m in c.valid] for c in conditions]
    metrics = {
        "得点": [[r["ours"]["score"] for r in group] for group in results],
        "失点": [[r["theirs"]["score"] for r in group] for group in results],
        "得失点差": [
            [r["ours"]["score"] - r["theirs"]["score"] for r in group]
            for group in results
        ],
    }
    for team, prefix in (("ours", "ibis"), ("theirs", "相手")):
        teams = [[r[team] for r in group] for group in results]
        metrics[f"{prefix}: イエローカード"] = [
            [t["yellow_cards"] for t in group] for group in teams
        ]
        total: Counter = Counter()
        for t in chain.from_iterable(teams):
            total.update(t["events"])
        for event, _ in total.most_common():
            if event not in PROGRESS_EVENTS:
                metrics[f"{prefix}: {EVENT_NAMES.get(event, event)}"] = [
                    [t["events"].get(event, 0) for t in group] for group in teams
                ]
    return metrics


def record_of(condition: Condition) -> tuple[int, int, int]:
    diffs = [
        m.result["ours"]["score"] - m.result["theirs"]["score"] for m in condition.valid
    ]
    return (
        sum(d > 0 for d in diffs),
        sum(d == 0 for d in diffs),
        sum(d < 0 for d in diffs),
    )


def find_changed_images(matches: list[Match]) -> dict[str, list[str]]:
    """同じタグなのに、試合によって中身が違ったイメージ。"""
    digests: dict[str, set[str]] = {}
    for match in matches:
        for image, digest in match.meta.get("images", {}).items():
            if "ssl-log-recorder" in image:  # 記録するだけで、試合には影響しない
                continue
            digests.setdefault(image, set()).add(digest)
    return {k: sorted(v) for k, v in digests.items() if len(v) > 1}


def opponent_of(condition: Condition) -> str:
    """相手の名前。crane 同士の対戦では、相手の版も付ける。"""
    tag = condition.info.get("opponent_crane_tag", "")
    # コミットのハッシュは先頭だけで見分けがつく
    return " ".join(filter(None, (condition.info["opponent"], tag[:15])))


def find_baseline(conditions: list[Condition], name: str | None) -> Condition | None:
    """比較対象。指定がなければ、対戦CIで比較対象として走らせた条件にする。"""
    if name:
        found = [c for c in conditions if name in (c.info["name"], c.info["crane_tag"])]
        if len(found) != 1:
            names = ", ".join(c.info["name"] for c in conditions)
            sys.exit(
                f"--baseline に合う条件が 1 つに決まりません: {name}（条件: {names}）"
            )
        return found[0]
    found = [
        c
        for c in conditions
        if any(m.meta["condition"]["key"] == "b" for m in c.matches)
    ]
    return found[0] if len(found) == 1 and len(conditions) > 1 else None


def difference(
    values: list[float], base: list[float], with_interval: bool = True
) -> str:
    """平均の差と 95% 区間。区間を決められないときは差だけを返す。"""
    if not values or not base:
        return "–"
    diff = statistics.fmean(values) - statistics.fmean(base)
    if not with_interval or min(len(values), len(base)) < 2:
        return f"{diff:+.2f}"
    parts = [statistics.variance(v) / len(v) for v in (values, base)]
    if sum(parts) == 0:
        return f"{diff:+.2f}"

    from scipy.stats import t

    dof = sum(parts) ** 2 / sum(
        p**2 / (len(v) - 1) for p, v in zip(parts, (values, base), strict=True)
    )
    half = t.ppf(0.975, dof) * math.sqrt(sum(parts))
    return f"{diff:+.2f}（{diff - half:+.2f}〜{diff + half:+.2f}）"


def cell(text: object) -> str:
    return str(text).replace("|", "\\|").replace("\n", " ")


def table(rows: list[list[object]]) -> list[str]:
    lines = ["| " + " | ".join(cell(c) for c in row) + " |" for row in rows]
    lines.insert(1, "|" + "---|" * len(rows[0]))
    return lines


def mean(values: list[float]) -> str:
    return f"{statistics.fmean(values):.2f}" if values else "–"


def match_row(match: Match) -> list[object]:
    result = match.result
    if result is None:
        score, state = "–", "⚠ 結果なし"
    else:
        score = f"{result['ours']['score']} - {result['theirs']['score']}"
        state = "完了" if result["completed"] else f"⚠ 未完了（{result['note']}）"
    if match.meta.get("stopped"):
        state += f"、⚠ 途中で停止: {', '.join(match.meta['stopped'])}"
    link = match.meta["id"]
    if "run_url" in match.meta:
        link = f"[{link}]({match.meta['run_url']})"
    return [match.meta["condition"]["name"], link, score, state]


def render(
    conditions: list[Condition], matches: list[Match], baseline: Condition | None = None
) -> str:
    opponents = sorted({opponent_of(c) for c in conditions})
    lines = [f"## 対戦の集計（相手: {', '.join(opponents) or '–'}）", ""]
    if not matches:
        return "\n".join([*lines, "⚠ 試合の結果が 1 つもありません。", ""])

    names = [c.info["name"] for c in conditions]
    invalid = sum(not m.is_valid for m in matches)
    if invalid:
        lines += [
            f"⚠ 未完了・途中停止・結果なしの {invalid} 試合は、集計から除きました。",
            "",
        ]
    for image, digests in find_changed_images(matches).items():
        lines += [
            f"⚠ `{image}` の中身が試合によって違います: {', '.join(digests)}",
            "",
        ]

    records = ["{}勝 {}分 {}敗".format(*record_of(c)) for c in conditions]
    lines += table(
        [
            ["", *names],
            ["有効な試合", *(f"{len(c.valid)} / {len(c.matches)}" for c in conditions)],
            ["勝敗", *records],
        ]
    )
    lines += ["", "### 1 試合あたりの平均", ""]
    header: list[object] = ["指標", *names]
    compared = []
    harnesses = {m.meta["harness"] for m in matches if "harness" in m.meta}
    is_same_environment = len(harnesses) <= 1 and not find_changed_images(matches)
    if baseline:
        if invalid:
            lines += [
                "⚠ 使えた試合だけの差なので、参考値です。不調な試合ほど除かれやすいと、差が偏ります。",
                "失敗したジョブを再実行して試合数を揃え、有効な試合の割合も比べてください。",
                "",
            ]
        if not is_same_environment:
            lines += ["⚠ 対戦環境が試合によって違うので、95% 区間は出しません。", ""]
        base = next(i for i, c in enumerate(conditions) if c is baseline)
        # 相手が違う条件との差は、相手の強さの差が混ざるので出さない
        compared = [
            i
            for i, c in enumerate(conditions)
            if i != base and opponent_of(c) == opponent_of(baseline)
        ]
        header += [f"{names[i]} の差（95% 区間）" for i in compared]
    rows = [header]
    for name, groups in collect_metrics(conditions).items():
        diffs = [
            difference(groups[i], groups[base], is_same_environment) for i in compared
        ]
        rows.append([name, *(mean(values) for values in groups), *diffs])
    lines += table(rows)
    if baseline:
        lines += [
            "",
            (
                f"差は「{baseline.info['name']}」を引いた値。区間が 0 をまたぐ指標は、差があるとは言えません。"
                "指標が多いので、差がなくても 20 個に 1 個ほどは区間が 0 を外れます。"
                "見る指標は、対戦の前に決めてください。"
            ),
        ]
    lines += ["", "<details><summary>試合ごとの結果</summary>", ""]
    lines += table(
        [["条件", "試合", "ibis - 相手", "状態"], *(match_row(m) for m in matches)]
    )
    lines += ["", "</details>", "", "<details><summary>条件の詳細</summary>", ""]
    for condition in conditions:
        info = {**condition.info, "minutes": condition.matches[0].meta["minutes"]}
        lines += ["```json", json.dumps(info, ensure_ascii=False, indent=2), "```", ""]
    lines += ["</details>", ""]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("directories", nargs="+", type=Path)
    parser.add_argument(
        "--plan",
        type=Path,
        help="予定した試合の一覧（plan_matches.py の --output）",
    )
    parser.add_argument(
        "--baseline", help="比較対象の条件の名前か、crane のイメージタグ"
    )
    parser.add_argument("--json", type=Path, help="試合ごとの値を書き出す先")
    args = parser.parse_args()

    matches = load_matches(args.directories)
    if args.plan:
        plan = json.loads(args.plan.read_text(encoding="utf-8"))
        matches = add_missing(matches, plan["matches"])
    conditions = group_by_condition(matches)
    baseline = find_baseline(conditions, args.baseline)
    print(render(conditions, matches, baseline))
    if args.json:
        data = [{"meta": m.meta, "result": m.result} for m in matches]
        args.json.write_text(
            json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
