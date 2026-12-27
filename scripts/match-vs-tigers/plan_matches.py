#!/usr/bin/env python3
"""対戦CIの入力（環境変数）を検証し、ビルドと試合の一覧を GITHUB_OUTPUT に書く。

入力が空の項目は既定値にする。develop への push と定期実行は、ほとんどの入力を渡さない。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from collections.abc import Mapping
from pathlib import Path

# GitHub Actions の matrix は 256 ジョブまで
MAX_MATRIX_JOBS = 256
IMAGE_TAG_PATTERN = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,127}")


class PlanError(ValueError):
    """入力の誤り。メッセージをそのまま利用者に見せる。"""


def read_int(
    env: Mapping[str, str], name: str, default: int, low: int, high: int
) -> int:
    text = env.get(name, "").strip()
    if not text:
        return default
    # int() は "1_0" や全角数字も受け付ける
    if not re.fullmatch(r"[0-9]+", text) or not low <= int(text) <= high:
        raise PlanError(
            f"{name.lower()} は {low}〜{high} の整数で指定してください: {text!r}"
        )
    return int(text)


def read_tag(env: Mapping[str, str], name: str) -> str:
    tag = env.get(name, "").strip()
    if tag and not IMAGE_TAG_PATTERN.fullmatch(tag):
        raise PlanError(
            f"{name.lower()} はイメージのタグだけを指定してください: {tag!r}"
        )
    return tag


def make_plan(env: Mapping[str, str]) -> dict:
    matches = read_int(env, "MATCHES", 1, 1, MAX_MATRIX_JOBS)
    minutes = read_int(env, "MATCH_DURATION", 5, 1, 60)
    head_sha = env["HEAD_SHA"]
    image_tag = read_tag(env, "CRANE_IMAGE_TAG")

    condition = {
        "key": "a",
        "name": env.get("LABEL", "").strip() or env.get("REF_NAME", "") or head_sha[:9],
        # 既存のイメージを指定したときは、どのコミットのものかを決められない
        "sha": "" if image_tag else head_sha,
        "crane_tag": image_tag or f"match-{head_sha}",
    }
    conditions = [condition]
    width = len(str(matches))
    return {
        "builds": sorted({c["sha"] for c in conditions if c["sha"]}),
        "matches": [
            {
                "id": f"{c['key']}-{number:0{width}d}",
                "minutes": minutes,
                "condition": c,
            }
            for number in range(1, matches + 1)
            for c in conditions
        ],
        "max_parallel": read_int(env, "MAX_PARALLEL", 10, 1, MAX_MATRIX_JOBS),
        "rosbag_retention_days": read_int(env, "ROSBAG_RETENTION_DAYS", 14, 0, 90),
        "half_duration": f"{minutes // 2}m{minutes % 2 * 30}s",
        # 試合は POST_GAME で終わる。これは進行が止まったときの上限（実時間）。
        # 試合の時計は停止中とボール配置中に進まないので、公称より長くかかる。
        "match_max_duration": minutes * 60 * 25 // 10,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="計画を JSON で書き出す先")
    args = parser.parse_args()
    try:
        plan = make_plan(os.environ)
    except PlanError as e:
        print(f"::error::{e}")
        return 1
    text = json.dumps(plan, ensure_ascii=False, indent=2)
    print(text)
    if args.output:
        args.output.write_text(text, encoding="utf-8")
    with open(os.environ["GITHUB_OUTPUT"], "a", encoding="utf-8") as f:
        for key, value in plan.items():
            text = value if isinstance(value, str) else json.dumps(value)
            f.write(f"{key}={text}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
