#!/usr/bin/env python3
"""対戦CIの入力（環境変数）を検証し、ビルドと試合の一覧を GITHUB_OUTPUT に書く。

入力が空の項目は既定値にする。develop への push と定期実行は、ほとんどの入力を渡さない。
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from collections.abc import Callable, Mapping
from pathlib import Path

# GitHub Actions の matrix は 256 ジョブまで
MAX_MATRIX_JOBS = 256
# 対戦相手は、このディレクトリに compose.yaml を置いたもの
OPPONENTS_DIR = Path(__file__).resolve().parents[2] / "docker/match/opponents"
DEFAULT_OPPONENT = "tigers"
# crane 同士の対戦で、相手にする版の既定
DEFAULT_OPPONENT_REF = "develop"
MATCH_TAG_PREFIX = "match-"
# 対戦環境が決める起動引数。変えると、相手のチームやポートと混ざる
RESERVED_LAUNCH_ARGS = ("sim", "sim_port_offset", "team")
ROBOT_MODELS = ("orion", "orion8", "legacy")
# compose に渡す設定。空なら compose の既定値になる
SETTINGS = (
    "robot_model",
    "crane_launch_args",
    "cm4_sim_args",
    "cm4_sim_tag",
    "simulator_cli_tag",
)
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


def check_tag(name: str, tag: str) -> None:
    if tag and not IMAGE_TAG_PATTERN.fullmatch(tag):
        raise PlanError(f"{name} はイメージのタグだけを指定してください: {tag!r}")


def read_opponent(env: Mapping[str, str]) -> str:
    """相手の名前はファイルパスに入るので、登録済みのものだけを通す。"""
    name = env.get("OPPONENT", "").strip() or DEFAULT_OPPONENT
    known = sorted(p.parent.name for p in OPPONENTS_DIR.glob("*/compose.yaml"))
    if name not in known:
        raise PlanError(f"opponent は {' / '.join(known)} から選んでください: {name!r}")
    return name


def read_opponent_settings(
    env: Mapping[str, str], resolve: Callable[[str], str]
) -> dict[str, str]:
    opponent = read_opponent(env)
    ref = env.get("OPPONENT_REF", "").strip()
    if opponent != "crane":
        if ref:
            raise PlanError("opponent_ref は、opponent が crane のときだけ使えます")
        return {"opponent": opponent}
    sha = resolve(ref or DEFAULT_OPPONENT_REF)
    return {"opponent": opponent, "opponent_crane_tag": f"{MATCH_TAG_PREFIX}{sha}"}


def parse_overrides(text: str) -> dict[str, str]:
    """`キー=値; キー=値` を読む。値が空なら、その項目を既定値に戻す。"""
    overrides: dict[str, str] = {}
    allowed = ("crane_image_tag", *SETTINGS)
    for item in filter(None, (part.strip() for part in text.split(";"))):
        key, separator, value = (part.strip() for part in item.partition("="))
        if not separator or key not in allowed:
            raise PlanError(
                f"baseline_overrides は「キー=値」を ; で区切ってください: {item!r}"
                f"（使えるキー: {', '.join(allowed)}）"
            )
        if key in overrides:
            raise PlanError(f"baseline_overrides に {key} が 2 回あります")
        overrides[key] = value
    return overrides


def make_condition(
    key: str, name: str, sha: str, image_tag: str, settings: dict[str, str]
) -> dict:
    check_tag("crane_image_tag", image_tag)
    check_tag("cm4_sim_tag", settings["cm4_sim_tag"])
    check_tag("simulator_cli_tag", settings["simulator_cli_tag"])
    if settings["robot_model"] not in ROBOT_MODELS:
        raise PlanError(
            f"robot_model は {' / '.join(ROBOT_MODELS)} から選んでください: {settings['robot_model']!r}"
        )
    for arg in settings["crane_launch_args"].split():
        if not re.fullmatch(r"[\w.]+:=\S*", arg):
            raise PlanError(
                f"crane_launch_args は「名前:=値」を空白で区切ってください: {arg!r}"
            )
        if (key_name := arg.partition(":=")[0]) in RESERVED_LAUNCH_ARGS:
            raise PlanError(f"crane_launch_args で {key_name} は変えられません")
    return {
        "key": key,
        "name": name,
        # 既存のイメージを指定したときは、どのコミットのものかを決められない
        "sha": "" if image_tag else sha,
        "crane_tag": image_tag or f"{MATCH_TAG_PREFIX}{sha}",
        **settings,
    }


def make_conditions(env: Mapping[str, str], resolve: Callable[[str], str]) -> list:
    def read(name: str) -> str:
        return env.get(name.upper(), "").strip()

    head_sha = env["HEAD_SHA"]
    image_tag = read("crane_image_tag")
    settings = {name: " ".join(read(name).split()) for name in SETTINGS}
    settings["robot_model"] = settings["robot_model"] or ROBOT_MODELS[0]
    # 相手が違うと差を crane の効果として読めないので、baseline_overrides では変えさせない
    settings.update(read_opponent_settings(env, resolve))
    name = read("label") or image_tag or read("ref_name") or head_sha[:9]
    candidate = make_condition("a", name, head_sha, image_tag, settings)

    ref = read("baseline_ref")
    overrides = parse_overrides(read("baseline_overrides"))
    if not ref and not overrides:
        return [candidate]

    # 比較対象は、書かれた項目のほかは変更側と同じにする
    base_name = (
        f"比較対象: {'; '.join(filter(None, (ref, read('baseline_overrides'))))}"
    )
    base_sha = resolve(ref) if ref else head_sha
    base_tag = overrides.pop("crane_image_tag", None)
    if ref and base_tag:
        raise PlanError(
            "baseline_ref と、baseline_overrides の crane_image_tag は同時に使えません"
        )
    if base_tag is None:
        base_tag = "" if ref else image_tag
    base_settings = {**settings, **overrides}
    base_settings["robot_model"] = base_settings["robot_model"] or ROBOT_MODELS[0]
    baseline = make_condition("b", base_name, base_sha, base_tag, base_settings)

    labels = ("key", "name", "sha")
    if all(baseline[k] == v for k, v in candidate.items() if k not in labels):
        raise PlanError("変更側と比較対象が、同じイメージ・同じ設定になっています")
    return [candidate, baseline]


def resolve_ref(ref: str) -> str:
    """ブランチ名・タグ・コミットを SHA にする。ブランチはリモートのものを使う。"""
    for name in (f"refs/remotes/origin/{ref}", ref):
        done = subprocess.run(
            [
                "git",
                "rev-parse",
                "--verify",
                "--quiet",
                "--end-of-options",
                f"{name}^{{commit}}",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if done.returncode == 0:
            return done.stdout.strip()
    raise PlanError(f"ブランチ・タグ・コミットが見つかりません: {ref!r}")


def make_plan(
    env: Mapping[str, str], resolve: Callable[[str], str] = resolve_ref
) -> dict:
    matches = read_int(env, "MATCHES", 1, 1, MAX_MATRIX_JOBS)
    minutes = read_int(env, "MATCH_DURATION", 5, 1, 60)
    conditions = make_conditions(env, resolve)
    if matches * len(conditions) > MAX_MATRIX_JOBS:
        raise PlanError(f"試合は両条件の合計で {MAX_MATRIX_JOBS} 本までです")
    shas = {c["sha"] for c in conditions} | {
        c.get("opponent_crane_tag", "").removeprefix(MATCH_TAG_PREFIX)
        for c in conditions
    }
    width = len(str(matches))
    return {
        "builds": sorted(filter(None, shas)),
        # 条件を交互に並べ、走る時間帯が片方に偏らないようにする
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
