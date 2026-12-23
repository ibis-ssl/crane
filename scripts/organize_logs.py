#!/usr/bin/env python3
"""以前の場所にある録画を <保存先>/<日本時間の日付>/{rosbag,ssl,duck}/ へ移す."""

import argparse
import datetime as dt
import os
import re
import shutil
import time
from pathlib import Path
from zoneinfo import ZoneInfo

JST = ZoneInfo("Asia/Tokyo")
# 更新がこの秒数以内のものは記録中とみなして移さない
ACTIVE_SEC = 600

BAG = re.compile(r"^rosbag2_(\d{4})_(\d{2})_(\d{2})-")
# 公式ログ・feedback・Duck の標準出力。名前は UTC
SSL = re.compile(r"\.(log\.gz|feedback)(\.partial)?$")
UTC_NAME = re.compile(r"^(\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2})")
DUCK_MCAP = re.compile(r"^(?:match|duck-diagnostics)-(\d{8}T\d{6})\d*Z-")


def jst_date(utc: str, fmt: str) -> str:
    t = dt.datetime.strptime(utc, fmt).replace(tzinfo=dt.UTC)
    return t.astimezone(JST).date().isoformat()


def classify(path: Path) -> tuple[str, str] | None:
    """(日付, 種類) を返す。録画でなければ None."""
    name = path.name
    if path.is_dir():
        m = BAG.match(name)
        return ("-".join(m.groups()), "rosbag") if m else None
    if m := DUCK_MCAP.match(name):
        return jst_date(m[1], "%Y%m%dT%H%M%S"), "duck"
    if name.endswith(".duck.log"):
        kind = "duck"
    elif SSL.search(name):
        kind = "ssl"
    else:
        return None
    if m := UTC_NAME.match(name):
        return jst_date(m[1], "%Y-%m-%d_%H-%M-%S"), kind
    mtime = dt.datetime.fromtimestamp(path.stat().st_mtime, JST)
    return mtime.date().isoformat(), kind


def last_modified(path: Path) -> float:
    files = [path, *path.iterdir()] if path.is_dir() else [path]
    return max(f.stat().st_mtime for f in files)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("sources", nargs="+", type=Path, help="直下を調べるディレクトリ")
    ap.add_argument(
        "--dest",
        type=Path,
        default=Path(os.environ.get("IBIS_LOG_DIR", Path.home() / "ibis_logs")),
    )
    ap.add_argument("--apply", action="store_true", help="実際に移動する")
    args = ap.parse_args()

    moved = skipped = 0
    for source in args.sources:
        for path in sorted(source.iterdir()):
            kind = classify(path)
            if kind is None:
                continue
            target = args.dest / kind[0] / kind[1] / path.name
            if time.time() - last_modified(path) < ACTIVE_SEC:
                reason = "記録中の可能性"
            elif target.exists():
                reason = "移動先に同名あり"
            else:
                reason = None
            if reason:
                print(f"skip ({reason}): {path}")
                skipped += 1
                continue
            print(f"{path} -> {target}")
            moved += 1
            if args.apply:
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(path, target)
    label = "移動" if args.apply else "移動予定（--apply で実行）"
    print(f"{label}: {moved} 件、対象外にした: {skipped} 件")


if __name__ == "__main__":
    main()
