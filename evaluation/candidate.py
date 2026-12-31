"""Freeze a reconstruction and run the paired desk protocol against it."""

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "method", choices=("short-prompt", "longer-prompt", "complete-pipeline")
    )
    p.add_argument(
        "version", choices=("baseline", "static-revision", "newton-revision")
    )
    p.add_argument("stage", type=Path)
    p.add_argument("mapping", type=Path)
    p.add_argument("--wall-s", type=float)
    p.add_argument("--rounds", type=int)
    p.add_argument("--asset-count", type=int)
    p.add_argument("--wide", action="store_true")
    opts = p.parse_args()
    parent = HERE.parent / "results" / opts.method
    parent.mkdir(parents=True, exist_ok=True)
    dest = parent / opts.version
    manifest = parent / (opts.version + "-manifest.json")
    variation = [str(opts.stage.resolve()), str(opts.mapping.resolve())]

    def call(script, *args):
        subprocess.run(
            [sys.executable, "-B", str(HERE / script), *map(str, args)], check=True
        )

    call("manifest.py", *variation, manifest)
    if not opts.wide:
        call("evaluate.py", *variation, dest)
        timing = dict(
            wall_s=opts.wall_s,
            edit_rounds=opts.rounds,
            asset_count=opts.asset_count,
            recorded_utc=datetime.now(timezone.utc).isoformat(),
            stage=str(opts.stage.resolve()),
            mapping=str(opts.mapping.resolve()),
        )
        (dest / "work-log.json").write_text(json.dumps(timing, indent=2) + "\n")
    else:
        call(
            "evaluate.py",
            *variation,
            parent / (opts.version + "-wide"),
            "--grasp-only",
            "--offsets",
            "-5",
            "5",
            "-10",
            "10",
        )
    call("manifest.py", *variation, manifest)
    call("collect.py", HERE.parent / "results")


if __name__ == "__main__":
    main()
