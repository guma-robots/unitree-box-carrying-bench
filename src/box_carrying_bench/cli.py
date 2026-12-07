"""CLI for unitree-box-carrying-bench (offline replay evaluation & reachability checks)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List, Optional

from .evaluator import evaluate_replay_log
from .kinematics_guard import validate_box_task_envelope


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Offline 7-state humanoid box-carrying benchmark CLI.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_eval = sub.add_parser("evaluate", help="Audit an offline simulation replay log JSON.")
    p_eval.add_argument("--replay", type=Path, required=True)
    p_eval.add_argument("--strict", action="store_true", help="Exit 1 if replay fails any safety/FSM check")

    p_chk = sub.add_parser("check-reach", help="Validate box mass, dimensions, and workspace reachability.")
    p_chk.add_argument("--config", type=Path, required=True)

    args = parser.parse_args(argv)
    try:
        if args.cmd == "check-reach":
            cfg = json.loads(args.config.read_text(encoding="utf-8"))
            rep = validate_box_task_envelope(cfg)
            print(json.dumps(rep, indent=2))
            return 0 if rep["passed"] else 1

        doc = json.loads(args.replay.read_text(encoding="utf-8"))
        rep = evaluate_replay_log(doc)
    except (ValueError, OverflowError, json.JSONDecodeError, OSError) as exc:
        print(json.dumps({"schema": "guma_box_cli/1.0.0", "passed": False, "error": str(exc)}, indent=2))
        return 1

    print(json.dumps(rep, indent=2))
    if args.strict and not rep["passed"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
