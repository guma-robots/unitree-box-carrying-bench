"""CLI for unitree-box-carrying-bench v2.0.0.

Commands:
  - simulate     Run a 50 Hz bimanual physics episode & optionally save replay JSON
  - benchmark    Run a seeded Monte-Carlo domain-randomization sweep
  - export-mjcf  Generate a ready-to-load MuJoCo 3.x MJCF scene XML
  - serve        Launch the local loopback HTML5 Canvas Physics Studio
  - evaluate     Audit an offline simulation replay log JSON (v1.0 compatible)
  - check-reach  Validate box mass, dimensions, and workspace reachability (v1.0 compatible)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import List, Optional, Tuple

from . import __version__
from .evaluator import evaluate_replay_log
from .kinematics_guard import validate_box_task_envelope
from .mjcf_export import export_mujoco_scene
from .simulator import ROBOT_SPECS, run_benchmark_suite, simulate_box_episode
from .web_studio import serve_studio


def _reject_non_finite(token: str) -> None:
    raise ValueError(f"Non-finite JSON constant not allowed: {token!r}")


def _parse_finite_float(raw: str) -> float:
    val = float(raw)
    if not math.isfinite(val):
        raise ValueError(f"Non-finite JSON float not allowed: {raw!r}")
    return val


def _load_strict_json(path: Path) -> object:
    return json.loads(
        path.read_text(encoding="utf-8"),
        parse_constant=_reject_non_finite,
        parse_float=_parse_finite_float,
    )


def _dump_json(payload: object) -> str:
    return json.dumps(payload, indent=2, ensure_ascii=True, allow_nan=False)


def _stage_json_temp(target: Path, payload: object) -> str:
    if target.exists() and target.is_dir():
        raise ValueError(f"Output path is an existing directory: {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    text = _dump_json(payload) + "\n"
    fd, tmp_name = tempfile.mkstemp(prefix=".boxbench_", suffix=".tmp", dir=str(target.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    return tmp_name


def _commit_staged_writes(writes: List[Tuple[Path, object]]) -> None:
    """Validate and stage every destination first, then atomically replace."""
    for target, _ in writes:
        if target.exists() and target.is_dir():
            raise ValueError(f"Output path is an existing directory: {target}")
    staged: List[Tuple[Path, str]] = []
    committed: List[str] = []
    try:
        for target, payload in writes:
            staged.append((target, _stage_json_temp(target, payload)))
        for idx, (target, tmp_name) in enumerate(staged):
            try:
                os.replace(tmp_name, target)
                committed.append(str(target))
            except OSError as exc:
                for _, rem_tmp in staged[idx:]:
                    try:
                        os.unlink(rem_tmp)
                    except OSError:
                        pass
                if committed:
                    raise OSError(
                        f"Failed replacing {target} ({exc}); already committed: {committed}"
                    ) from exc
                raise
    except Exception:
        for _, tmp_name in staged:
            if os.path.exists(tmp_name):
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
        raise


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        prog="box-carry-bench",
        description="Unitree G1/H2-X 7-state humanoid box-carrying physics simulator, benchmarker & MJCF exporter.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="cmd", required=True)

    # v1.0 backward-compatible commands
    p_eval = sub.add_parser("evaluate", help="Audit an offline simulation replay log JSON.")
    p_eval.add_argument("--replay", type=Path, required=True)
    p_eval.add_argument("--strict", action="store_true", help="Exit 1 if replay fails any safety/FSM check")

    p_chk = sub.add_parser("check-reach", help="Validate box mass, dimensions, and workspace reachability.")
    p_chk.add_argument("--config", type=Path, required=True)

    # v2.0 runnable commands
    p_sim = sub.add_parser("simulate", help="Run a deterministic 50 Hz bimanual box-carrying physics episode.")
    p_sim.add_argument("--robot", choices=sorted(ROBOT_SPECS), default="g1_29dof")
    p_sim.add_argument("--mass-kg", type=float, default=2.2)
    p_sim.add_argument("--width-m", type=float, default=0.30)
    p_sim.add_argument("--table-height-m", type=float, default=None)
    p_sim.add_argument("--carry-distance-m", type=float, default=2.4)
    p_sim.add_argument("--friction-mu", type=float, default=0.55)
    p_sim.add_argument("--push-n", type=float, default=0.0, help="External horizontal torso push force (N)")
    p_sim.add_argument("--push-at-s", type=float, default=4.8, help="Timestamp to apply push impulse (s)")
    p_sim.add_argument("--hz", type=int, default=50)
    p_sim.add_argument("--run-id", type=str, default="cli_box_sim_v2")
    p_sim.add_argument("--out-replay", type=Path, default=None, help="Optional path to save guma_box_carrying_replay/1.0 JSON")
    p_sim.add_argument("--out-telemetry", type=Path, default=None, help="Optional path to save full 50 Hz episode JSON")
    p_sim.add_argument("--strict", action="store_true", help="Exit 1 unless episode completes full cycle with replay_passed=True")

    p_bench = sub.add_parser("benchmark", help="Run a seeded Monte-Carlo domain-randomization sweep.")
    p_bench.add_argument("--robot", choices=sorted(ROBOT_SPECS), default="g1_29dof")
    p_bench.add_argument("--episodes", type=int, default=20)
    p_bench.add_argument("--seed", type=int, default=42)
    p_bench.add_argument("--push-max-n", type=float, default=160.0)
    p_bench.add_argument("--min-mu", type=float, default=0.25)
    p_bench.add_argument("--max-mu", type=float, default=0.75)
    p_bench.add_argument("--allow-overload-stress", action="store_true")
    p_bench.add_argument("--out", type=Path, default=None, help="Optional path to save benchmark JSON report")

    p_mjcf = sub.add_parser("export-mjcf", help="Generate a MuJoCo 3.x MJCF scene XML for unitree_mujoco.")
    p_mjcf.add_argument("--robot", choices=sorted(ROBOT_SPECS), default="g1_29dof")
    p_mjcf.add_argument("--mass-kg", type=float, default=2.2)
    p_mjcf.add_argument("--width-m", type=float, default=0.30)
    p_mjcf.add_argument("--table-height-m", type=float, default=None)
    p_mjcf.add_argument("--carry-distance-m", type=float, default=2.4)
    p_mjcf.add_argument("--friction-mu", type=float, default=0.55)
    p_mjcf.add_argument("--scene-name", type=str, default="unitree_box_carrying_scene")
    p_mjcf.add_argument("--robot-include", type=str, default=None, help="Optional MJCF robot XML path to <include>")
    p_mjcf.add_argument("--out", type=Path, required=True, help="Output MJCF XML file path")

    p_srv = sub.add_parser("serve", help="Launch the local loopback HTML5 Canvas Box-Carrying Studio.")
    p_srv.add_argument("--host", type=str, default="127.0.0.1", help="Loopback bind host (127.0.0.1, localhost, ::1)")
    p_srv.add_argument("--port", type=int, default=8766)
    p_srv.add_argument("--open", action="store_true", help="Open studio in the default web browser")

    args = parser.parse_args(argv)
    error_schema = "guma_box_cli/1.0.0" if args.cmd in ("evaluate", "check-reach") else "guma_box_cli/2.0.0"
    try:
        if args.cmd == "check-reach":
            cfg = _load_strict_json(args.config)
            rep = validate_box_task_envelope(cfg)
            print(_dump_json(rep))
            return 0 if rep["passed"] else 1

        if args.cmd == "evaluate":
            doc = _load_strict_json(args.replay)
            rep = evaluate_replay_log(doc)
            print(_dump_json(rep))
            if args.strict and not rep["passed"]:
                return 1
            return 0

        if args.cmd == "simulate":
            if (
                args.out_replay is not None
                and args.out_telemetry is not None
                and args.out_replay.resolve() == args.out_telemetry.resolve()
            ):
                raise ValueError("--out-replay and --out-telemetry must not point to the same file")
            ep = simulate_box_episode(
                robot_profile=args.robot,
                box_mass_kg=args.mass_kg,
                box_width_m=args.width_m,
                table_height_m=args.table_height_m,
                carry_distance_m=args.carry_distance_m,
                friction_mu=args.friction_mu,
                push_impulse_n=args.push_n,
                push_at_s=args.push_at_s,
                hz=args.hz,
                run_id=args.run_id,
                include_frames=(args.out_telemetry is not None),
            )
            pending_writes: List[Tuple[Path, object]] = []
            if args.out_replay is not None:
                pending_writes.append((args.out_replay, ep["replay"]))
            if args.out_telemetry is not None:
                pending_writes.append((args.out_telemetry, ep))
            if pending_writes:
                _commit_staged_writes(pending_writes)

            out_view = {
                "schema": ep["schema"],
                "run_id": ep["run_id"],
                "robot_profile": ep["robot_profile"],
                "params": ep["params"],
                "summary": ep["summary"],
            }
            if args.out_replay is not None:
                out_view["out_replay"] = str(args.out_replay)
            if args.out_telemetry is not None:
                out_view["out_telemetry"] = str(args.out_telemetry)
            print(_dump_json(out_view))
            if args.strict and not (ep["summary"]["completed_cycle"] and ep["summary"]["replay_passed"]):
                return 1
            return 0

        if args.cmd == "benchmark":
            rep = run_benchmark_suite(
                robot_profile=args.robot,
                episodes=args.episodes,
                seed=args.seed,
                push_max_n=args.push_max_n,
                min_friction_mu=args.min_mu,
                max_friction_mu=args.max_mu,
                allow_overload_stress=args.allow_overload_stress,
            )
            if args.out is not None:
                _commit_staged_writes([(args.out, rep)])
            print(_dump_json(rep))
            return 0

        if args.cmd == "export-mjcf":
            rep = export_mujoco_scene(
                args.out,
                robot_profile=args.robot,
                box_mass_kg=args.mass_kg,
                box_width_m=args.width_m,
                table_height_m=args.table_height_m,
                carry_distance_m=args.carry_distance_m,
                friction_mu=args.friction_mu,
                scene_name=args.scene_name,
                robot_include_path=args.robot_include,
            )
            print(_dump_json(rep))
            return 0

        if args.cmd == "serve":
            return serve_studio(host=args.host, port=args.port, open_browser=args.open)

    except (ValueError, OverflowError, RecursionError, json.JSONDecodeError, OSError) as exc:
        print(_dump_json({"schema": error_schema, "passed": False, "error": str(exc)}))
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
