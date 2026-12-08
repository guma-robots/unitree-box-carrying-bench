"""Offline deterministic simulation replay log evaluator for box-carrying benchmarks."""

from __future__ import annotations

import math
from typing import Any, Dict, List

from .fsm import BoxCarryFSM, BoxCarryState
from .kinematics_guard import validate_box_task_envelope


def _is_finite_real(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    try:
        return math.isfinite(float(val))
    except (OverflowError, ValueError, TypeError):
        return False


def evaluate_replay_log(doc: Any) -> Dict[str, Any]:
    """Audit a synthetic simulation replay JSON fail-closed against FSM & kinematic safety bounds."""
    errors: List[str] = []
    if not isinstance(doc, dict):
        return {"schema": "guma_box_replay_eval/1.0.0", "passed": False, "errors": ["Replay root must be a JSON object"]}

    if doc.get("schema") != "guma_box_carrying_replay/1.0":
        errors.append(f"Unsupported replay schema: {doc.get('schema')!r}")

    run_id = doc.get("run_id")
    if not isinstance(run_id, str) or not run_id.strip():
        errors.append("Missing or empty string 'run_id'")

    max_tilt_grav_z = -0.50
    soft_limit_ratio = 0.90
    policy = doc.get("policy")
    if policy is not None:
        if not isinstance(policy, dict):
            errors.append("Optional 'policy' must be a JSON object")
        else:
            if "max_tilt_grav_z" in policy:
                v = policy["max_tilt_grav_z"]
                if not _is_finite_real(v) or float(v) < -1.0 or float(v) >= -0.2:
                    errors.append(f"policy.max_tilt_grav_z must be finite in [-1.0, -0.2), got {v!r}")
                else:
                    max_tilt_grav_z = float(v)
            if "soft_limit_ratio" in policy:
                v = policy["soft_limit_ratio"]
                if not _is_finite_real(v) or float(v) < 0.50 or float(v) > 1.0:
                    errors.append(f"policy.soft_limit_ratio must be finite in [0.50, 1.0], got {v!r}")
                else:
                    soft_limit_ratio = float(v)

    env_rep = validate_box_task_envelope(doc.get("task_config"), soft_limit_ratio=soft_limit_ratio)
    if not env_rep["passed"]:
        errors.extend([f"task_config: {e}" for e in env_rep["errors"]])

    steps = doc.get("steps")
    if not isinstance(steps, list) or not steps:
        errors.append("'steps' must be a non-empty list")
        return {"schema": "guma_box_replay_eval/1.0.0", "run_id": run_id, "passed": False, "errors": errors, "summary": {}}

    fsm = BoxCarryFSM(max_tilt_grav_z=max_tilt_grav_z)
    prev_t: float | None = None
    visited: List[str] = []
    aborted = False

    for idx, step in enumerate(steps):
        if not isinstance(step, dict):
            errors.append(f"steps[{idx}] must be an object")
            continue
        t_s = step.get("t_s")
        if not _is_finite_real(t_s) or float(t_s) < 0.0:
            errors.append(f"steps[{idx}].t_s must be finite >= 0.0, got {t_s!r}")
            continue
        t_val = float(t_s)
        if prev_t is not None and t_val <= prev_t:
            errors.append(f"steps[{idx}].t_s={t_val} is not strictly monotonic (prev={prev_t})")
        prev_t = t_val

        grav_z = step.get("torso_grav_z")
        st = step.get("state")
        res = fsm.transition(st, torso_grav_z=grav_z)
        if not res["transitioned"]:
            errors.append(f"steps[{idx}]: {res.get('error', 'transition failed')}")
        visited.append(fsm.state.value)
        if fsm.state == BoxCarryState.SAFE_ABORT:
            aborted = True

    completed_cycle = (not aborted) and all(
        s in visited for s in ("approach", "align", "grasp", "lift", "carry", "place")
    )
    if not aborted and not completed_cycle:
        errors.append("Non-aborted replay did not traverse full 6 active states (approach..place)")

    duration_s = round((prev_t or 0.0) - float(steps[0].get("t_s", 0.0)), 3) if (prev_t is not None and isinstance(steps[0], dict) and _is_finite_real(steps[0].get("t_s"))) else 0.0
    return {
        "schema": "guma_box_replay_eval/1.0.0",
        "run_id": run_id,
        "passed": len(errors) == 0,
        "errors": errors,
        "summary": {
            "total_steps": len(steps),
            "duration_s": duration_s,
            "final_state": fsm.state.value,
            "completed_cycle": completed_cycle,
            "safe_aborted": aborted,
        },
    }
