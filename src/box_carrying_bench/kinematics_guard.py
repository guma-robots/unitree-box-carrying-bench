"""Workspace reachability and payload safety envelope validator for Unitree G1/H2 box carrying."""

from __future__ import annotations

import math
from typing import Any, Dict, List, Tuple

ROBOT_PAYLOAD_LIMITS_KG: Dict[str, float] = {
    "g1_29dof": 3.0,
    "h2x_31dof": 5.0,
}

WORKSPACE_BOX_M: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = {
    "g1_29dof": ((0.18, 0.55), (-0.32, 0.32), (0.45, 1.15)),
    "h2x_31dof": ((0.20, 0.68), (-0.40, 0.40), (0.55, 1.45)),
}


def _is_finite_real(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    try:
        return math.isfinite(float(val))
    except (OverflowError, ValueError, TypeError):
        return False


def validate_box_task_envelope(config: Any, soft_limit_ratio: float = 0.90) -> Dict[str, Any]:
    """Validate box dimensions, mass, grasp target coordinates, and 0.90x torque margin fail-closed."""
    errors: List[str] = []
    if not isinstance(config, dict):
        return {"schema": "guma_box_envelope_audit/1.0.0", "passed": False, "errors": ["Task config must be a JSON object"]}

    profile = config.get("robot_profile")
    if not isinstance(profile, str) or profile not in ROBOT_PAYLOAD_LIMITS_KG:
        errors.append(f"Unsupported robot_profile {profile!r}; expected one of {sorted(ROBOT_PAYLOAD_LIMITS_KG)}")
        return {"schema": "guma_box_envelope_audit/1.0.0", "robot_profile": profile, "passed": False, "errors": errors}

    max_kg = ROBOT_PAYLOAD_LIMITS_KG[profile]
    mass_kg = config.get("box_mass_kg")
    if not _is_finite_real(mass_kg) or float(mass_kg) <= 0.0:
        errors.append(f"box_mass_kg must be a finite positive number, got {mass_kg!r}")
    elif float(mass_kg) > max_kg:
        errors.append(f"box_mass_kg={float(mass_kg):.2f} exceeds safe payload cap {max_kg:.2f} kg for {profile}")

    width_m = config.get("box_width_m")
    if not _is_finite_real(width_m) or float(width_m) < 0.12 or float(width_m) > 0.50:
        errors.append(f"box_width_m must be finite in [0.12, 0.50] m, got {width_m!r}")

    target_xyz = config.get("grasp_target_xyz_m")
    if not isinstance(target_xyz, list) or len(target_xyz) != 3 or not all(_is_finite_real(v) for v in target_xyz):
        errors.append("grasp_target_xyz_m must be a 3-element finite [x, y, z] list in meters")
    else:
        (x0, x1), (y0, y1), (z0, z1) = WORKSPACE_BOX_M[profile]
        x, y, z = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])
        if not (x0 <= x <= x1 and y0 <= y <= y1 and z0 <= z <= z1):
            errors.append(f"grasp_target_xyz_m={[x, y, z]} outside {profile} reachable workspace box")

    peak_torque_ratio = config.get("peak_joint_torque_ratio")
    if not _is_finite_real(peak_torque_ratio) or float(peak_torque_ratio) < 0.0:
        errors.append(f"peak_joint_torque_ratio must be finite >= 0.0, got {peak_torque_ratio!r}")
    elif float(peak_torque_ratio) > soft_limit_ratio:
        errors.append(f"peak_joint_torque_ratio={float(peak_torque_ratio):.3f} exceeds {soft_limit_ratio:.2f}x soft margin")

    return {
        "schema": "guma_box_envelope_audit/1.0.0",
        "robot_profile": profile,
        "soft_limit_ratio": soft_limit_ratio,
        "passed": len(errors) == 0,
        "errors": errors,
    }
