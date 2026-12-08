"""Pure-stdlib 50 Hz bimanual humanoid box-carrying physics simulator & Monte-Carlo benchmarker.

Models Unitree G1 (29-DoF) and H2-X (31-DoF) loco-manipulation dynamics through the
7-state BoxCarryFSM: approach -> align -> grasp -> lift -> carry -> place (with
unconditional safe_abort from any state). Computes bimanual shoulder torque margins,
gripper friction-cone slip safety, and ZMP/inverted-pendulum torso tilt response
under external push disturbances.
"""

from __future__ import annotations

import math
import random
import threading
from typing import Any, Dict, List, Optional

from .evaluator import evaluate_replay_log
from .fsm import BoxCarryFSM, BoxCarryState
from .kinematics_guard import ROBOT_PAYLOAD_LIMITS_KG, WORKSPACE_BOX_M, validate_box_task_envelope

GRAVITY_MPS2 = 9.81
MAX_SEED_ABS = (1 << 63) - 1
LIFT_CLEARANCE_M = 0.18
GAIT_BOB_AMP_M = 0.014
GAIT_FREQ_HZ = 1.8

ROBOT_SPECS: Dict[str, Dict[str, Any]] = {
    "g1_29dof": {
        "robot_profile": "g1_29dof",
        "label": "Unitree G1 (29-DoF)",
        "max_payload_kg": ROBOT_PAYLOAD_LIMITS_KG["g1_29dof"],
        "torso_mass_kg": 35.0,
        "com_height_m": 0.78,
        "shoulder_height_m": 1.04,
        "shoulder_torque_cap_nm": 25.0,
        "arm_self_torque_nm": 8.5,
        "max_grip_squeeze_n": 38.0,
        "foot_support_half_m": 0.11,
        "stance_kp_nm_per_rad": 550.0,
        "stance_kd_nms_per_rad": 97.0,
        "carry_speed_mps": 0.45,
        "default_table_height_m": 0.74,
        "default_grasp_x_m": 0.36,
        "workspace_box_m": WORKSPACE_BOX_M["g1_29dof"],
    },
    "h2x_31dof": {
        "robot_profile": "h2x_31dof",
        "label": "Unitree H2-X (31-DoF)",
        "max_payload_kg": ROBOT_PAYLOAD_LIMITS_KG["h2x_31dof"],
        "torso_mass_kg": 55.0,
        "com_height_m": 0.95,
        "shoulder_height_m": 1.32,
        "shoulder_torque_cap_nm": 42.0,
        "arm_self_torque_nm": 13.0,
        "max_grip_squeeze_n": 60.0,
        "foot_support_half_m": 0.14,
        "stance_kp_nm_per_rad": 1080.0,
        "stance_kd_nms_per_rad": 212.0,
        "carry_speed_mps": 0.55,
        "default_table_height_m": 0.90,
        "default_grasp_x_m": 0.45,
        "workspace_box_m": WORKSPACE_BOX_M["h2x_31dof"],
    },
}


def _check_finite_range(name: str, val: Any, lo: float, hi: float, inclusive_lo: bool = True) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{name} must be a finite number, got {val!r}")
    try:
        fval = float(val)
    except (OverflowError, ValueError, TypeError) as exc:
        raise ValueError(f"{name} is not convertible to finite float: {val!r}") from exc
    if not math.isfinite(fval):
        raise ValueError(f"{name} must be finite, got {val!r}")
    if (inclusive_lo and fval < lo) or ((not inclusive_lo) and fval <= lo) or fval > hi:
        bracket = "[" if inclusive_lo else "("
        raise ValueError(f"{name}={fval} out of allowed range {bracket}{lo}, {hi}]")
    return fval


def get_robot_profiles() -> Dict[str, Dict[str, Any]]:
    """Return a JSON-serializable snapshot of supported humanoid hardware profiles."""
    out: Dict[str, Dict[str, Any]] = {}
    for key, spec in ROBOT_SPECS.items():
        (x0, x1), (y0, y1), (z0, z1) = spec["workspace_box_m"]
        out[key] = {
            "robot_profile": spec["robot_profile"],
            "label": spec["label"],
            "max_payload_kg": spec["max_payload_kg"],
            "torso_mass_kg": spec["torso_mass_kg"],
            "com_height_m": spec["com_height_m"],
            "shoulder_height_m": spec["shoulder_height_m"],
            "shoulder_torque_cap_nm": spec["shoulder_torque_cap_nm"],
            "max_grip_squeeze_n": spec["max_grip_squeeze_n"],
            "carry_speed_mps": spec["carry_speed_mps"],
            "default_table_height_m": spec["default_table_height_m"],
            "default_grasp_x_m": spec["default_grasp_x_m"],
            "workspace_box_m": {"x": [x0, x1], "y": [y0, y1], "z": [z0, z1]},
        }
    return out


def _phase_for_time(t_s: float, carry_dur: float) -> tuple[BoxCarryState, float, float]:
    """Return (phase, local_u in [0, 1], phase_start_s) for simulation timestamp t_s."""
    t_approach = 1.2
    t_align = t_approach + 0.8
    t_grasp = t_align + 0.8
    t_lift = t_grasp + 1.0
    t_carry = t_lift + carry_dur
    t_place = t_carry + 1.2

    if t_s < t_approach:
        return BoxCarryState.APPROACH, max(0.0, min(1.0, t_s / 1.2)), 0.0
    if t_s < t_align:
        return BoxCarryState.ALIGN, max(0.0, min(1.0, (t_s - t_approach) / 0.8)), t_approach
    if t_s < t_grasp:
        return BoxCarryState.GRASP, max(0.0, min(1.0, (t_s - t_align) / 0.8)), t_align
    if t_s < t_lift:
        return BoxCarryState.LIFT, max(0.0, min(1.0, (t_s - t_grasp) / 1.0)), t_grasp
    if t_s < t_carry:
        return BoxCarryState.CARRY, max(0.0, min(1.0, (t_s - t_lift) / max(carry_dur, 1e-6))), t_lift
    return BoxCarryState.PLACE, max(0.0, min(1.0, (t_s - t_carry) / max(t_place - t_carry, 1e-6))), t_carry


def simulate_box_episode(
    robot_profile: str = "g1_29dof",
    *,
    box_mass_kg: float = 2.2,
    box_width_m: float = 0.30,
    box_height_m: float = 0.24,
    box_depth_m: float = 0.28,
    table_height_m: Optional[float] = None,
    grasp_x_m: Optional[float] = None,
    carry_distance_m: float = 2.4,
    friction_mu: float = 0.55,
    push_impulse_n: float = 0.0,
    push_at_s: float = 4.8,
    push_duration_s: float = 0.25,
    hz: int = 50,
    max_tilt_grav_z: float = -0.50,
    soft_limit_ratio: float = 0.90,
    run_id: str = "sim_box_carry_v2",
    include_frames: bool = True,
    cancel_event: Optional[threading.Event] = None,
) -> Dict[str, Any]:
    """Run a deterministic 50 Hz bimanual box-carrying simulation episode.

    Produces:
      - Dense telemetry frames (robot pose, box pose, shoulder torque ratio,
        slip margin, torso pitch, torso_grav_z, ZMP ratio, active push force)
      - A schema-valid `guma_box_carrying_replay/1.0` dict audited by `evaluate_replay_log`
        using full-precision safety inputs and consistent policy thresholds
      - Structured summary metrics & abort diagnosis
    """
    if not isinstance(robot_profile, str) or robot_profile not in ROBOT_SPECS:
        raise ValueError(f"Unsupported robot_profile {robot_profile!r}; expected one of {sorted(ROBOT_SPECS)}")
    if isinstance(hz, bool) or not isinstance(hz, int) or hz < 10 or hz > 200:
        raise ValueError(f"hz must be an integer in [10, 200], got {hz!r}")
    if not isinstance(run_id, str) or not run_id.strip():
        raise ValueError("run_id must be a non-empty string")

    spec = ROBOT_SPECS[robot_profile]
    mass_kg = _check_finite_range("box_mass_kg", box_mass_kg, 0.0, 25.0, inclusive_lo=False)
    width_m = _check_finite_range("box_width_m", box_width_m, 0.12, 0.50)
    height_m = _check_finite_range("box_height_m", box_height_m, 0.12, 0.45)
    depth_m = _check_finite_range("box_depth_m", box_depth_m, 0.12, 0.45)
    tbl_z = _check_finite_range(
        "table_height_m",
        spec["default_table_height_m"] if table_height_m is None else table_height_m,
        0.35,
        1.55,
    )
    gx = _check_finite_range(
        "grasp_x_m",
        spec["default_grasp_x_m"] if grasp_x_m is None else grasp_x_m,
        0.10,
        0.85,
    )
    carry_dist = _check_finite_range("carry_distance_m", carry_distance_m, 0.5, 10.0)
    mu = _check_finite_range("friction_mu", friction_mu, 0.05, 1.50)
    push_n = _check_finite_range("push_impulse_n", push_impulse_n, 0.0, 400.0)
    push_t = _check_finite_range("push_at_s", push_at_s, 0.0, 30.0)
    push_dur = _check_finite_range("push_duration_s", push_duration_s, 0.05, 1.0)
    tilt_lim = _check_finite_range("max_tilt_grav_z", max_tilt_grav_z, -1.0, -0.20001)
    torque_lim = _check_finite_range("soft_limit_ratio", soft_limit_ratio, 0.50, 1.0)

    carry_dur = carry_dist / spec["carry_speed_mps"]
    total_nominal_s = 1.2 + 0.8 + 0.8 + 1.0 + carry_dur + 1.2
    dt_nom = 1.0 / float(hz)

    # Build exact monotonically increasing sample times ending at exact total_nominal_s
    times: List[float] = []
    k = 0
    while True:
        tk = k * dt_nom
        if tk >= total_nominal_s - 1e-9:
            break
        times.append(tk)
        k += 1
    if not times or (total_nominal_s - times[-1]) > 1e-9:
        times.append(total_nominal_s)

    m_torso = spec["torso_mass_kg"]
    h_com = spec["com_height_m"]
    foot_half = spec["foot_support_half_m"]
    kp = spec["stance_kp_nm_per_rad"]
    kd = spec["stance_kd_nms_per_rad"]
    (ws_x0, ws_x1), _, (ws_z0, ws_z1) = spec["workspace_box_m"]

    fsm = BoxCarryFSM(max_tilt_grav_z=tilt_lim)
    theta = 0.0
    omega = 0.0

    # Actual hand grasp height is at the box center
    grasp_z = tbl_z + 0.5 * height_m
    robot_x = -0.80
    box_x = gx
    box_z = grasp_z
    gait_omega = 2.0 * math.pi * GAIT_FREQ_HZ

    frames: List[Dict[str, Any]] = []
    replay_steps: List[Dict[str, Any]] = []
    warnings: List[str] = []

    if push_n > 0.0 and push_t >= total_nominal_s:
        warnings.append(f"push_at_s={push_t}s is at or after episode end ({total_nominal_s:.3f}s); push will not fire")

    peak_torque_ratio = 0.0
    min_slip_margin: Optional[float] = None
    peak_tilt_deg = 0.0
    peak_zmp_ratio = 0.0
    push_applied_impulse_ns = 0.0
    abort_reason: Optional[str] = None
    abort_time_s: Optional[float] = None
    last_replay_t = -1.0
    last_replay_state: Optional[str] = None
    prev_t = 0.0

    # Validate initial grasp target (actual hand position at box center)
    initial_grasp_env = validate_box_task_envelope(
        {
            "robot_profile": robot_profile,
            "box_mass_kg": mass_kg,
            "box_width_m": width_m,
            "grasp_target_xyz_m": [gx, 0.0, grasp_z],
            "peak_joint_torque_ratio": 0.0,
        },
        soft_limit_ratio=torque_lim,
    )

    for idx, t_s in enumerate(times):
        step_dt = 0.0 if idx == 0 else (t_s - prev_t)
        phase, u, phase_start = _phase_for_time(t_s, carry_dur)

        carrying_box = phase in (BoxCarryState.LIFT, BoxCarryState.CARRY) or (
            phase == BoxCarryState.PLACE and u < 0.75
        )
        grasping_box = phase == BoxCarryState.GRASP or carrying_box

        # Prescribed kinematics with exact analytical vertical acceleration a_z = d^2(box_z)/dt^2
        a_z = 0.0
        if phase == BoxCarryState.APPROACH:
            robot_x = -0.80 * (1.0 - u)
            box_x = gx
            box_z = grasp_z
            arm_ext = 0.20
        elif phase == BoxCarryState.ALIGN:
            robot_x = 0.0
            box_x = gx
            box_z = grasp_z
            arm_ext = 0.20 + 0.80 * u
        elif phase == BoxCarryState.GRASP:
            robot_x = 0.0
            box_x = gx
            box_z = grasp_z
            arm_ext = 1.0
        elif phase == BoxCarryState.LIFT:
            robot_x = 0.0
            s_lift = 3.0 * u * u - 2.0 * u * u * u
            # Exact second derivative of LIFT_CLEARANCE_M * (3u^2 - 2u^3) with T_lift = 1.0 s
            a_z = LIFT_CLEARANCE_M * (6.0 - 12.0 * u) / (1.0 ** 2)
            box_x = gx
            box_z = grasp_z + LIFT_CLEARANCE_M * s_lift
            arm_ext = 1.0
        elif phase == BoxCarryState.CARRY:
            robot_x = carry_dist * u
            tau_c = max(0.0, t_s - phase_start)
            gait_bob = GAIT_BOB_AMP_M * math.sin(gait_omega * tau_c)
            # Exact second derivative of A * sin(w * tau_c)
            a_z = -GAIT_BOB_AMP_M * (gait_omega ** 2) * math.sin(gait_omega * tau_c)
            box_x = robot_x + gx
            box_z = grasp_z + LIFT_CLEARANCE_M + gait_bob
            arm_ext = 1.0
        else:  # PLACE
            robot_x = carry_dist
            if u < 0.75:
                u_down = u / 0.75
                t_down = 0.75 * 1.2
                s_down = 3.0 * u_down * u_down - 2.0 * u_down * u_down * u_down
                # Exact second derivative of LIFT_CLEARANCE_M * (1 - (3u_down^2 - 2u_down^3))
                a_z = -LIFT_CLEARANCE_M * (6.0 - 12.0 * u_down) / (t_down ** 2)
                box_x = carry_dist + gx
                box_z = grasp_z + LIFT_CLEARANCE_M * (1.0 - s_down)
                arm_ext = 1.0
            else:
                u_rel = (u - 0.75) / 0.25
                box_x = carry_dist + gx
                box_z = grasp_z
                arm_ext = 1.0 - 0.65 * u_rel

        # Exact interval-integrated push force over [prev_t, t_s]
        active_push_n = 0.0
        if push_n > 0.0 and step_dt > 0.0:
            ov_start = max(prev_t, push_t)
            ov_end = min(t_s, push_t + push_dur)
            overlap = max(0.0, ov_end - ov_start)
            if overlap > 0.0:
                active_push_n = push_n * (overlap / step_dt)
                push_applied_impulse_ns += push_n * overlap
        elif push_n > 0.0 and idx == 0 and push_t <= 0.0 < push_dur:
            active_push_n = push_n

        # Coupled inverted-pendulum torso pitch dynamics
        m_eff = m_torso + (mass_kg if carrying_box else 0.0)
        i_eff = m_eff * (h_com ** 2) * 0.55
        tau_grav = m_eff * GRAVITY_MPS2 * h_com * math.sin(theta)
        tau_overhang = (0.12 * mass_kg * GRAVITY_MPS2 * gx * math.cos(theta)) if carrying_box else 0.0
        tau_push = active_push_n * h_com
        tau_ctrl_max = m_eff * GRAVITY_MPS2 * (foot_half * 1.45)
        tau_ctrl_cmd = kp * theta + kd * omega
        tau_ctrl = max(-tau_ctrl_max, min(tau_ctrl_max, tau_ctrl_cmd))

        if step_dt > 0.0:
            alpha = (tau_grav + tau_overhang + tau_push - tau_ctrl) / i_eff
            omega = omega + alpha * step_dt
            theta = max(-math.pi / 2.0, min(math.pi / 2.0, theta + omega * step_dt))

        torso_grav_z = -math.cos(theta)
        tilt_deg = abs(math.degrees(theta))
        zmp_ratio = min(2.0, abs(tau_ctrl_cmd) / max(tau_ctrl_max, 1e-6))

        # Bimanual shoulder torque & gripper slip using the same signed vertical acceleration a_z
        eff_g = max(0.0, GRAVITY_MPS2 + a_z)
        l_eff = gx + 0.15 * depth_m
        if carrying_box:
            f_z_arm = 0.5 * mass_kg * eff_g
            tau_arm = spec["arm_self_torque_nm"] + f_z_arm * l_eff + 0.018 * abs(active_push_n)
        elif phase == BoxCarryState.GRASP:
            f_z_arm = 0.5 * mass_kg * GRAVITY_MPS2 * 0.25 * u
            tau_arm = spec["arm_self_torque_nm"] * (0.75 + 0.25 * u) + f_z_arm * l_eff
        else:
            tau_arm = spec["arm_self_torque_nm"] * (0.45 + 0.35 * arm_ext)
        torque_ratio = tau_arm / spec["shoulder_torque_cap_nm"]

        if carrying_box:
            f_squeeze = min(spec["max_grip_squeeze_n"], max(12.0, (0.5 * mass_kg * GRAVITY_MPS2) / 0.35))
            f_fric_max = 2.0 * mu * f_squeeze
            f_req = mass_kg * eff_g
            slip_margin = (f_fric_max - f_req) / max(f_req, 1e-6)
        else:
            slip_margin = None

        peak_torque_ratio = max(peak_torque_ratio, torque_ratio)
        peak_tilt_deg = max(peak_tilt_deg, tilt_deg)
        peak_zmp_ratio = max(peak_zmp_ratio, zmp_ratio)
        if slip_margin is not None:
            min_slip_margin = slip_margin if min_slip_margin is None else min(min_slip_margin, slip_margin)

        # Workspace reachability check across the entire grasp & held hand trajectory
        hand_in_workspace = (ws_x0 <= gx <= ws_x1) and (ws_z0 <= box_z <= ws_z1)

        # Fail-closed safety guards -> deterministic SAFE_ABORT
        guard_abort: Optional[str] = None
        if cancel_event is not None and cancel_event.is_set():
            guard_abort = "operator_web_estop"
        elif mass_kg > spec["max_payload_kg"] and phase in (BoxCarryState.GRASP, BoxCarryState.LIFT):
            guard_abort = "payload_limit_exceeded"
        elif grasping_box and ((not initial_grasp_env["passed"]) or (not hand_in_workspace)):
            guard_abort = "workspace_envelope_violation"
        elif torque_ratio > torque_lim:
            guard_abort = "torque_limit_exceeded"
        elif slip_margin is not None and slip_margin < 0.0:
            guard_abort = "gripper_slip_detected"
        elif torso_grav_z > tilt_lim:
            guard_abort = "tilt_limit_exceeded"

        if guard_abort is not None:
            fsm.abort(guard_abort)
            abort_reason = guard_abort
            abort_time_s = t_s
            cur_state = BoxCarryState.SAFE_ABORT.value
        else:
            res = fsm.transition(phase, torso_grav_z=torso_grav_z)
            if not res["transitioned"]:
                abort_reason = "fsm_guard_abort"
                abort_time_s = t_s
                cur_state = BoxCarryState.SAFE_ABORT.value
            else:
                cur_state = fsm.state.value

        if include_frames:
            frames.append(
                {
                    "t_s": round(t_s, 4),
                    "state": cur_state,
                    "robot_x_m": round(robot_x, 4),
                    "box_x_m": round(box_x, 4),
                    "box_z_m": round(box_z, 4),
                    "torso_pitch_deg": round(math.degrees(theta), 2),
                    "torso_grav_z": round(torso_grav_z, 5),
                    "torque_ratio": round(torque_ratio, 4),
                    "slip_margin": round(slip_margin, 4) if slip_margin is not None else None,
                    "zmp_ratio": round(zmp_ratio, 3),
                    "active_push_n": round(active_push_n, 2),
                    "grasping": grasping_box,
                }
            )

        is_last = idx == (len(times) - 1)
        need_replay_step = (
            cur_state != last_replay_state
            or (t_s - last_replay_t) >= 0.1999
            or guard_abort is not None
            or is_last
        )
        if need_replay_step and t_s > last_replay_t:
            # Preserve full-precision safety measurements in replay steps
            replay_steps.append(
                {
                    "t_s": t_s,
                    "state": cur_state,
                    "torso_grav_z": torso_grav_z,
                }
            )
            last_replay_t = t_s
            last_replay_state = cur_state

        prev_t = t_s
        if guard_abort is not None:
            break

    # Preserve full-precision safety inputs in task_config (never round across safety boundaries)
    task_config = {
        "robot_profile": robot_profile,
        "box_mass_kg": mass_kg,
        "box_width_m": width_m,
        "grasp_target_xyz_m": [gx, 0.0, grasp_z],
        "peak_joint_torque_ratio": peak_torque_ratio,
    }
    replay_doc: Dict[str, Any] = {
        "schema": "guma_box_carrying_replay/1.0",
        "run_id": run_id.strip(),
        "task_config": task_config,
        "steps": replay_steps,
    }
    if tilt_lim != -0.50 or torque_lim != 0.90:
        replay_doc["policy"] = {
            "max_tilt_grav_z": tilt_lim,
            "soft_limit_ratio": torque_lim,
        }
    eval_report = evaluate_replay_log(replay_doc)

    completed_cycle = (abort_reason is None) and bool(eval_report["summary"].get("completed_cycle"))
    return {
        "schema": "guma_box_sim_episode/2.0.0",
        "run_id": run_id.strip(),
        "robot_profile": robot_profile,
        "robot_label": spec["label"],
        "hz": hz,
        "params": {
            "box_mass_kg": mass_kg,
            "box_width_m": width_m,
            "box_height_m": height_m,
            "box_depth_m": depth_m,
            "table_height_m": tbl_z,
            "grasp_x_m": gx,
            "grasp_z_m": grasp_z,
            "carry_distance_m": carry_dist,
            "friction_mu": mu,
            "push_impulse_n": push_n,
            "push_at_s": push_t,
            "push_duration_s": push_dur,
            "max_tilt_grav_z": tilt_lim,
            "soft_limit_ratio": torque_lim,
        },
        "summary": {
            "completed_cycle": completed_cycle,
            "safe_aborted": abort_reason is not None,
            "abort_reason": abort_reason,
            "abort_time_s": round(abort_time_s, 4) if abort_time_s is not None else None,
            "final_state": fsm.state.value,
            "duration_s": round(replay_steps[-1]["t_s"], 4) if replay_steps else 0.0,
            "peak_torque_ratio": peak_torque_ratio,
            "min_slip_margin": min_slip_margin,
            "peak_tilt_deg": round(peak_tilt_deg, 2),
            "peak_zmp_ratio": round(peak_zmp_ratio, 3),
            "push_applied_impulse_ns": round(push_applied_impulse_ns, 4),
            "frame_count": len(frames) if include_frames else 0,
            "replay_passed": eval_report["passed"],
            "warnings": warnings,
        },
        "replay": replay_doc,
        "eval_report": eval_report,
        "frames": frames,
    }


def run_benchmark_suite(
    robot_profile: str = "g1_29dof",
    *,
    episodes: int = 20,
    seed: int = 42,
    push_max_n: float = 160.0,
    min_friction_mu: float = 0.25,
    max_friction_mu: float = 0.75,
    allow_overload_stress: bool = False,
    hz: int = 50,
) -> Dict[str, Any]:
    """Run a seeded Monte-Carlo domain-randomization benchmark suite."""
    if not isinstance(robot_profile, str) or robot_profile not in ROBOT_SPECS:
        raise ValueError(f"Unsupported robot_profile {robot_profile!r}; expected one of {sorted(ROBOT_SPECS)}")
    if isinstance(episodes, bool) or not isinstance(episodes, int) or episodes < 1 or episodes > 500:
        raise ValueError(f"episodes must be an integer in [1, 500], got {episodes!r}")
    if isinstance(seed, bool) or not isinstance(seed, int) or abs(seed) > MAX_SEED_ABS:
        raise ValueError(f"seed must be an integer in [{-MAX_SEED_ABS}, {MAX_SEED_ABS}], got {seed!r}")
    if not isinstance(allow_overload_stress, bool):
        raise ValueError("allow_overload_stress must be a boolean")

    p_max = _check_finite_range("push_max_n", push_max_n, 0.0, 400.0)
    mu_lo = _check_finite_range("min_friction_mu", min_friction_mu, 0.05, 1.50)
    mu_hi = _check_finite_range("max_friction_mu", max_friction_mu, mu_lo, 1.50)

    spec = ROBOT_SPECS[robot_profile]
    rng = random.Random(seed)
    (x0, x1), _, (z0, z1) = spec["workspace_box_m"]

    max_mass = spec["max_payload_kg"] * (1.20 if allow_overload_stress else 0.98)
    min_mass = max(0.5, spec["max_payload_kg"] * 0.25)

    # Keep sampled table height so box center + lift + gait bob stays inside workspace z
    box_h = 0.24
    tbl_lo = max(z0 - 0.5 * box_h + 0.05, spec["default_table_height_m"] - 0.10)
    tbl_hi = min(z1 - 0.5 * box_h - LIFT_CLEARANCE_M - GAIT_BOB_AMP_M - 0.02, spec["default_table_height_m"] + 0.08)
    if tbl_hi < tbl_lo:
        tbl_lo = tbl_hi = spec["default_table_height_m"]

    results: List[Dict[str, Any]] = []
    abort_counts: Dict[str, int] = {}
    completed_count = 0
    aborted_count = 0
    peak_torques: List[float] = []
    peak_tilts: List[float] = []

    for idx in range(episodes):
        # Full-precision sampling so values never round outside requested [lo, hi] bounds
        mass = rng.uniform(min_mass, max_mass)
        width = rng.uniform(0.18, 0.44)
        tbl_z = rng.uniform(tbl_lo, tbl_hi)
        gx = rng.uniform(max(x0 + 0.04, spec["default_grasp_x_m"] - 0.06), min(x1 - 0.04, spec["default_grasp_x_m"] + 0.06))
        carry_dist = rng.uniform(1.5, 4.0)
        mu = rng.uniform(mu_lo, mu_hi)
        push_n = rng.uniform(0.0, p_max) if p_max > 0.0 else 0.0
        push_at = rng.uniform(3.2, 3.8 + carry_dist / spec["carry_speed_mps"] - 0.4)

        ep = simulate_box_episode(
            robot_profile=robot_profile,
            box_mass_kg=mass,
            box_width_m=width,
            box_height_m=box_h,
            table_height_m=tbl_z,
            grasp_x_m=gx,
            carry_distance_m=carry_dist,
            friction_mu=mu,
            push_impulse_n=push_n,
            push_at_s=push_at,
            hz=hz,
            run_id=f"bench_{robot_profile}_s{seed}_ep{idx + 1:03d}",
            include_frames=False,
        )
        s = ep["summary"]
        if s["completed_cycle"]:
            completed_count += 1
        if s["safe_aborted"]:
            aborted_count += 1
            reason = str(s["abort_reason"] or "unknown")
            abort_counts[reason] = abort_counts.get(reason, 0) + 1
        peak_torques.append(s["peak_torque_ratio"])
        peak_tilts.append(s["peak_tilt_deg"])
        results.append(
            {
                "episode": idx + 1,
                "run_id": ep["run_id"],
                "box_mass_kg": mass,
                "box_width_m": width,
                "table_height_m": tbl_z,
                "grasp_x_m": gx,
                "friction_mu": mu,
                "push_impulse_n": push_n,
                "push_at_s": push_at,
                "carry_distance_m": carry_dist,
                "completed_cycle": s["completed_cycle"],
                "safe_aborted": s["safe_aborted"],
                "abort_reason": s["abort_reason"],
                "peak_torque_ratio": s["peak_torque_ratio"],
                "peak_tilt_deg": s["peak_tilt_deg"],
                "min_slip_margin": s["min_slip_margin"],
                "duration_s": s["duration_s"],
            }
        )

    return {
        "schema": "guma_box_benchmark_suite/2.0.0",
        "robot_profile": robot_profile,
        "robot_label": spec["label"],
        "seed": seed,
        "episodes": episodes,
        "config": {
            "push_max_n": p_max,
            "min_friction_mu": mu_lo,
            "max_friction_mu": mu_hi,
            "allow_overload_stress": allow_overload_stress,
            "hz": hz,
        },
        "aggregate": {
            "completed_cycles": completed_count,
            "safe_aborts": aborted_count,
            "success_rate_pct": round(100.0 * completed_count / episodes, 1),
            "mean_peak_torque_ratio": round(sum(peak_torques) / episodes, 4),
            "max_peak_torque_ratio": round(max(peak_torques), 4),
            "mean_peak_tilt_deg": round(sum(peak_tilts) / episodes, 2),
            "max_peak_tilt_deg": round(max(peak_tilts), 2),
            "abort_breakdown": abort_counts,
        },
        "results": results,
    }
