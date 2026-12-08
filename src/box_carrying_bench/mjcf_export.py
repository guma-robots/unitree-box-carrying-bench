"""Pure-stdlib MuJoCo 3.x MJCF scene exporter for Unitree G1 / H2-X box-carrying tasks."""

from __future__ import annotations

import os
import re
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, Optional
from xml.sax.saxutils import escape, quoteattr

from .simulator import ROBOT_SPECS, _check_finite_range

_SAFE_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")
MIN_MJCF_MASS_KG = 0.01
MIN_MJCF_INERTIA = 1e-6
MIN_TABLE_CLEARANCE_M = 0.10


def _contains_xml_invalid_char(text: str) -> bool:
    for ch in text:
        cp = ord(ch)
        if cp in (0x9, 0xA, 0xD):
            return True
        if cp < 0x20 or (0x7F <= cp <= 0x9F) or (0xD800 <= cp <= 0xDFFF) or cp in (0xFFFE, 0xFFFF):
            return True
    return False


def _validate_robot_include_path(robot_include_path: str) -> str:
    if not isinstance(robot_include_path, str) or not robot_include_path.strip():
        raise ValueError("robot_include_path must be a non-empty string when provided")
    cleaned = robot_include_path.strip()
    if _contains_xml_invalid_char(cleaned):
        raise ValueError("robot_include_path contains invalid XML or control characters")
    return cleaned


def build_mujoco_scene_xml(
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
    scene_name: str = "unitree_box_carrying_scene",
    robot_include_path: Optional[str] = None,
    meshdir_hint: Optional[str] = None,
) -> str:
    """Generate a deterministic MuJoCo 3.x MJCF XML scene with valid mass/inertia and non-overlapping tables."""
    if not isinstance(robot_profile, str) or robot_profile not in ROBOT_SPECS:
        raise ValueError(f"Unsupported robot_profile {robot_profile!r}; expected one of {sorted(ROBOT_SPECS)}")
    if not isinstance(scene_name, str) or _SAFE_NAME_RE.fullmatch(scene_name) is None:
        raise ValueError("scene_name must strictly match ^[A-Za-z0-9_.-]{1,64}$ (no trailing newline)")

    spec = ROBOT_SPECS[robot_profile]
    mass_kg = _check_finite_range("box_mass_kg", box_mass_kg, MIN_MJCF_MASS_KG, 25.0)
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

    meshdir_attr = ""
    if meshdir_hint is not None:
        clean_md = _validate_robot_include_path(meshdir_hint)
        meshdir_attr = f" meshdir={quoteattr(clean_md)}"

    include_block = ""
    if robot_include_path is not None:
        clean_inc = _validate_robot_include_path(robot_include_path)
        include_block = f"  <include file={quoteattr(clean_inc)}/>\n"
    else:
        xml_hint = "g1_29dof.xml" if robot_profile == "g1_29dof" else "h2x_31dof.xml"
        include_block = (
            f"  <!-- Standalone scene: robot asset is omitted by default. To attach unitree_mujoco, -->\n"
            f"  <!-- place this file beside {xml_hint} (or use the robot_include CLI option) and uncomment: -->\n"
            f"  <!-- <include file=\"{xml_hint}\"/> -->\n"
        )

    # Box half-extents (X = depth along forward reach, Y = width between palms, Z = height)
    hx = depth_m / 2.0
    hy = width_m / 2.0
    hz = height_m / 2.0
    ixx = mass_kg * (width_m ** 2 + height_m ** 2) / 12.0
    iyy = mass_kg * (depth_m ** 2 + height_m ** 2) / 12.0
    izz = mass_kg * (depth_m ** 2 + width_m ** 2) / 12.0
    if min(ixx, iyy, izz) < MIN_MJCF_INERTIA:
        raise ValueError(
            f"Computed principal inertia ({ixx:.3e}, {iyy:.3e}, {izz:.3e}) below MuJoCo minimum {MIN_MJCF_INERTIA:.1e}"
        )

    # Size tables so pickup & dropoff tabletops never overlap and always fit the box
    table_top_thick = 0.04
    max_half_x = (carry_dist - MIN_TABLE_CLEARANCE_M) / 2.0
    min_half_x = hx + 0.02
    if max_half_x < min_half_x:
        raise ValueError(
            f"carry_distance_m={carry_dist} is too small for box_depth_m={depth_m} without overlapping tabletops "
            f"(require >= {2.0 * min_half_x + MIN_TABLE_CLEARANCE_M:.3f} m)"
        )
    table_half_x = min(max(0.24, hx + 0.12), max_half_x)
    table_half_y = max(0.40, hy + 0.22)
    pickup_table_x = gx + min(0.10, max(0.0, table_half_x - hx))
    dropoff_table_x = pickup_table_x + carry_dist
    leg_half_z = max(0.05, (tbl_z - table_top_thick) / 2.0)
    top_center_z = tbl_z - table_top_thick / 2.0
    box_center_z = tbl_z + hz + 0.001

    cam_mid_x = (pickup_table_x + dropoff_table_x) / 2.0
    cam_span = max(2.6, carry_dist + 1.4)

    xml_text = (
        f'<?xml version="1.0" encoding="UTF-8"?>\n'
        f'<mujoco model={quoteattr(scene_name)}>\n'
        f'  <!-- Generated by unitree-box-carrying-bench v2.0.0 ({escape(spec["label"])}) -->\n'
        f'  <compiler angle="radian" coordinate="local" autolimits="true"{meshdir_attr}/>\n'
        f'  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>\n'
        f'\n'
        f'{include_block}'
        f'  <visual>\n'
        f'    <headlight diffuse="0.65 0.65 0.68" ambient="0.30 0.30 0.32" specular="0.15 0.15 0.15"/>\n'
        f'    <global offwidth="1280" offheight="720"/>\n'
        f'  </visual>\n'
        f'\n'
        f'  <asset>\n'
        f'    <texture name="grid_tex" type="2d" builtin="checker" width="512" height="512"\n'
        f'             rgb1="0.16 0.19 0.24" rgb2="0.21 0.25 0.31"/>\n'
        f'    <material name="floor_mat" texture="grid_tex" texrepeat="12 12" texuniform="true" reflectance="0.08"/>\n'
        f'    <material name="table_top_mat" rgba="0.28 0.33 0.40 1"/>\n'
        f'    <material name="table_leg_mat" rgba="0.14 0.17 0.22 1"/>\n'
        f'    <material name="tote_box_mat" rgba="0.76 0.56 0.34 1"/>\n'
        f'    <material name="pickup_zone_mat" rgba="0.16 0.62 0.38 0.55"/>\n'
        f'    <material name="dropoff_zone_mat" rgba="0.18 0.48 0.86 0.55"/>\n'
        f'  </asset>\n'
        f'\n'
        f'  <worldbody>\n'
        f'    <light name="overhead_key" pos="{cam_mid_x:.6g} -1.5 3.6" dir="0 0.35 -1" directional="true"/>\n'
        f'    <camera name="side_view" pos="{cam_mid_x:.6g} {-cam_span:.6g} 1.45" xyaxes="1 0 0 0 0.22 0.975"/>\n'
        f'    <camera name="iso_view" pos="{pickup_table_x - 1.6:.6g} {-cam_span * 0.85:.6g} 2.10" xyaxes="0.80 0.60 0 -0.24 0.32 0.91"/>\n'
        f'    <geom name="floor" type="plane" size="12 12 0.1" material="floor_mat" friction="0.9 0.005 0.0001"/>\n'
        f'\n'
        f'    <!-- Floor stance markers for pickup (x=0.0) and dropoff (x={carry_dist:.6g}) -->\n'
        f'    <geom name="pickup_stance_pad" type="box" pos="0 0 0.002" size="0.28 0.28 0.002"\n'
        f'          contype="0" conaffinity="0" material="pickup_zone_mat"/>\n'
        f'    <geom name="dropoff_stance_pad" type="box" pos="{carry_dist:.6g} 0 0.002" size="0.28 0.28 0.002"\n'
        f'          contype="0" conaffinity="0" material="dropoff_zone_mat"/>\n'
        f'\n'
        f'    <!-- Pickup Table -->\n'
        f'    <body name="pickup_table" pos="{pickup_table_x:.9g} 0 0">\n'
        f'      <geom name="pickup_top" type="box" pos="0 0 {top_center_z:.9g}"\n'
        f'            size="{table_half_x:.9g} {table_half_y:.9g} {table_top_thick / 2.0:.9g}"\n'
        f'            material="table_top_mat" friction="{mu:.9g} 0.005 0.0001"/>\n'
        f'      <geom name="pickup_pedestal" type="box" pos="0 0 {leg_half_z:.9g}"\n'
        f'            size="{table_half_x * 0.65:.9g} {table_half_y * 0.65:.9g} {leg_half_z:.9g}"\n'
        f'            material="table_leg_mat"/>\n'
        f'    </body>\n'
        f'\n'
        f'    <!-- Dropoff Table (carry_distance_m = {carry_dist:.6g} m) -->\n'
        f'    <body name="dropoff_table" pos="{dropoff_table_x:.9g} 0 0">\n'
        f'      <geom name="dropoff_top" type="box" pos="0 0 {top_center_z:.9g}"\n'
        f'            size="{table_half_x:.9g} {table_half_y:.9g} {table_top_thick / 2.0:.9g}"\n'
        f'            material="table_top_mat" friction="{mu:.9g} 0.005 0.0001"/>\n'
        f'      <geom name="dropoff_pedestal" type="box" pos="0 0 {leg_half_z:.9g}"\n'
        f'            size="{table_half_x * 0.65:.9g} {table_half_y * 0.65:.9g} {leg_half_z:.9g}"\n'
        f'            material="table_leg_mat"/>\n'
        f'    </body>\n'
        f'\n'
        f'    <!-- Dynamic Logistics Tote Box -->\n'
        f'    <body name="tote_box" pos="{gx:.9g} 0 {box_center_z:.9g}">\n'
        f'      <freejoint name="tote_box_free"/>\n'
        f'      <inertial pos="0 0 0" mass="{mass_kg:.9g}" diaginertia="{ixx:.9g} {iyy:.9g} {izz:.9g}"/>\n'
        f'      <geom name="tote_box_geom" type="box" size="{hx:.9g} {hy:.9g} {hz:.9g}"\n'
        f'            mass="{mass_kg:.9g}" friction="{mu:.9g} 0.005 0.0001" material="tote_box_mat"/>\n'
        f'    </body>\n'
        f'  </worldbody>\n'
        f'\n'
        f'  <sensor>\n'
        f'    <framepos name="tote_box_pos" objtype="body" objname="tote_box"/>\n'
        f'    <framequat name="tote_box_quat" objtype="body" objname="tote_box"/>\n'
        f'  </sensor>\n'
        f'</mujoco>\n'
    )

    try:
        ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise ValueError(f"Generated MJCF XML failed well-formedness check: {exc}") from exc
    return xml_text


def export_mujoco_scene(
    out_path: str | Path,
    *,
    robot_profile: str = "g1_29dof",
    box_mass_kg: float = 2.2,
    box_width_m: float = 0.30,
    box_height_m: float = 0.24,
    box_depth_m: float = 0.28,
    table_height_m: Optional[float] = None,
    grasp_x_m: Optional[float] = None,
    carry_distance_m: float = 2.4,
    friction_mu: float = 0.55,
    scene_name: str = "unitree_box_carrying_scene",
    robot_include_path: Optional[str] = None,
) -> Dict[str, Any]:
    """Generate and atomically write a MuJoCo MJCF XML scene to disk."""
    target = Path(out_path)
    if target.exists() and target.is_dir():
        raise ValueError(f"Output path is an existing directory: {target}")

    rebased_include = robot_include_path
    meshdir_hint: Optional[str] = None
    if robot_include_path is not None:
        clean_inc = _validate_robot_include_path(robot_include_path)
        inc_path = Path(clean_inc)
        if inc_path.exists():
            resolved_inc = inc_path.resolve()
            out_dir = target.resolve().parent
            try:
                rebased_include = Path(os.path.relpath(resolved_inc, out_dir)).as_posix()
            except ValueError:
                rebased_include = resolved_inc.as_posix()
            meshes_dir = resolved_inc.parent / "meshes"
            if meshes_dir.is_dir():
                try:
                    meshdir_hint = Path(os.path.relpath(meshes_dir, out_dir)).as_posix()
                except ValueError:
                    meshdir_hint = meshes_dir.as_posix()

    xml_text = build_mujoco_scene_xml(
        robot_profile=robot_profile,
        box_mass_kg=box_mass_kg,
        box_width_m=box_width_m,
        box_height_m=box_height_m,
        box_depth_m=box_depth_m,
        table_height_m=table_height_m,
        grasp_x_m=grasp_x_m,
        carry_distance_m=carry_distance_m,
        friction_mu=friction_mu,
        scene_name=scene_name,
        robot_include_path=rebased_include,
        meshdir_hint=meshdir_hint,
    )
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".mjcf_", suffix=".tmp", dir=str(target.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(xml_text)
        os.replace(tmp_name, target)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise

    return {
        "schema": "guma_box_mjcf_export/2.0.0",
        "passed": True,
        "output": str(target),
        "robot_profile": robot_profile,
        "bytes_written": len(xml_text.encode("utf-8")),
        "box_mass_kg": float(box_mass_kg),
        "carry_distance_m": float(carry_distance_m),
        "friction_mu": float(friction_mu),
        "robot_include": rebased_include,
        "meshdir": meshdir_hint,
    }
