"""Unitree Box-Carrying Bench v2.0.0: 50 Hz Physics Simulator, 7-State FSM, MJCF Exporter & Web Studio."""

__version__ = "2.0.0"

from .evaluator import evaluate_replay_log
from .fsm import ALLOWED_TRANSITIONS, BoxCarryFSM, BoxCarryState
from .kinematics_guard import ROBOT_PAYLOAD_LIMITS_KG, WORKSPACE_BOX_M, validate_box_task_envelope
from .mjcf_export import build_mujoco_scene_xml, export_mujoco_scene
from .simulator import ROBOT_SPECS, get_robot_profiles, run_benchmark_suite, simulate_box_episode
from .web_studio import BoxCarryStudioServer, create_studio_server, serve_studio

__all__ = [
    "__version__",
    "BoxCarryState",
    "ALLOWED_TRANSITIONS",
    "BoxCarryFSM",
    "ROBOT_PAYLOAD_LIMITS_KG",
    "WORKSPACE_BOX_M",
    "validate_box_task_envelope",
    "evaluate_replay_log",
    "ROBOT_SPECS",
    "get_robot_profiles",
    "simulate_box_episode",
    "run_benchmark_suite",
    "build_mujoco_scene_xml",
    "export_mujoco_scene",
    "BoxCarryStudioServer",
    "create_studio_server",
    "serve_studio",
]
