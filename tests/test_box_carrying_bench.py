import contextlib
import copy
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from box_carrying_bench.cli import main as cli_main
from box_carrying_bench.evaluator import evaluate_replay_log
from box_carrying_bench.fsm import BoxCarryFSM, BoxCarryState
from box_carrying_bench.kinematics_guard import validate_box_task_envelope

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"
REPLAY_PATH = EXAMPLES / "synthetic_box_replay_v1.json"
CFG_PATH = EXAMPLES / "sample_box_task_config.json"


class TestBoxCarryingBench(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CFG_PATH.read_text(encoding="utf-8"))
        self.replay = json.loads(REPLAY_PATH.read_text(encoding="utf-8"))

    def test_01_nominal_synthetic_replay_passes(self):
        rep = evaluate_replay_log(self.replay)
        self.assertTrue(rep["passed"], rep)
        self.assertTrue(rep["summary"]["completed_cycle"])
        self.assertEqual(rep["summary"]["final_state"], "place")

    def test_02_h2x_profile_reachability_passes(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["robot_profile"] = "h2x_31dof"
        cfg["box_mass_kg"] = 4.5
        cfg["grasp_target_xyz_m"] = [0.45, 0.0, 0.95]
        self.assertTrue(validate_box_task_envelope(cfg)["passed"])

    def test_03_payload_overload_rejected(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["box_mass_kg"] = 4.5
        rep = validate_box_task_envelope(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("payload cap" in e for e in rep["errors"]))

    def test_04_out_of_workspace_target_rejected(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["grasp_target_xyz_m"] = [1.5, 0.0, 0.8]
        rep = validate_box_task_envelope(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("workspace box" in e for e in rep["errors"]))

    def test_05_torque_ratio_above_090x_rejected(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["peak_joint_torque_ratio"] = 0.95
        rep = validate_box_task_envelope(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("0.90x" in e for e in rep["errors"]))

    def test_06_unhashable_list_robot_profile_rejected_without_typeerror(self):
        cfg = copy.deepcopy(self.cfg)
        cfg["robot_profile"] = ["g1_29dof"]
        rep = validate_box_task_envelope(cfg)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("robot_profile" in e for e in rep["errors"]))

    def test_07_nan_inf_bool_in_config_rejected(self):
        for bad in (math.nan, math.inf, True):
            cfg = copy.deepcopy(self.cfg)
            cfg["box_mass_kg"] = bad
            self.assertFalse(validate_box_task_envelope(cfg)["passed"])

    def test_08_fsm_illegal_jump_rejected(self):
        fsm = BoxCarryFSM()
        res = fsm.transition(BoxCarryState.LIFT)
        self.assertFalse(res["transitioned"])
        self.assertEqual(fsm.state, BoxCarryState.APPROACH)

    def test_09_safe_abort_unconditionally_reachable_from_every_state(self):
        chain = [BoxCarryState.APPROACH, BoxCarryState.ALIGN, BoxCarryState.GRASP, BoxCarryState.LIFT, BoxCarryState.CARRY, BoxCarryState.PLACE]
        for idx, st in enumerate(chain):
            fsm = BoxCarryFSM()
            for step_st in chain[: idx + 1]:
                fsm.transition(step_st)
            res = fsm.transition(BoxCarryState.SAFE_ABORT, torso_grav_z=math.nan)
            self.assertTrue(res["transitioned"])
            self.assertEqual(fsm.state, BoxCarryState.SAFE_ABORT)

    def test_10_fsm_tilt_breach_forces_safe_abort(self):
        fsm = BoxCarryFSM(max_tilt_grav_z=-0.50)
        res = fsm.transition(BoxCarryState.ALIGN, torso_grav_z=-0.20)
        self.assertFalse(res["transitioned"])
        self.assertEqual(fsm.state, BoxCarryState.SAFE_ABORT)

    def test_11_fsm_out_of_unit_range_gravity_forces_safe_abort(self):
        fsm = BoxCarryFSM()
        res = fsm.transition(BoxCarryState.ALIGN, torso_grav_z=-2.0)
        self.assertFalse(res["transitioned"])
        self.assertEqual(fsm.state, BoxCarryState.SAFE_ABORT)

    def test_12_non_monotonic_replay_timestamp_rejected(self):
        bad = copy.deepcopy(self.replay)
        bad["steps"][3]["t_s"] = 1.0
        rep = evaluate_replay_log(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("monotonic" in e for e in rep["errors"]))

    def test_13_incomplete_non_aborted_cycle_rejected(self):
        bad = copy.deepcopy(self.replay)
        bad["steps"] = bad["steps"][:3]
        rep = evaluate_replay_log(bad)
        self.assertFalse(rep["passed"])
        self.assertTrue(any("did not traverse" in e for e in rep["errors"]))

    def test_14_explicit_safe_abort_replay_passes_cleanly(self):
        ab = copy.deepcopy(self.replay)
        ab["steps"] = ab["steps"][:3] + [{"t_s": 3.0, "state": "safe_abort", "torso_grav_z": -0.92}]
        rep = evaluate_replay_log(ab)
        self.assertTrue(rep["passed"], rep)
        self.assertTrue(rep["summary"]["safe_aborted"])

    def test_15_non_dict_root_and_missing_run_id_rejected(self):
        self.assertFalse(evaluate_replay_log(["not_a_dict"])["passed"])
        bad = copy.deepcopy(self.replay)
        bad["run_id"] = "  "
        self.assertFalse(evaluate_replay_log(bad)["passed"])

    def test_16_cli_evaluate_strict_and_check_reach_pass(self):
        self.assertEqual(cli_main(["check-reach", "--config", str(CFG_PATH)]), 0)
        self.assertEqual(cli_main(["evaluate", "--replay", str(REPLAY_PATH), "--strict"]), 0)

    def test_17_cli_evaluate_strict_exits_1_on_defect(self):
        bad = copy.deepcopy(self.replay)
        bad["task_config"]["box_mass_kg"] = 9.0
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "bad_replay.json"
            fp.write_text(json.dumps(bad), encoding="utf-8")
            self.assertEqual(cli_main(["evaluate", "--replay", str(fp)]), 0)
            self.assertEqual(cli_main(["evaluate", "--replay", str(fp), "--strict"]), 1)

    def test_18_cli_corrupt_json_returns_structured_json_exit_1(self):
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "corrupt.json"
            fp.write_text("{not valid json", encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main(["evaluate", "--replay", str(fp), "--strict"])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertFalse(payload["passed"])
            self.assertIn("error", payload)

    def test_19_huge_json_integers_in_mass_timestamp_and_grav_z_do_not_crash(self):
        huge = 10 ** 400
        bad = copy.deepcopy(self.replay)
        bad["task_config"]["box_mass_kg"] = huge
        bad["steps"][1]["t_s"] = huge
        bad["steps"][2]["torso_grav_z"] = huge
        rep = evaluate_replay_log(bad)
        self.assertFalse(rep["passed"])
        self.assertGreaterEqual(len(rep["errors"]), 3)
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "huge_replay.json"
            fp.write_text(json.dumps(bad), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main(["evaluate", "--replay", str(fp), "--strict"])
            self.assertEqual(rc, 1)
            payload = json.loads(buf.getvalue())
            self.assertFalse(payload["passed"])

    def test_20_huge_int_check_reach_cli_returns_structured_json(self):
        bad_cfg = copy.deepcopy(self.cfg)
        bad_cfg["box_mass_kg"] = 10 ** 400
        with tempfile.TemporaryDirectory() as td:
            fp = Path(td) / "huge_cfg.json"
            fp.write_text(json.dumps(bad_cfg), encoding="utf-8")
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main(["check-reach", "--config", str(fp)])
            self.assertEqual(rc, 1)
            self.assertFalse(json.loads(buf.getvalue())["passed"])


if __name__ == "__main__":
    unittest.main()
