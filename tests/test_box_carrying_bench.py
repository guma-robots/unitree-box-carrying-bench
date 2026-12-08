import contextlib
import copy
import http.client
import io
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

import box_carrying_bench
from box_carrying_bench.cli import main as cli_main
from box_carrying_bench.evaluator import evaluate_replay_log
from box_carrying_bench.fsm import BoxCarryFSM, BoxCarryState
from box_carrying_bench.kinematics_guard import validate_box_task_envelope
from box_carrying_bench.mjcf_export import build_mujoco_scene_xml, export_mujoco_scene
from box_carrying_bench.simulator import run_benchmark_suite, simulate_box_episode
from box_carrying_bench.web_studio import BoxCarryStudioServer, CSRF_HEADER, create_studio_server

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

    # --- v2.0.0 Physics Simulator, Benchmarker, MJCF Exporter, CLI & Web Studio Tests ---

    def test_21_v2_nominal_g1_and_h2x_episodes_pass_replay_evaluator(self):
        self.assertEqual(box_carrying_bench.__version__, "2.0.0")
        for profile, mass in (("g1_29dof", 2.2), ("h2x_31dof", 4.2)):
            ep = simulate_box_episode(profile, box_mass_kg=mass, push_impulse_n=35.0)
            s = ep["summary"]
            self.assertTrue(s["completed_cycle"], (profile, s))
            self.assertFalse(s["safe_aborted"])
            self.assertTrue(s["replay_passed"], ep["eval_report"])
            self.assertGreater(s["frame_count"], 200)
            self.assertLess(s["peak_torque_ratio"], 0.90)
            self.assertGreater(s["min_slip_margin"], 0.0)
            self.assertTrue(evaluate_replay_log(ep["replay"])["passed"])

    def test_22_v2_heavy_push_triggers_deterministic_tilt_safe_abort(self):
        ep = simulate_box_episode("g1_29dof", box_mass_kg=2.2, push_impulse_n=180.0, push_at_s=4.5)
        s = ep["summary"]
        self.assertFalse(s["completed_cycle"])
        self.assertTrue(s["safe_aborted"])
        self.assertEqual(s["abort_reason"], "tilt_limit_exceeded")
        self.assertEqual(s["final_state"], "safe_abort")
        self.assertTrue(s["replay_passed"], ep["eval_report"])

    def test_23_v2_low_friction_triggers_gripper_slip_safe_abort(self):
        ep = simulate_box_episode("g1_29dof", box_mass_kg=2.4, friction_mu=0.18)
        s = ep["summary"]
        self.assertFalse(s["completed_cycle"])
        self.assertTrue(s["safe_aborted"])
        self.assertEqual(s["abort_reason"], "gripper_slip_detected")
        self.assertLess(s["min_slip_margin"], 0.0)
        self.assertTrue(s["replay_passed"], ep["eval_report"])

    def test_24_v2_payload_overload_triggers_safe_abort_and_envelope_fail(self):
        ep = simulate_box_episode("g1_29dof", box_mass_kg=4.5)
        s = ep["summary"]
        self.assertFalse(s["completed_cycle"])
        self.assertTrue(s["safe_aborted"])
        self.assertEqual(s["abort_reason"], "payload_limit_exceeded")
        self.assertFalse(s["replay_passed"])

    def test_25_v2_seeded_benchmark_suite_is_deterministic(self):
        r1 = run_benchmark_suite("g1_29dof", episodes=12, seed=99, push_max_n=180.0)
        r2 = run_benchmark_suite("g1_29dof", episodes=12, seed=99, push_max_n=180.0)
        self.assertEqual(r1, r2)
        agg = r1["aggregate"]
        self.assertEqual(agg["completed_cycles"] + agg["safe_aborts"], 12)
        self.assertGreaterEqual(agg["success_rate_pct"], 0.0)
        self.assertLessEqual(agg["success_rate_pct"], 100.0)

    def test_26_v2_mjcf_exporter_produces_valid_xml_with_exact_physics_params(self):
        xml_str = build_mujoco_scene_xml(
            "g1_29dof",
            box_mass_kg=2.5,
            box_width_m=0.32,
            carry_distance_m=3.0,
            friction_mu=0.62,
            scene_name="test_g1_carry",
            robot_include_path="g1_29dof.xml",
        )
        root = ET.fromstring(xml_str)
        self.assertEqual(root.tag, "mujoco")
        self.assertEqual(root.attrib["model"], "test_g1_carry")
        inc = root.find("include")
        self.assertIsNotNone(inc)
        self.assertEqual(inc.attrib["file"], "g1_29dof.xml")
        tote = root.find(".//geom[@name='tote_box_geom']")
        self.assertIsNotNone(tote)
        self.assertAlmostEqual(float(tote.attrib["mass"]), 2.5, places=6)
        self.assertAlmostEqual(float(tote.attrib["friction"].split()[0]), 0.62, places=6)

        with tempfile.TemporaryDirectory() as td:
            out_xml = Path(td) / "scene.xml"
            rep = export_mujoco_scene(out_xml, robot_profile="h2x_31dof", box_mass_kg=4.0, carry_distance_m=2.8)
            self.assertTrue(rep["passed"])
            self.assertTrue(out_xml.exists())
            parsed = ET.fromstring(out_xml.read_text(encoding="utf-8"))
            self.assertEqual(parsed.tag, "mujoco")

    def test_27_v2_mjcf_rejects_bad_scene_name_and_control_chars(self):
        with self.assertRaises(ValueError):
            build_mujoco_scene_xml("g1_29dof", scene_name='bad"name')
        with self.assertRaises(ValueError):
            build_mujoco_scene_xml("g1_29dof", robot_include_path="bad\npath.xml")

    def test_28_v2_cli_simulate_benchmark_export_mjcf_and_version(self):
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            replay_out = td_path / "sim_replay.json"
            telem_out = td_path / "sim_telem.json"
            bench_out = td_path / "bench.json"
            mjcf_out = td_path / "scene.xml"

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main([
                    "simulate", "--robot", "g1_29dof", "--mass-kg", "2.2",
                    "--out-replay", str(replay_out), "--out-telemetry", str(telem_out), "--strict",
                ])
            self.assertEqual(rc, 0, buf.getvalue())
            self.assertTrue(replay_out.exists() and telem_out.exists())
            self.assertEqual(cli_main(["evaluate", "--replay", str(replay_out), "--strict"]), 0)

            # Aliasing same file for out-replay & out-telemetry must be rejected cleanly
            buf_alias = io.StringIO()
            with contextlib.redirect_stdout(buf_alias):
                rc_alias = cli_main([
                    "simulate", "--out-replay", str(replay_out), "--out-telemetry", str(replay_out),
                ])
            self.assertEqual(rc_alias, 1)

            buf_b = io.StringIO()
            with contextlib.redirect_stdout(buf_b):
                rc_b = cli_main(["benchmark", "--robot", "h2x_31dof", "--episodes", "6", "--seed", "7", "--out", str(bench_out)])
            self.assertEqual(rc_b, 0)
            self.assertEqual(json.loads(bench_out.read_text(encoding="utf-8"))["episodes"], 6)

            buf_m = io.StringIO()
            with contextlib.redirect_stdout(buf_m):
                rc_m = cli_main(["export-mjcf", "--robot", "g1_29dof", "--out", str(mjcf_out)])
            self.assertEqual(rc_m, 0)
            self.assertEqual(ET.fromstring(mjcf_out.read_text(encoding="utf-8")).tag, "mujoco")

    def test_29_v2_web_studio_rejects_non_loopback_bind(self):
        for bad_host in ("0.0.0.0", "192.0.2.10", "::", "example.com"):
            with self.assertRaises(ValueError):
                BoxCarryStudioServer((bad_host, 0))
        with self.assertRaises(ValueError):
            create_studio_server(host="0.0.0.0", port=0)

    def test_30_v2_web_studio_live_http_e2e_and_security_controls(self):
        srv = create_studio_server(host="127.0.0.1", port=0)
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            port = srv.server_port
            tok = srv.csrf_token

            # 1. GET / returns HTML studio & embedded JS passes node --check if node is installed
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/")
            r = conn.getresponse()
            html = r.read().decode("utf-8")
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertIn("Unitree Box-Carrying Studio", html)
            self.assertEqual(r.getheader("X-Frame-Options"), "DENY")

            script_match = re.search(r"<script>(.*?)</script>", html, re.DOTALL)
            self.assertIsNotNone(script_match)
            node_bin = shutil.which("node")
            if node_bin:
                with tempfile.NamedTemporaryFile("w", suffix=".js", encoding="utf-8", delete=False) as tf:
                    tf.write(script_match.group(1))
                    js_path = Path(tf.name)
                try:
                    proc = subprocess.run([node_bin, "--check", str(js_path)], capture_output=True, text=True)
                    self.assertEqual(proc.returncode, 0, proc.stderr)
                finally:
                    js_path.unlink(missing_ok=True)

            # 2. DNS-rebinding Host rejection -> 403
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/api/profiles", headers={"Host": "evil.example:8766"})
            r = conn.getresponse()
            r.read()
            conn.close()
            self.assertEqual(r.status, 403)

            # 3. Cross-origin Origin rejection -> 403
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/api/profiles", headers={"Origin": "https://evil.example"})
            r = conn.getresponse()
            r.read()
            conn.close()
            self.assertEqual(r.status, 403)

            # 4. Missing CSRF token and non-ASCII CSRF token -> 403 JSON (no crash)
            for hdrs in ({}, {CSRF_HEADER: "invalid-token"}):
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("POST", "/api/simulate", body="{}", headers={"Content-Type": "application/json", **hdrs})
                r = conn.getresponse()
                body = json.loads(r.read().decode("utf-8"))
                conn.close()
                self.assertEqual(r.status, 403)
                self.assertFalse(body["passed"])

            # 5. Valid POST /api/simulate, /api/benchmark, /api/export-mjcf, /api/abort
            valid_hdrs = {
                "Content-Type": "application/json",
                CSRF_HEADER: tok,
                "Origin": f"http://127.0.0.1:{port}",
            }

            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/simulate", body=json.dumps({"robot_profile": "g1_29dof", "box_mass_kg": 2.2}), headers=valid_hdrs)
            r = conn.getresponse()
            sim_data = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertTrue(sim_data["summary"]["completed_cycle"])

            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/benchmark", body=json.dumps({"robot_profile": "g1_29dof", "episodes": 5, "seed": 11}), headers=valid_hdrs)
            r = conn.getresponse()
            bench_data = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertEqual(bench_data["episodes"], 5)

            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/export-mjcf", body=json.dumps({"robot_profile": "h2x_31dof", "box_mass_kg": 4.0}), headers=valid_hdrs)
            r = conn.getresponse()
            mjcf_data = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertEqual(ET.fromstring(mjcf_data["xml"]).tag, "mujoco")

            # Unconditional E-stop POST /api/abort
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/abort", body=json.dumps({"reason": "e2e_test_estop"}), headers=valid_hdrs)
            r = conn.getresponse()
            ab_data = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertEqual(ab_data["state"], "safe_abort")
            self.assertTrue(ab_data["transitioned"])

            # Non-finite JSON constant rejected cleanly with 400
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/simulate", body='{"box_mass_kg": NaN}', headers=valid_hdrs)
            r = conn.getresponse()
            err_data = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 400)
            self.assertFalse(err_data["passed"])
        finally:
            srv.shutdown()
            srv.server_close()
            th.join(timeout=3)

    def test_31_v2_hand_grasp_and_lift_height_workspace_enforced(self):
        # 1.14m table + 0.24m box -> 1.26m hand grasp > 1.15m G1 workspace cap
        ep = simulate_box_episode("g1_29dof", box_mass_kg=2.0, table_height_m=1.14, box_height_m=0.24)
        self.assertFalse(ep["summary"]["completed_cycle"])
        self.assertTrue(ep["summary"]["safe_aborted"])
        self.assertEqual(ep["summary"]["abort_reason"], "workspace_envelope_violation")
        self.assertFalse(ep["summary"]["replay_passed"])
        self.assertAlmostEqual(ep["replay"]["task_config"]["grasp_target_xyz_m"][2], 1.26, places=6)

    def test_32_v2_full_precision_safety_inputs_never_round_across_thresholds(self):
        over = simulate_box_episode("g1_29dof", box_mass_kg=3.00001)
        self.assertTrue(over["summary"]["safe_aborted"])
        self.assertEqual(over["summary"]["abort_reason"], "payload_limit_exceeded")
        self.assertEqual(over["replay"]["task_config"]["box_mass_kg"], 3.00001)
        self.assertFalse(over["summary"]["replay_passed"])

        tiny = simulate_box_episode("g1_29dof", box_mass_kg=1e-6)
        self.assertTrue(tiny["summary"]["completed_cycle"])
        self.assertEqual(tiny["replay"]["task_config"]["box_mass_kg"], 1e-6)
        self.assertTrue(tiny["summary"]["replay_passed"])

    def test_33_v2_substep_push_integration_and_custom_policy_alignment(self):
        # 0.05s push starting at 0.025s must still deliver full 100*0.05 = 5.0 N*s impulse at 10 Hz
        ep = simulate_box_episode(
            "g1_29dof",
            box_mass_kg=2.2,
            push_impulse_n=100.0,
            push_at_s=0.025,
            push_duration_s=0.05,
            hz=10,
        )
        self.assertAlmostEqual(ep["summary"]["push_applied_impulse_ns"], 5.0, places=3)

        # Out-of-episode push reports explicit warning and zero applied impulse
        late = simulate_box_episode("g1_29dof", box_mass_kg=2.2, push_impulse_n=80.0, push_at_s=25.0)
        self.assertEqual(late["summary"]["push_applied_impulse_ns"], 0.0)
        self.assertTrue(any("after episode end" in w for w in late["summary"]["warnings"]))

        # Custom soft_limit_ratio policy aligns simulator outcome and replay audit
        relaxed = simulate_box_episode("g1_29dof", box_mass_kg=2.9, soft_limit_ratio=1.0)
        self.assertTrue(relaxed["summary"]["completed_cycle"])
        self.assertTrue(relaxed["summary"]["replay_passed"])

    def test_34_v2_benchmark_seed_bounds_and_full_precision_sampling(self):
        with self.assertRaises(ValueError):
            run_benchmark_suite("g1_29dof", episodes=2, seed=10 ** 4500)
        rep = run_benchmark_suite(
            "g1_29dof",
            episodes=10,
            seed=7,
            push_max_n=0.09,
            min_friction_mu=0.2504,
            max_friction_mu=0.2508,
        )
        for item in rep["results"]:
            self.assertGreaterEqual(item["friction_mu"], 0.2504)
            self.assertLessEqual(item["friction_mu"], 0.2508)
            self.assertLessEqual(item["push_impulse_n"], 0.09)

    def test_35_v2_mjcf_bounds_non_overlapping_tables_and_rebase(self):
        with self.assertRaises(ValueError):
            build_mujoco_scene_xml("g1_29dof", box_mass_kg=1e-6)
        with self.assertRaises(ValueError):
            build_mujoco_scene_xml("g1_29dof", scene_name="bad_newline\n")
        with self.assertRaises(ValueError):
            build_mujoco_scene_xml("g1_29dof", robot_include_path="bad\ufffe.xml")

        # 0.50m carry distance must have strictly non-overlapping tabletops
        xml_short = build_mujoco_scene_xml("g1_29dof", carry_distance_m=0.50, box_depth_m=0.28)
        root = ET.fromstring(xml_short)
        p_body = root.find(".//body[@name='pickup_table']")
        d_body = root.find(".//body[@name='dropoff_table']")
        p_top = root.find(".//geom[@name='pickup_top']")
        px = float(p_body.attrib["pos"].split()[0])
        dx = float(d_body.attrib["pos"].split()[0])
        half_x = float(p_top.attrib["size"].split()[0])
        self.assertGreater((dx - half_x) - (px + half_x), 0.05)

        # Rebasing local robot include + meshes directory
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            robot_dir = td_path / "unitree_robots" / "g1"
            (robot_dir / "meshes").mkdir(parents=True)
            robot_xml = robot_dir / "g1_29dof.xml"
            robot_xml.write_text("<mujoco/>", encoding="utf-8")
            out_scene = td_path / "scenes" / "carry.xml"
            rep = export_mujoco_scene(out_scene, robot_profile="g1_29dof", robot_include_path=str(robot_xml))
            self.assertTrue(rep["passed"])
            self.assertEqual(rep["robot_include"], "../unitree_robots/g1/g1_29dof.xml")
            self.assertEqual(rep["meshdir"], "../unitree_robots/g1/meshes")

    def test_36_v2_cli_atomic_staging_and_v1_error_schema_compat(self):
        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            existing_replay = td_path / "existing.json"
            existing_replay.write_text('{"sentinel": true}\n', encoding="utf-8")
            bad_telem_dir = td_path / "telem_dir"
            bad_telem_dir.mkdir()

            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                rc = cli_main([
                    "simulate",
                    "--out-replay", str(existing_replay),
                    "--out-telemetry", str(bad_telem_dir),
                ])
            self.assertEqual(rc, 1)
            # Existing replay must NOT be clobbered when telemetry destination is a directory
            self.assertEqual(json.loads(existing_replay.read_text(encoding="utf-8")), {"sentinel": True})

            # Legacy evaluate missing file retains guma_box_cli/1.0.0 schema
            buf2 = io.StringIO()
            with contextlib.redirect_stdout(buf2):
                rc2 = cli_main(["evaluate", "--replay", str(td_path / "missing.json")])
            self.assertEqual(rc2, 1)
            self.assertEqual(json.loads(buf2.getvalue())["schema"], "guma_box_cli/1.0.0")

            # Legacy check-reach rejects NaN JSON strictly
            nan_cfg = td_path / "nan.json"
            nan_cfg.write_text('{"robot_profile": NaN}', encoding="utf-8")
            buf3 = io.StringIO()
            with contextlib.redirect_stdout(buf3):
                rc3 = cli_main(["check-reach", "--config", str(nan_cfg)])
            self.assertEqual(rc3, 1)
            self.assertEqual(json.loads(buf3.getvalue())["schema"], "guma_box_cli/1.0.0")

    def test_37_v2_web_studio_hardening_cancel_framing_and_non_ascii_csrf(self):
        import socket

        # localhost maps to numeric 127.0.0.1; bad custom CSRF rejected
        srv_loc = create_studio_server(host="localhost", port=0)
        try:
            self.assertEqual(srv_loc.bind_host, "127.0.0.1")
        finally:
            srv_loc.server_close()

        # Custom token matching placeholder text stays safe via single-pass substitution
        srv_tok = BoxCarryStudioServer(("127.0.0.1", 0), csrf_token="__PROFILES_JSON__")
        try:
            self.assertIn('const CSRF_TOKEN = "__PROFILES_JSON__";', srv_tok.studio_html)
            self.assertIn("g1_29dof", srv_tok.studio_html)
        finally:
            srv_tok.server_close()

        with self.assertRaises(ValueError):
            BoxCarryStudioServer(("127.0.0.1", 0), csrf_token="bad token with spaces")
        with self.assertRaises(ValueError):
            BoxCarryStudioServer(("127.0.0.1", 0), csrf_token="short")

        # Live server security & cancellation checks
        srv = create_studio_server(host="127.0.0.1", port=0)
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        try:
            port = srv.server_port
            tok = srv.csrf_token

            # Bodyless POST /api/abort cancels active simulation event
            ev = threading.Event()
            with srv.state_lock:
                srv.active_sim_events.add(ev)
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("POST", "/api/abort", headers={CSRF_HEADER: tok})
            r = conn.getresponse()
            ab = json.loads(r.read().decode("utf-8"))
            conn.close()
            self.assertEqual(r.status, 200)
            self.assertEqual(ab["state"], "safe_abort")
            self.assertTrue(ev.is_set())

            # Mismatched loopback Origin vs Host -> 403
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/api/profiles", headers={"Host": f"127.0.0.1:{port}", "Origin": f"http://localhost:{port}"})
            r = conn.getresponse()
            r.read()
            conn.close()
            self.assertEqual(r.status, 403)

            # Malformed Host port -> 403 JSON (no 500 crash)
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
            conn.request("GET", "/api/profiles", headers={"Host": "127.0.0.1:99999"})
            r = conn.getresponse()
            r.read()
            conn.close()
            self.assertEqual(r.status, 403)

            # 1e309 float overflow and deep JSON nesting -> 400 JSON
            hdrs = {"Content-Type": "application/json", CSRF_HEADER: tok}
            for bad_body in ('{"box_mass_kg": 1e309}', "[" * 1500 + "]" * 1500):
                conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
                conn.request("POST", "/api/simulate", body=bad_body, headers=hdrs)
                r = conn.getresponse()
                err = json.loads(r.read().decode("utf-8"))
                conn.close()
                self.assertEqual(r.status, 400)
                self.assertFalse(err["passed"])

            # Raw socket: real non-ASCII CSRF token -> 403 JSON (no TypeError)
            with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
                req = (
                    f"POST /api/simulate HTTP/1.1\r\n"
                    f"Host: 127.0.0.1:{port}\r\n"
                    f"{CSRF_HEADER}: ".encode("ascii")
                    + "令牌\u2603".encode("utf-8")
                    + b"\r\nContent-Length: 2\r\nConnection: close\r\n\r\n{}"
                )
                s.sendall(req)
                resp = s.recv(4096)
                self.assertIn(b"403", resp.splitlines()[0])

            # Raw socket: truncated body (declares 20 bytes, sends 2 then EOF) -> 400 JSON
            with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
                req = (
                    f"POST /api/simulate HTTP/1.1\r\n"
                    f"Host: 127.0.0.1:{port}\r\n"
                    f"{CSRF_HEADER}: {tok}\r\n"
                    f"Content-Length: 20\r\n"
                    f"Connection: close\r\n\r\n"
                    "{}"
                ).encode("ascii")
                s.sendall(req)
                s.shutdown(socket.SHUT_WR)
                resp = s.recv(4096)
                self.assertIn(b"400", resp.splitlines()[0])
        finally:
            srv.shutdown()
            srv.server_close()
            th.join(timeout=3)


if __name__ == "__main__":
    unittest.main()
