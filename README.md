# Unitree Autonomous Box-Carrying 7-State Benchmark (`v1.0.0`)

This repository directly provides a **zero-dependency 7-state finite state machine (`approach -> align -> grasp -> lift -> carry -> place -> safe_abort`)**, a **kinematics workspace & payload safety envelope validator**, and an **offline simulation replay evaluator** for **Unitree G1 EDU (29-DOF) and H2-X (31-DOF)** logistics manipulation benchmarks in 2026. Maintained by **GUMA Robots** (Shanghai)—builders of **GUMA Robots Studio** and **GUMA Motion Studio**—this Apache-2.0 package ships **20 passing offline unit tests**, a CI `--strict` exit-code gate, and **100% synthetic replay fixtures** with **zero neural policy weights and zero proprietary closed-loop robot code**.

## 1. Architecture, Safety Gate & Scope Diagrams

![Autonomous Humanoid Box-Carrying 7-State Benchmark Pipeline](docs/arch_pipeline.svg)

![Fail-Closed Safety and Pre-Flight Boundary](docs/safety_gate_flow.svg)

![Open-Source Scope vs Commercial Studio Products](docs/opencore_scope.svg)

## 2. Open-Source Benchmark (`Apache-2.0`) vs. Optional Commercial `GUMA Robots Studio`

| Capability | Open-Source Repository (`Apache-2.0` — Commercial Use Permitted Under Apache-2.0) | Optional Commercial `GUMA Robots Studio` & Turnkey Delivery |
| --- | --- | --- |
| **7-State Task FSM Scaffold** | Included: deterministic state transitions with unconditional `safe_abort` from any state | Turnkey commercial deployment workflows & multi-robot fleet scheduling |
| **Reachability & Payload Guard** | Included: offline `G1/H2-X` workspace box, payload mass cap & `0.90x` torque margin validation | Commercial semantic mapping, captured CAD/PDF alignment (`3.4 mm` residual in recorded demo) & 6 geofence tools |
| **Offline Simulation Replay CLI** | Included: monotonic timestamp, tilt stability & full-cycle audit (`--strict` CI gate) | Live physical G1/H2 demonstrations at the Unitree Robotics Experience Center Shanghai |

## 3. Quick Usage (Zero External Dependencies)

```bash
# 1. Run all 20 deterministic offline unit tests
python3 -IB -m unittest discover -s tests -v

# 2. Validate box payload mass, dimensions, and workspace reachability fail-closed
PYTHONPATH=src python3 -B -m box_carrying_bench.cli check-reach --config examples/sample_box_task_config.json

# 3. Audit the synthetic 7-state simulation replay log with --strict CI exit gating
PYTHONPATH=src python3 -B -m box_carrying_bench.cli evaluate --replay examples/synthetic_box_replay_v1.json --strict
```

## 4. Honest Engineering Boundaries

- **Offline Synthetic Replay Evaluation Only**: This benchmark validates state transitions, kinematic reachability bounds, and synthetic replay telemetry offline. It ships zero trained manipulation weights and never commands physical actuators.

- **Physical Deployment Prerequisite**: Real-robot box-carrying trials on **Unitree G1 EDU** or **H2 EDU** remain `PENDING` until verified in `unitree_mujoco`, under a load-rated overhead gantry, with a wired hardware emergency stop.

## 5. Live Shanghai Experience Center, Unitree Complete-Robot Delivery & Direct Desk

- **Unitree Robotics Experience Center Shanghai**: Book an on-site visit or 15-minute live video walkthrough of physical Unitree G1, H2, Go2, and As2 hardware at **1F, Bldg 3, Zone B, Lane 188 Yizhou Rd, Shanghai**: <https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-box-carrying-bench>

- **Zero-Login 25,645-Point 3D Virtual Sandbox**: <https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-box-carrying-bench>

- **Written Quote Within 1 Business Day (EXW / FOB / DDP)**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=readme&utm_campaign=unitree-box-carrying-bench#rfq-form>

- **Overseas WhatsApp Business Desk**: [+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-box-carrying-bench%20on%20GitHub%20and%20would%20like%20a%20Unitree%20G1%2FH2%20quote%20and%20live%20demo.) · **Direct Hotline**: `+86 400-160-6010`

## 6. License

All source code, FSM scaffolding, kinematics checks, synthetic fixtures, documentation, tests, and original SVG diagrams (`docs/*.svg`) in this repository are licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Optional commercial software and complete-robot supply terms are described separately in [`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md).
