> **⭐ Part of the All-in-One [GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)** — install the complete Unitree engineering stack with one command, or try the **[Zero-Login 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=module_banner)**.

<div align="center">
  <h1>Unitree Box-Carrying Bench</h1>
  <p><strong>7-state humanoid loco-manipulation workflow, workspace &amp; payload checks, and replay benchmark for Unitree G1 and H2-X.</strong></p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
    <img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_%7C_H2--X-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-guma--unitree--devkit-16A34A?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
  <p>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_box_carrying_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_box_carrying.gif" width="82%" alt="Unitree G1 Autonomous Box Carrying"></a><br>
    <sub>Click the animation to watch the full 1080p Unitree G1 box-carrying clip</sub>
  </p>
</div>

## What It Does

- **7-State Manipulation Flow**: Structured `approach` → `align` → `grasp` → `lift` → `carry` → `place` → `safe_abort` state transitions for humanoid logistics tasks.
- **Workspace &amp; Payload Guard**: Validates box mass, dimensions, and dual-arm reachability before simulation or hardware trials on Unitree G1 and H2-X.
- **Simulation Replay Evaluator**: Scores recorded trajectories for stability, joint-limit margin (`0.90x`), and safe-abort transitions.

## ⚡ Quickstart

```bash
pip install --no-deps git+https://github.com/guma-robots/unitree-box-carrying-bench.git
box-carry-bench check-reach --config examples/sample_box_task_config.json
box-carry-bench evaluate --replay examples/synthetic_box_replay_v1.json --strict
```

## 🏗️ Where It Fits in GUMA Unitree Toolkit

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="96%" alt="GUMA Unitree Full-Stack Architecture">
</p>

This package powers the `guma bench` command inside **[GUMA Unitree Toolkit](https://github.com/guma-robots/guma-unitree-devkit)**. For turnkey deployment on genuine Unitree robots, explore **[GUMA Robots Studio](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-box-carrying-bench)**.

<details>
<summary><strong>Development &amp; Local Tests</strong></summary>

```bash
python3 -IB -m unittest discover -s tests -v
```

- Runs on Python 3.10+ standard library with no external runtime packages required.
- Simulation replay checks do not actuate physical motors; always validate on `unitree_mujoco` with a gantry and hardware E-stop before live robot trials.

</details>

## License

Code and documentation are released under [Apache-2.0](LICENSE). Optional commercial deployment and hardware integration are available via **GUMA Robots** ([`COMMERCIAL_LICENSE.md`](COMMERCIAL_LICENSE.md)).
