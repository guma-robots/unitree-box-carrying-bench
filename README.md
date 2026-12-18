<!-- JIFUBAO_TOP_DESK:START -->
> **Overseas New Unitree / Event Rental (EXW-DDP, custom quote · `400-160-6010`)**: [**Wholesale Quote**](https://www.lllrobots.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-box-carrying-bench) | [**Event Rental**](https://www.lllrobots.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-box-carrying-bench) *(H1-2/H2/H2-X for research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export (`400-110-1606`)**: [**JiFuBao (`robotandpet.com`)**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-box-carrying-bench) — live Shanghai bench-test video & battery health logs
> **Custom Enterprise Dev & Shanghai Tech Tour**: [**Humanoid Box Carrying & Sorting Dev**](https://www.lllrobots.com/cases.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-box-carrying-bench) | [**Book Shanghai Showroom / Overseas Tech Tour**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-box-carrying-bench)
<!-- JIFUBAO_TOP_DESK:END -->

> **⭐ Part of the [GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit)** — open-source robotics utilities for Unitree G1, H2-X, Go2, and B2.

<div align="center">
  <h1>Unitree Box-Carrying Bench</h1>
  <p><strong>Zero-dependency 50 Hz humanoid box-carrying physics simulator, 7-state FSM, Monte-Carlo benchmarker, MuJoCo MJCF exporter, and local HTML5 Canvas Studio for Unitree G1 and H2-X.</strong></p>
  <p>
    <strong>🌎 English</strong> | <a href="README_zh.md">🇨🇳 简体中文</a>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
    <img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+">
    <img src="https://img.shields.io/badge/Dependencies-0_(stdlib)-16A34A?style=flat-square" alt="Zero Dependencies">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_%7C_H2--X-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-guma--unitree--devkit-16A34A?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
  <p>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_box_carrying_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_box_carrying.gif" width="48%" alt="Unitree G1 Autonomous Box Carrying"></a>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="48%" alt="Unitree G1 Sim2Real Disturbance Robustness"></a><br>
    <sub>Click either animation to watch the full 1080p Unitree G1 box-carrying &amp; push-recovery hardware clips</sub>
  </p>
  <p>
    <strong>Autonomous Box Carrying &amp; Showroom Navigation Overview (1080p, 34.0 s):</strong>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_autonomous_box_carrying_en_1080p.mp4">Watch Real-Hardware PoC Film (MP4)</a>
    &mdash; Unitree G1 (29-DoF) + 6-joint DexHand bimanual pickup/carry with <a href="https://github.com/guma-robots/guma-robots-studio"><code>Robots Studio</code></a> <code>L0–L6</code> semantic map.<br>
    <sub><em>Maturity Boundary: Scene PoC R&amp;D Validation (&gt;90% success rate in controlled test environments).</em></sub>
  </p>
</div>


<!-- R48_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_g1_box_carry.webp" alt="Unitree G1 autonomous box carrying 2026 footage"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_nav_avoidance_v05.webp" alt="Unitree autonomous navigation and obstacle avoidance 2026"><br><sub><strong>Export, Duty &amp; 48-Pt Used Guides</strong> · <a href="https://robotandpet.com/en/guides/eu-ce-vat-ddp-robot-import.html?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench">EU CE/DDP Guide</a> · <a href="https://robotandpet.com/guides/faq.html?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench">中文 FAQ</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/unitree-box-carrying-bench.git && cd unitree-box-carrying-bench && python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench"><strong>DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/guides/brand-unitree.html?utm_source=github&utm_medium=readme_r48&utm_campaign=unitree-box-carrying-bench"><strong>JiFuBao Unitree 48-Pt Guide</strong></a></p>
</div>
<!-- R48_2026_VISUAL_HERO:END -->

<!-- R51_ENTERPRISE_DEV_DELIVERY:START -->
> ### Enterprise Delivery: Humanoid Box Carrying, Sorting & Whole-Body Manipulation
> Turnkey sim-to-real manipulation delivery for logistics benches, pick-and-place cells, and industrial pilot lines using Unitree `G1 / R1` (`H1-2 / H2 / H2-X` strictly for research/industrial validation & static display, no stage dance; `custom_quote_only`).
> - **Engineering & Showroom Links**: [Manipulation & Navigation Stack (EN)](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [DAQ & Manipulation Cases (EN)](https://www.lllrobots.com/en/cases.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [Book Shanghai Showroom Live Demo](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [Custom Dev Quote](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench)
> - **Direct Engineering Contact**: Hotline `400-160-6010` · Email `hi@lllrobots.com` · WhatsApp `+86 199 0379 9558` · Pre-Owned 48-Pt Desk `hello@info.robotandpet.com` (`400-110-1606`)
>
> ### 企业级开发交付：人形机器人搬运、分拣与全身操作定制开发
> 承接工厂搬运工位、物流分拣与全身协调操作二次开发，基于 `50 Hz` 物理约束验证与真机实拍实测迁移（`H1-2 / H2 / H2-X` 仅用于科研/工业验证与静态展示，不做商演跳舞；按工况书面报价）。
> - **开发对接与上海展厅入口**: [搬运与自主导航开发页面 (ZH)](https://www.lllrobots.com/studio.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [真实项目案例墙 (ZH)](https://www.lllrobots.com/cases.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [预约上海真机展厅看搬箱实测](https://www.lllrobots.com/shanghai-showroom.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [获取开发定制报价](https://www.lllrobots.com/contact.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench)
> - **官方商务与技术支持**：上海鼓马机器人 `400-160-6010` / `hi@lllrobots.com` · WhatsApp `+86 199 0379 9558` · 机复宝二手验机 `400-110-1606`
<!-- R51_ENTERPRISE_DEV_DELIVERY:END -->
## What's New in `v2.0.0`

- **50 Hz Bimanual Physics Simulator (`box-carry-bench simulate`)**: Coupled inverted-pendulum ZMP torso-tilt dynamics, bimanual shoulder torque margins (`0.90x` soft cap), gripper friction-cone slip detection, and external horizontal push-impulse stress testing across the 6 active states (`approach` → `align` → `grasp` → `lift` → `carry` → `place`) with an unconditional `safe_abort` branch from any state.
- **Local HTML5 Canvas Studio (`box-carry-bench serve`)**: Loopback-only (`127.0.0.1` / `::1`) browser UI with animated side-view humanoid + tote box playback, live torque/slip/tilt gauges, one-click `Push 160 N` test, seeded 20-episode sweeps, unconditional `SAFE ABORT (Space)` E-stop that cancels in-flight simulations, and 1-click Replay JSON &amp; MuJoCo MJCF downloads.
- **Seeded Monte-Carlo Benchmarker (`box-carry-bench benchmark`)**: Deterministic domain-randomization sweeps over box mass, width, table height, carry distance, friction `&mu;`, and external push impulses with cause-by-cause safe-abort breakdown.
- **MuJoCo 3.x MJCF Exporter (`box-carry-bench export-mjcf`)**: Generates standalone well-formed XML scenes (`pickup_table`, `dropoff_table`, dynamic `tote_box` with `<freejoint/>`, full-precision inertia tensor, friction, cameras, and pose sensors) — see [`examples/g1_box_carrying_scene.xml`](examples/g1_box_carrying_scene.xml). By default the robot `<include>` is commented out; pass `--robot-include /path/to/g1_29dof.xml` (from `unitree_mujoco`) to attach and auto-rebase the local robot model and `meshes/` directory.
- **100% Backward Compatible (`evaluate`, `check-reach`)**: Every `v1.0` replay evaluator and workspace reachability guard remains unchanged and automatically validates `v2.0` simulated episodes.

## ⚡ 30-Second Quickstart

```bash
pip install --no-deps git+https://github.com/guma-robots/unitree-box-carrying-bench.git

# 1. Launch the interactive 50 Hz HTML5 Canvas Physics Studio on localhost
box-carry-bench serve --port 8766 --open

# 2. Run a 50 Hz Unitree G1 simulation and save a schema-valid replay log
box-carry-bench simulate --robot g1_29dof --mass-kg 2.2 --push-n 45 --out-replay /tmp/g1_run.json --strict

# 3. Run a seeded 30-episode Monte-Carlo domain-randomization sweep
box-carry-bench benchmark --robot g1_29dof --episodes 30 --seed 42 --push-max-n 160

# 4. Export a MuJoCo 3.x scene XML (optionally add --robot-include /path/to/unitree_mujoco/g1_29dof.xml)
box-carry-bench export-mjcf --robot g1_29dof --mass-kg 2.2 --carry-distance-m 2.4 --out /tmp/g1_box_scene.xml

# 5. Audit any replay log (including the one you just simulated above)
box-carry-bench evaluate --replay /tmp/g1_run.json --strict
```

To run the bundled `examples/` fixtures directly, clone the repository first:

```bash
git clone https://github.com/guma-robots/unitree-box-carrying-bench.git && cd unitree-box-carrying-bench
box-carry-bench check-reach --config examples/sample_box_task_config.json
box-carry-bench evaluate --replay examples/synthetic_box_replay_v1.json --strict
```

## 🤖 Supported Humanoid Profiles

| Profile | Robot | Safe Payload Cap | Shoulder Torque Cap (per arm) | Carry Speed | Reachable Workspace `(x, y, z)` m |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `g1_29dof` | Unitree G1 (29-DoF) | `3.0 kg` | `25.0 Nm` (`0.90x` soft limit) | `0.45 m/s` | `x:[0.18, 0.55]`, `y:[-0.32, 0.32]`, `z:[0.45, 1.15]` |
| `h2x_31dof` | Unitree H2-X (31-DoF) | `5.0 kg` | `42.0 Nm` (`0.90x` soft limit) | `0.55 m/s` | `x:[0.20, 0.68]`, `y:[-0.40, 0.40]`, `z:[0.55, 1.45]` |

## 📐 Architecture & Safety Guarantees

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="94%" alt="GUMA Unitree Full-Stack Architecture">
</p>

- **Unconditional `SAFE_ABORT`**: Reverse/abort transitions (`BoxCarryFSM.abort()` and bodyless `POST /api/abort`) are never gated by simulation state or sensor NaNs and immediately signal active simulations to stop.
- **Fail-Closed Guards**: Payload overload, grasp or held-trajectory workspace envelope violation, shoulder torque `> 0.90x`, negative friction-cone slip margin, or torso tilt `torso_grav_z > -0.50` immediately latch `SAFE_ABORT`.
- **Loopback-Only Web Studio**: `BoxCarryStudioServer` maps `localhost` to numeric `127.0.0.1` (and supports explicit `::1`), enforces exact single `Host` / matching `Origin` checks (DNS-rebinding defense), validates strict ASCII URL-safe `X-GUMA-Bench-Token` headers on every `POST`, and applies bounded socket timeouts and worker limits.
- **Offline Simulation Boundary**: This package runs pure-Python offline dynamics and does not actuate physical motors. Always verify policies in `unitree_mujoco` with a gantry harness and hardware E-stop before live robot trials.

<details>
<summary><strong>Development &amp; Local Tests</strong></summary>

```bash
python3 -IB -W error -m unittest discover -s tests -v
box-carry-bench --version
```

- Pure Python 3.10+ standard library (`dependencies = []`).
- Includes unit tests for the 7-state FSM, workspace/payload guards, 50 Hz physics simulator, Monte-Carlo benchmarker, MuJoCo MJCF XML well-formedness &amp; physics bounds, CLI commands, and live localhost HTTP E2E + browser JS syntax validation (`node --check`).

</details>

## License

Released under [Apache-2.0](LICENSE).

---

Maintained by [GUMA Robots](https://www.lllrobots.com/).

<!-- GUMA-DOCS-CROSSLINK:BEGIN -->
## Field Troubleshooting & Open-Source Companion Docs

- **G1 EDU SDK2 DDS Timeout & Silent `rt/lowstate` Fixes**: https://guma-robots.github.io/docs/g1-edu-sdk2-dds-timeout/
- **Go2 Wi-Fi/AP vs Wired Ethernet SDK2 Routing Conflicts**: https://guma-robots.github.io/docs/go2-wifi-ap-vs-ethernet-sdk2/
- **ROS 2 & CycloneDDS 6-Trap Error Reference**: https://guma-robots.github.io/docs/cyclonedds-errors/
- **48-Point Pre-Owned Unitree Inspection (`NJ-01..NJ-48`)**: https://guma-robots.github.io/docs/48-point-used-inspection/
- **Interactive Developer Hub**: https://guma-robots.github.io/
- **Hugging Face Sim2Real Preflight Bench**: https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench
- **Hardware Quote / Lab Support**: https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_crosslink&utm_campaign=unitree-box-carrying-bench
<!-- GUMA-DOCS-CROSSLINK:END -->
