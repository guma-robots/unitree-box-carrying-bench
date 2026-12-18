> **⭐ 属于 [GUMA Unitree Toolkit (`guma-unitree-devkit`)](https://github.com/guma-robots/guma-unitree-devkit) 开源工具套件** —— 面向宇树 G1、H2-X、Go2、B2 的开源机器人工程工具集。

<div align="center">
  <h1>Unitree Box-Carrying Bench</h1>
  <p><strong>零依赖 50 Hz 人形机器人搬箱物理仿真器、7 状态 FSM、蒙特卡洛域随机化压测工具、MuJoCo MJCF 场景导出器与本地 HTML5 Canvas 仿真工作台（适配 Unitree G1 / H2-X）。</strong></p>
  <p>
    <a href="README.md">🌎 English</a> | <strong>🇨🇳 简体中文</strong>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-Apache_2.0-2563EB?style=flat-square" alt="License"></a>
    <img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+">
    <img src="https://img.shields.io/badge/Dependencies-0_(stdlib)-16A34A?style=flat-square" alt="Zero Dependencies">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_%7C_H2--X-0F172A?style=flat-square" alt="Unitree G1 and H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/Toolkit-guma--unitree--devkit-16A34A?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
  <p>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_box_carrying_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_box_carrying.gif" width="48%" alt="Unitree G1 自主搬箱真机演示"></a>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="48%" alt="Unitree G1 Sim2Real 抗干扰演示"></a><br>
    <sub>点击动图可观看 1080p 宇树 G1 真机搬箱与外力推搡恢复视频</sub>
  </p>
  <p>
    <strong>自主搬箱与展厅导航真机实拍总览（1080P · 34.0 秒 · 纯英文技术标注）：</strong>
    <a href="https://www.lllrobots.com/assets/github-media/vid_g1_autonomous_box_carrying_en_1080p.mp4">观看 1080P 真机 PoC 实拍（MP4）</a>
    &mdash; Unitree G1（29-DoF）+ 6 自由度 DexHand 双臂搬箱与 <a href="https://github.com/guma-robots/guma-robots-studio"><code>Robots Studio</code></a> <code>L0–L6</code> 三维语义地图联动。<br>
    <sub><em>技术边界说明：双臂自主搬箱当前处于场景 PoC 研发验证阶段（受控测试环境成功率 &gt;90%）。</em></sub>
  </p>
</div>


<!-- R51_ENTERPRISE_DEV_DELIVERY:START -->
> ### Enterprise Delivery: Humanoid Box Carrying, Sorting & Whole-Body Manipulation
> Turnkey sim-to-real manipulation delivery for logistics benches, pick-and-place cells, and industrial pilot lines using Unitree `G1 / R1` (`H1-2 / H2 / H2-X` strictly for research/industrial validation & static display, no stage dance; `custom_quote_only`).
> - **Engineering & Showroom Links**: [Manipulation & Navigation Stack (EN)](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [DAQ & Manipulation Cases (EN)](https://www.lllrobots.com/en/cases.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [Book Shanghai Showroom Live Demo](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench) · [Custom Dev Quote](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=dev_card_r51&utm_campaign=unitree-box-carrying-bench)
> - **Direct Engineering Contact**: Hotline `400-160-6010` · Email `hi@lllrobots.com` · WhatsApp `+86 199 0379 9558` · Pre-Owned 48-Pt Desk `hello@info.robotandpet.com` (`400-110-1606`)
>
> ### 企业级开发交付：人形机器人搬运、分拣与全身操作定制开发
> 承接工厂搬运工位、物流分拣与全身协调操作二次开发，基于 `50 Hz` 物理约束验证与真机实拍闭环评测迁移（`H1-2 / H2 / H2-X` 仅用于科研/工业验证与静态展示，不做商演跳舞；按工况书面报价）。
> - **开发对接与上海展厅入口**: [搬运与自主导航开发页面 (ZH)](https://www.lllrobots.com/studio.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [真实项目案例墙 (ZH)](https://www.lllrobots.com/cases.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [预约上海真机展厅看搬箱实测](https://www.lllrobots.com/shanghai-showroom.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench) · [获取开发定制报价](https://www.lllrobots.com/contact.html?utm_source=github&utm_medium=dev_card_r51_zh&utm_campaign=unitree-box-carrying-bench)
> - **官方商务与技术支持**：上海鼓马机器人 `400-160-6010` / `hi@lllrobots.com` · WhatsApp `+86 199 0379 9558` · 机复宝二手验机 `400-110-1606`
<!-- R51_ENTERPRISE_DEV_DELIVERY:END -->
## `v2.0.0` 新增能力

- **50 Hz 双臂搬箱物理仿真器（`box-carry-bench simulate`）**：内置倒立摆 ZMP 躯干倾角动力学、双臂肩关节力矩安全裕度（`0.90x` 软上限）、夹爪摩擦锥防打滑校验，以及外力水平推搡冲击测试，完整驱动 6 个主流程状态（`approach` → `align` → `grasp` → `lift` → `carry` → `place`），并支持从任意状态无条件切入 `safe_abort`。
- **本地 HTML5 Canvas 仿真工作台（`box-carry-bench serve`）**：严格回环绑定（`127.0.0.1` / `::1`）的零依赖浏览器工作台，提供侧面人形+料箱动画回放、实时力矩/打滑/倾角仪表、一键 `Push 160 N` 抗推压测、20 轮随机压测、立即中止在途仿真的无条件 `SAFE ABORT (Space)` 急停，以及一键导出 Replay JSON 和 MuJoCo MJCF。
- **可复现蒙特卡洛域随机化压测（`box-carry-bench benchmark`）**：固定随机种子批量扫描箱重、箱宽、桌高、搬运距离、摩擦系数 `&mu;` 与外力冲击，按原因统计安全中止分布（倾角/打滑/超载/力矩）。
- **MuJoCo 3.x MJCF 场景导出器（`box-carry-bench export-mjcf`）**：生成独立良构 XML 场景（取料台、落料台、带 `<freejoint/>` 与全精度惯量张量的动态 `tote_box`、相机与位姿传感器），示例见 [`examples/g1_box_carrying_scene.xml`](examples/g1_box_carrying_scene.xml)。默认导出的场景将机器人 `<include>` 保持注释以便独立预览；接入 `unitree_mujoco` 资产时传入 `--robot-include /path/to/g1_29dof.xml` 即可自动重算相对路径与 `meshes/` 目录。
- **100% 兼容 `v1.0`（`evaluate`、`check-reach`）**：原有离线回放审计与可达空间校验命令完全保留，并自动校验 `v2.0` 仿真输出的回放日志。

## ⚡ 30 秒快速上手

```bash
pip install --no-deps git+https://github.com/guma-robots/unitree-box-carrying-bench.git

# 1. 启动本地 50 Hz HTML5 Canvas 交互式仿真工作台
box-carry-bench serve --port 8766 --open

# 2. 运行一次 50 Hz Unitree G1 搬箱仿真并保存回放日志
box-carry-bench simulate --robot g1_29dof --mass-kg 2.2 --push-n 45 --out-replay /tmp/g1_run.json --strict

# 3. 运行可复现的 30 轮蒙特卡洛域随机化压测
box-carry-bench benchmark --robot g1_29dof --episodes 30 --seed 42 --push-max-n 160

# 4. 导出 MuJoCo 3.x 场景 XML（可附加 --robot-include /path/to/unitree_mujoco/g1_29dof.xml）
box-carry-bench export-mjcf --robot g1_29dof --mass-kg 2.2 --carry-distance-m 2.4 --out /tmp/g1_box_scene.xml

# 5. 审计任意回放日志（含上方刚生成的仿真结果）
box-carry-bench evaluate --replay /tmp/g1_run.json --strict
```

如需直接运行仓库内置的 `examples/` 示例文件，请先克隆仓库：

```bash
git clone https://github.com/guma-robots/unitree-box-carrying-bench.git && cd unitree-box-carrying-bench
box-carry-bench check-reach --config examples/sample_box_task_config.json
box-carry-bench evaluate --replay examples/synthetic_box_replay_v1.json --strict
```

## 🤖 支持的人形机器人配置

| 配置名 | 机型 | 安全负载上限 | 单臂肩关节力矩上限 | 搬运行走速度 | 双臂可达工作空间 `(x, y, z)` m |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `g1_29dof` | Unitree G1 (29-DoF) | `3.0 kg` | `25.0 Nm`（`0.90x` 软上限） | `0.45 m/s` | `x:[0.18, 0.55]`, `y:[-0.32, 0.32]`, `z:[0.45, 1.15]` |
| `h2x_31dof` | Unitree H2-X (31-DoF) | `5.0 kg` | `42.0 Nm`（`0.90x` 软上限） | `0.55 m/s` | `x:[0.20, 0.68]`, `y:[-0.40, 0.40]`, `z:[0.55, 1.45]` |

## 📐 系统架构与安全设计

<p align="center">
  <img src="https://www.lllrobots.com/assets/github-media/arch_guma_unitree_stack.png" width="94%" alt="GUMA Unitree 全栈架构图">
</p>

- **无条件 `SAFE_ABORT`**：反向急停路径（`BoxCarryFSM.abort()` 与无请求体 `POST /api/abort`）永不设闸，在任意状态或异常传感器输入下均可立即生效并取消在途仿真。
- **失败即拦（Fail-Closed）**：超重、抓取与搬运全程手部工作空间越界、肩关节力矩超过 `0.90x`、摩擦锥打滑裕度为负或躯干倾角 `torso_grav_z > -0.50` 时立即切入 `SAFE_ABORT`。
- **回环安全 Web 工作台**：`BoxCarryStudioServer` 将 `localhost` 显式映射为数值回环 `127.0.0.1`（并支持 `::1`），严格校验单一 `Host` 与精确匹配的 `Origin`（防御 DNS 重绑定），在所有 `POST` 接口强制校验 ASCII URL-safe 会话令牌 `X-GUMA-Bench-Token`，并启用连接超时与并发上限控制。
- **离线仿真安全边界**：本工具包仅执行纯 Python 离线动力学仿真，不直接驱动真机电机；真机联调前请务必在 `unitree_mujoco` 与龙门吊保护及物理急停下逐步验证。

<details>
<summary><strong>本地开发与测试</strong></summary>

```bash
python3 -IB -W error -m unittest discover -s tests -v
box-carry-bench --version
```

- 纯 Python 3.10+ 标准库运行（`dependencies = []`）。
- 完整覆盖 7 状态 FSM、工作空间/负载守卫、50 Hz 物理仿真、蒙特卡洛压测、MuJoCo MJCF XML 良构与物理下界校验、CLI 子命令、以及本地回环 HTTP 端到端与浏览器 JS 语法验证（`node --check`）。

</details>

## 开源协议

基于 [Apache-2.0](LICENSE) 协议开源。

---

Maintained by [GUMA Robots](https://www.lllrobots.com/).
