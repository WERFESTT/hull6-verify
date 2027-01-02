# HULL6 Verify — Offline Robotic Grasp Archive Verifier & Reference Bundles

[![Lab](https://img.shields.io/badge/Lab-hull6.com-126cff)](https://hull6.com/)
[![3D Demo](https://img.shields.io/badge/3D%20Replay-Interactive%20Demo-0f5ddd)](https://hull6.com/showcase/demo)
[![Video](https://img.shields.io/badge/YouTube-65s%20Trace%20Audit-ff0000)](https://youtu.be/pq425z54w-g)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25773180.svg)](https://doi.org/10.5281/zenodo.25773180)
[![Hugging Face](https://img.shields.io/badge/Hugging%20Face-Dataset-ffd21e)](https://huggingface.co/datasets/WERFESTT/hull6-cross-engine-grasp-verification)
[![Docs](https://img.shields.io/badge/Docs-EN%20%7C%20RU%20%7C%20DE%20%7C%20ZH-2ea043)](https://hull6.com/docs/)
[![Python](https://img.shields.io/badge/Python-3.10%2B%20stdlib%20only-3776ab)](#quickstart-verify-an-archive-offline)

**HULL6 Robotics** ([hull6.com](https://hull6.com/)) is an independent robotic grasp verification and contact metrology laboratory. It runs deterministic **500 Hz** full-cycle robotic grasp benchmarks across **HB-Arm R1** (27-DOF arm + 5-finger hand), **Franka Panda** (≤ 76 mm), and **Wonik Allegro V3** (4-finger 20-DOF, ≤ 95 mm) on **NVIDIA Isaac Sim 6.2.0 (GPU PhysX, TGS solver)** paired with an independent **MuJoCo 3.12.0** cross-engine contact audit (`CROSS_ENGINE.json`), producing fail-closed 8-diagnostic acceptance passports, offline-verifiable ZIP archives (including Regulation (EU) 2023/1230 Annex IV digital addendum), and an air-gapped `--network=none` local container for CI release gates.

This public repository contains **zero server secrets and zero proprietary solver code**. It provides:

1. **Zero-dependency offline verification tools** (`verify_archive.py` + `verifiers/`) using only the Python 3 standard library.
2. **Zero-dependency ROS 2 `rosbag2` local auditor & converter** (`rosbag2_to_hull6.py`) that runs a free local trace-hygiene audit (`--audit`: timestamp jitter/gaps, sensor freezes, step jumps, degrees-vs-radians mistakes, URDF joint limits, channel coverage) and converts `.mcap` (uncompressed / `zstd` / `lz4`), `.db3`, or split `rosbag2` folders locally into HULL6 `manifest.json` + `trace.jsonl`.
3. **Zero-dependency URDF physics & inertia auditor** (`urdf_physics_audit.py`) that checks every link's 3×3 inertia tensor (positive definiteness and rigid-body triangle inequality via analytic eigenvalues), mass sanity, kinematic loops, zero joint axes, degrees-vs-radians limits, missing collision geometry, and broken mesh paths before launching a simulator.
4. **Zero-dependency 3D mesh pre-simulation grasp auditor** (`mesh_grasp_audit.py`) that inspects `.stl` (binary/ASCII) and `.obj` parts locally for millimeter-vs-meter scale mistakes, open holes, non-manifold edges, inverted normals, degenerate triangles, off-center origins, and concave cavities that a single convex hull collider would seal shut.
5. **Real, cryptographically verified reference outputs** (`examples/` + full ZIP archives attached to GitHub Releases `v0.2.0`), including a documented case where **PhysX passes 19/19 criteria while MuJoCo drops the object**.
6. **Public input object schema examples** (`examples/sample_mesh_object_descriptor.json` with a closed watertight triangle mesh ready for physical runs, and `examples/sample_object_descriptor.json`).

> **Scope & honesty boundary:** HULL6 provides digital simulation verification only. Passing digital simulation criteria does not claim real-hardware equivalence or third-party physical certification.

---

## Why Cross-Engine Contact Verification Matters

Single-engine robotic grasp benchmarks frequently suffer from solver-specific contact artifacts: one physics engine reports a stable hold while a second independent solver shows contact loss or slip on the exact same trajectory.

In **Reference Case 1** (`hull6_ref_case1_physx19_mujoco_drop.zip`, attached to [Releases](../../releases)):

| Engine / Metric | Result (12,364 steps @ 500 Hz) |
| --- | --- |
| **Isaac Sim / GPU PhysX (TGS)** | `19/19` full-cycle criteria **passed**, `held = true`, peak tilt **`0.46°`** |
| **MuJoCo 3.12.0 (independent audit)** | `held = false`, peak tilt **`114.02°`** |
| **Cross-Engine Risk Verdict** | **`critical`** (`hold_disagreement`) |
| **First Divergence Step** | **Step `5049` (`t = 10.098 s`)**, `hb_thumb_distal_pad`, `Fn` diff **`100.0%`** |
| **Archive SHA-256 Integrity** | **30 / 30 files verified** (`CHECKSUMS.sha256`) |

In **Reference Case 2** (`hull6_ref_case2_physics_fail_7of19.zip`, attached to [Releases](../../releases)):

| Metric | Result (12,364 steps @ 500 Hz) |
| --- | --- |
| **19-Criterion Assessment** | **`7/19 passed`, `12 violated`** (`physics_fail`, fail-closed refusal) |
| **PhysX vs MuJoCo** | Both engines drop (`held = [false, false]`), first force divergence at **Step `3432` (`t = 6.864 s`)** |
| **Archive SHA-256 Integrity** | **30 / 30 files verified** (`CHECKSUMS.sha256`) |

Lightweight summaries (`REPORT.md`, `ASSESSMENT_V2.json`, `CROSS_ENGINE.json`, `CHECKSUMS.sha256`) are browsable directly in [`examples/`](examples/). Full 20–24 MB archives (including `REPLAY/`, `CONTACT_EVENTS.jsonl`, `CROSS_PHYSX.jsonl`, `CROSS_MUJOCO.jsonl`) are attached to **GitHub Release `v0.2.0`**.

---

## Quickstart: Verify an Archive Offline

Requires only **Python 3.10+** (no `pip install`, no network access):

```bash
git clone https://github.com/WERFESTT/hull6-verify.git
cd hull6-verify

# Download a full reference ZIP from Releases (v0.2.0), then verify offline:
python3 verify_archive.py hull6_ref_case1_physx19_mujoco_drop.zip
```

Example output:

```text
HULL6 Archive Verification: VERIFIED OK
  Archive:    hull6_ref_case1_physx19_mujoco_drop.zip
  Checksums:  OK (30 files verified)
  19 Criteria: OK (recomputed) | passed=19 violated=0 insufficient_data=0 not_applicable=0
  Cross-Engine: OK (12364 steps @ 500 Hz, TGS) | held(PhysX,MuJoCo)=[True, False] | risk=critical (hold_disagreement)
    First divergence: step 5049 (t=10.098 s), pad=hb_thumb_distal_pad, channel=Fn, diff=100.0%
```

For machine-readable CI/CD output, pass `--json`:

```bash
python3 verify_archive.py --json hull6_ref_case1_physx19_mujoco_drop.zip
```

What `verify_archive.py` recomputes independently from raw evidence inside the ZIP:
1. **SHA-256 integrity** of every file listed in `CHECKSUMS.sha256` (fails closed on any modified or missing byte).
2. **All 19 full-cycle grasp criteria** directly from `ASSESSMENT_INPUTS.json` (`verifiers/verify_criteria.py`), matched against `ASSESSMENT_V2.json`.
3. **Step-aligned PhysX vs MuJoCo contact audit** directly from `CROSS_PHYSX.jsonl` & `CROSS_MUJOCO.jsonl` (`verifiers/cross_engine_evaluator.py`), matched against `CROSS_ENGINE.json`.

---

## Quickstart: Audit & Convert a ROS 2 `rosbag2` Recording Locally

No `rclpy`, `rosbags`, or third-party `pip` packages are required — only Python 3.10+ (and system `zstd`/`lz4` if your `.mcap` chunks are compressed):

```bash
# 1. Inspect topics and joint names in a .mcap, .db3, or rosbag2 folder:
python3 rosbag2_to_hull6.py ./my_rosbag2/ --inspect

# 2. Run a free local recording-quality & URDF sanity audit (0 uploads, 0 dependencies):
python3 rosbag2_to_hull6.py ./my_rosbag2/ --audit --urdf ./robot.urdf
# Pass --command-topic /joint_commands to catch single dead encoders while ignoring intentionally parked joints.
# Add --json for machine-readable output (exit code 0 = clean/warnings, 1 = issues found).

# 3. Convert to HULL6 manifest.json + trace.jsonl bound to your robot.urdf:
python3 rosbag2_to_hull6.py ./my_rosbag2/ \
  --urdf ./robot.urdf \
  --command-topic /joint_commands \
  --out-dir ./hull6_recording
```

The `--audit` mode checks timestamp regularity/jitter/gaps, non-monotonic clocks, sustained sensor freezes (`≥ 4` identical consecutive samples), sudden step jumps, suspected degrees-instead-of-radians unit mismatches, URDF position/velocity/effort limit violations, and missing force/effort channels — completely offline on your workstation. For full 500 Hz contact verification, adaptive failure-boundary search, and offline CI release gates (`--network=none`), see [hull6.com](https://hull6.com/).

The converter reads CDR-encoded `sensor_msgs/msg/JointState` (plus optional `geometry_msgs/msg/WrenchStamped` force topics and hold flags), checks moving joint units against `robot.urdf`, enforces HULL6 file/sample limits, and writes `manifest.json` + `trace.jsonl` locally so raw multi-gigabyte bags never leave your workstation.

---

## Quickstart: Audit a Robot URDF Before Simulation

Catch solver-exploding inertia tensors, missing collision geometry, and unit mistakes locally in 1 second — pure Python 3.10+ stdlib only (no ROS 2, `urdfpy`, or `numpy`):

```bash
# Audit any robot URDF in one pass:
python3 urdf_physics_audit.py ./robot.urdf

# Resolve package:// mesh URIs and output machine-readable JSON for CI:
python3 urdf_physics_audit.py ./robot.urdf --package-root my_robot=./src/my_robot --json
```

What `urdf_physics_audit.py` catches in one pass (exit code `0` = clean/warnings, `1` = hard physics/topology errors, `--strict` fails on warnings too):
- **3×3 Inertia tensor physics:** analytic eigenvalues verifying strict positive definiteness ($\lambda_1 > 0$), rigid-body triangle inequality ($\lambda_1 + \lambda_2 \ge \lambda_3$), extreme anisotropy ratios, and tiny/zero moving masses.
- **Topology & joints:** kinematic cycles, multiple parents, disconnected roots, zero-length `<axis xyz="0 0 0">`, inverted limits, missing effort/velocity caps, suspected degrees-instead-of-radians limits (`±180` vs `±π`), and broken `<mimic>` chains.
- **Collision & mesh files:** moving links with `<visual>` but no `<collision>`, missing relative or `package://` mesh files, invalid primitive sizes, and suspicious millimeter-vs-meter scales.

---

## Quickstart: Audit a 3D Part Mesh (`.stl` / `.obj`) Before Grasp Simulation

Catch millimeter-vs-meter exports, open holes, inverted normals, and concave cavities locally in seconds — pure Python 3.10+ stdlib only (no `trimesh`, `numpy`, or `scipy`):

```bash
# Audit any .stl (binary or ASCII) or .obj 3D part locally:
python3 mesh_grasp_audit.py ./part.stl

# Machine-readable JSON output for CI pipelines (--strict fails on warnings too):
python3 mesh_grasp_audit.py ./part.obj --json --strict
```

What `mesh_grasp_audit.py` catches in one pass:
- **Watertightness & normal orientation:** open boundary edges (holes), non-manifold edges (3+ faces), inconsistent face winding, degenerate zero-area triangles, and inside-out closed meshes (negative signed volume).
- **Scale & placement sanity:** exact bounding box dimensions, signed volume, center of mass, origin-far-from-geometry warnings, and suspected millimeter-instead-of-meter exports (`> 2 m`).
- **Concavity detection:** computes dihedral reflex angles across manifold edges and warns when a single convex hull collider would seal handles, slots, or cavities and create phantom supports (requiring convex decomposition such as CoACD/V-HACD).

---

## Live Links, Videos & Technical Writeups

### Videos (EN & ZH Subtitles)
- **Video 1 (65s) — PhysX 19/19 Pass vs MuJoCo Step 5049 Drop:** [https://youtu.be/pq425z54w-g](https://youtu.be/pq425z54w-g)
- **Video 2 (50s) — Parse ROS 2 `rosbag2` (`.mcap` / `.db3`) in Pure Python (MIT):** [https://youtu.be/j2GEAH1VsA4](https://youtu.be/j2GEAH1VsA4)
- **Video 3 (60s) — 6-Scenario 500 Hz Grasp Stability Map in MuJoCo 3.12.0:** [https://youtu.be/yMBWPDxTHtI](https://youtu.be/yMBWPDxTHtI)

### Technical Articles (EN / 中文)
- **Cross-Engine 500 Hz Trace Audit (PhysX vs MuJoCo):** [English](https://dev.to/werfestt/why-a-1919-pass-in-isaac-sim-gpu-physx-still-dropped-the-object-in-mujoco-step-5049-500-hz-8ii) · [中文](https://dev.to/werfestt/wei-shi-yao-isaac-sim-gpu-physx-pan-ding-1919-tong-guo-mujoco-que-zai-di-5049-bu-diao-luo-wu-ti-500-hz-kua-yin-qing-jie-hong-dui-bi-yu-chi-xian-fu-yan-gong-ju--3i2m)
- **Pure-Python ROS 2 `rosbag2` Converter (`rosbag2_to_hull6.py`):** [English](https://dev.to/werfestt/parsing-ros-2-rosbag2-mcap-and-db3-in-pure-python-without-rclpy-or-rosbags-29j5) · [中文](https://dev.to/werfestt/chun-python-ling-yi-lai-jie-xi-ros-2-rosbag2mcap-db3bing-an-urdf-xiao-yan-wu-li-dan-wei-mit-kai-yuan--3a1d)
- **6-Scenario 500 Hz Grasp Stability Map (MuJoCo 3.12.0):** [English](https://dev.to/werfestt/beyond-one-nominal-pass-a-6-scenario-500-hz-grasp-stability-map-in-mujoco-3120-jkc) · [中文](https://dev.to/werfestt/dan-ci-fang-zhen-tong-guo-bu-gou-yong-mujoco-3120-zhong-de-6-chang-jing-500-hz-wu-zhi-zhua-qu-wen-ding-xing-tu-pu-4lol)
- **Pure-Python URDF Physics & 3×3 Inertia Auditor (`urdf_physics_audit.py`):** [English](https://dev.to/werfestt/why-your-robot-explodes-in-simulation-pure-python-urdf-physics-3x3-inertia-auditor-zero-117o) · [中文](https://dev.to/werfestt/wei-shi-yao-ji-qi-ren-jin-fang-zhen-jiu-zha-fei-chun-python-ling-yi-lai-urdf-wu-li-yu-3x3-guan-liang-zhang-liang-ti-jian-gong-ju-mit-kai-yuan--1bg4)
- **Pure-Python 3D Part Mesh Grasp Auditor (`mesh_grasp_audit.py`):** [English](https://dev.to/werfestt/why-your-3d-part-fails-in-grasp-simulation-pure-python-stlobj-watertight-normal-concavity-12jp) · [中文](https://dev.to/werfestt/wei-shi-yao-3d-ling-jian-zai-zhua-qu-fang-zhen-zhong-pin-pin-shi-zhen-chun-python-ling-yi-lai-stlobj-shui-mi-xing-fa-xian-yu-ao-qiang-jian-cha-gong-ju-mit-kai-yuan--2ajp)

### Datasets, Demo & Docs
- **Archived Reference Dataset (Zenodo DOI):** [https://doi.org/10.5281/zenodo.25773180](https://doi.org/10.5281/zenodo.25773180)
- **Hugging Face Dataset Mirror:** [https://huggingface.co/datasets/WERFESTT/hull6-cross-engine-grasp-verification](https://huggingface.co/datasets/WERFESTT/hull6-cross-engine-grasp-verification)
- **Public Showcase & Overview:** [https://hull6.com/](https://hull6.com/)
- **Interactive 3D Replay Demo (no sign-up):** [https://hull6.com/showcase/demo](https://hull6.com/showcase/demo)
- **Full Documentation (EN / RU / DE / zh-Hans):** [https://hull6.com/docs/](https://hull6.com/docs/)
- **LLMs / Agent Index:** [https://hull6.com/llms.txt](https://hull6.com/llms.txt)
- **Official Contact:** [contact@hull6.com](mailto:contact@hull6.com)

---

## 中文简介

**HULL6 Robotics** ([hull6.com](https://hull6.com/)) 是一个独立的机器人抓取数字验证与接触计量实验室，在 **500 Hz** 下对 **HB-Arm R1**、**Franka Panda** 与 **Wonik Allegro V3** 执行确定性全周期抓取基准测试（**NVIDIA Isaac Sim 6.2.0 GPU PhysX** 搭配独立 **MuJoCo 3.12.0** 跨引擎接触审计）。

本公开仓库**无需安装第三方依赖**（仅需 Python 3.10+ 标准库），支持离线复验任意 HULL6 结果 ZIP 归档，并在本地审计与转换 ROS 2 录制数据：
- 校验归档内全部文件的 `CHECKSUMS.sha256` 完整性；
- 根据原始证据独立重算 19 项全周期抓取物理判据（`ASSESSMENT_INPUTS.json` → `ASSESSMENT_V2.json`）；
- 逐时间步复验 PhysX 与 MuJoCo 接触力分歧（`CROSS_ENGINE.json`）；
- 使用 `rosbag2_to_hull6.py --audit` 在本地免费检查 ROS 2 录制数据的时间戳抖动/缺口、传感器冻结、突变、角度/弧度单位错误与 URDF 限位越界，并可将 `.mcap`（`zstd`/`lz4`）、`.db3` 或目录转换为与 `robot.urdf` 绑定的 `manifest.json` + `trace.jsonl`；
- 使用 `urdf_physics_audit.py` 在仿真前本地免费体检机器人 `URDF`（3×3 惯性张量正定性与刚体三角不等式特征值校验、质量与运动学拓扑回路、零转轴、角度/弧度限位误写、缺失碰撞体与损坏的网格路径）；
- 使用 `mesh_grasp_audit.py` 在抓取仿真前本地免费检查 `.stl`/`.obj` 3D 零件网格（闭合性/破洞、非流形边、法线反向、毫米/米单位误导出、质心偏移以及需要凸分解的凹面空腔检测）。

[Releases](../../releases) 中附带两份真实参考归档，其中参考案例 1 完整记录了 PhysX 判定 `19/19 PASS`（最大倾角 `0.46°`）、而 MuJoCo 判定物体滑落（`114.02°`，首次接触力分歧位于第 `5049` 步、`t = 10.098 s`）的跨引擎差异。免注册 3D 回放演示：[hull6.com/showcase/demo](https://hull6.com/showcase/demo)。

---

## Кратко по-русски

**HULL6 Robotics** ([hull6.com](https://hull6.com/)) — независимая лаборатория цифровой верификации роботизированного захвата (**HB-Arm R1**, **Franka Panda**, **Wonik Allegro V3** на **NVIDIA Isaac Sim 6.2.0 GPU PhysX** + независимый кросс-движковый аудит **MuJoCo 3.12.0** на 500 Гц).

Этот открытый репозиторий позволяет **офлайн и без установки зависимостей** (только стандартный Python 3) перепроверить любой скачанный ZIP-архив HULL6, а также локально проверить и конвертировать записи из ROS 2:
- контрольные суммы `CHECKSUMS.sha256` всех файлов архива;
- все 19 физических критериев полного цикла захвата (`ASSESSMENT_INPUTS.json` → `ASSESSMENT_V2.json`);
- пошаговое расхождение контактных сил между PhysX и MuJoCo (`CROSS_ENGINE.json`);
- бесплатную локальную проверку записей ROS 2 (`rosbag2_to_hull6.py --audit`: джиттер и пропуски меток времени, зависания датчиков, скачки, ошибки градусов/радиан и пределов URDF) и конвертацию `.mcap` (`zstd`/`lz4`), `.db3` и папок с `metadata.yaml` в `manifest.json` + `trace.jsonl`;
- бесплатную локальную проверку физики описания робота перед симуляцией (`urdf_physics_audit.py`: проверка положительной определённости и неравенства треугольника 3×3 тензора инерции, нулевых масс и осей, пределов в градусах вместо радиан, отсутствующей геометрии столкновений и битых ссылок на 3D-файлы);
- бесплатную локальную проверку 3D-деталей (`.stl` / `.obj`) перед симуляцией захвата (`mesh_grasp_audit.py`: замкнутость и дырки, вывернутые нормали, неверные единицы мм/м, центр масс и обнаружение вогнутых полостей/ручек, которые запечатает простая выпуклая оболочка).

В разделе [Releases](../../releases) приложены два реальных проверенных архива, включая эталонный случай, где PhysX засчитал `19/19 PASS` (наклон `0.46°`), а MuJoCo зафиксировал срыв захвата (`114.02°`, расхождение на шаге `5049`, `t = 10.098 s`).

---

## License

The public offline verification scripts, tests, and schema examples in this repository are released under the [MIT License](LICENSE).
