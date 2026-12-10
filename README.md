# 3D Spatiotemporal DP + Exact AL-iLQR Autonomous Trajectory Planner (Benchmark & Technical Whitepaper)

[![Get Full 3-Language Source Code](https://img.shields.io/badge/Gumroad-Full%203--Lang%20Source%20%2439%20(Early--Bird)-a78bfa?style=for-the-badge&logo=gumroad&logoColor=white)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)
[![C++17](https://img.shields.io/badge/C%2B%2B17-Eigen3%20Only-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)
[![Python](https://img.shields.io/badge/Python-Pure%20NumPy-3776AB?style=for-the-badge&logo=python&logoColor=white)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)
[![MATLAB](https://img.shields.io/badge/MATLAB-0%20Paid%20Toolboxes-e16737?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)
[![Free ROS 2 Skill](https://img.shields.io/badge/Free%20Bonus-ROS%202%20Debug%20Skill%20(%240%2B)-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Zero-External-Solver Hierarchical Autonomous Driving Motion Planner:** Lightweight **3D Coupled Spatiotemporal DP `(t, l, v)`** + **5-State RK4 Exact $C^1$ Rockafellar–Wets Augmented-Lagrangian iLQR (`7.71e-10` analytical Jacobians)** — benchmarked head-to-head against Barrier CILQR with **214×–225× tighter stop-line accuracy (`<= 0.5 mm`)** and **>200 Hz C++17 real-time performance**.

<p align="center">
  <img src="docs/media/dp_al_ilqr_demo.gif" alt="3D Spatiotemporal DP + Exact AL-iLQR 4-Scenario Demo" width="900" />
</p>

> 🎬 **[Watch / Download Full 1080p Demo Video (`22.45s` MP4)](docs/media/02_Demo_1080p_DP_AL_iLQR_EN.mp4)** · 📄 **[Read Full Technical Whitepaper (LaTeX Math)](docs/Whitepaper_3D_STDP_and_RockafellarWets_AL_iLQR.md)** · 🚀 **[Get Complete C++17 + Pure NumPy + 0-Toolbox MATLAB Source (`$39` Launch Price)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)**

---

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV18UCqz7EwZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Why This Architecture?

Most open-source iLQR / CILQR repositories either:
- rely on spatial-only SL-DP that fails when a slow truck and an adjacent fast platoon simultaneously seal both lanes (**Scenario 2**),
- mix 4th-order RK4 forward rollouts with crude 1st-order Euler backward Jacobians,
- suffer from `90–111 mm` terminal stop-line violations and free-space distortion under fixed exponential barriers, or
- depend on heavy external solvers (`OSQP`, `IPOPT`, `CasADi`, or paid MATLAB toolboxes).

Our hierarchical pipeline solves all four cleanly with **zero external QP/NLP solvers**:
1. **Layer 1 — Lightweight 3D Coupled Spatiotemporal DP `(t, l, v)`:** Jointly searches 5 time layers ($\Delta t_{\text{dp}} = 0.8\,\text{s}$) querying time-synchronized obstacle predictions at 5 sub-points per edge, automatically discovering *"decelerate & yield → wait for platoon → overtake"* in `1.57–2.44 ms` in C++17.
2. **Layer 2 — Exact Smooth $C^1$ Rockafellar–Wets AL-iLQR:** 5-state kinematic bicycle model $[x, y, v, \psi, \delta]^\top$ with exact 4-stage chain-rule RK4 analytical Jacobians verified against central finite differences to **`7.71e-10`**, exact dual ascent, and guaranteed PSD Gauss–Newton Hessians (`0.34–0.48 ms/step`).
3. **100% 3-Language Mathematical Parity:** Identical algorithms, identical `7.71e-10` Jacobian checks, and sub-millimeter closed-loop parity across **C++17 (Eigen3 only)**, **Pure-NumPy Python (0 SciPy/Pandas)**, and **Base MATLAB (0 Paid Toolboxes)**.

---

## Head-to-Head Benchmark: `DP + AL-iLQR` vs. `DP + Barrier CILQR`

*(Strictly controlled comparison: identical 3D STDP frontend, identical 5-state RK4 dynamics & analytical Jacobians, identical tracking/smoothness weights, identical homotopy-aware warm start, audited by an independent exact 2D SAT OBB-to-OBB Euclidean distance verifier.)*

<p align="center">
  <img src="docs/media/03_Benchmark_Dashboard_EN.png" alt="4-Scenario Head-to-Head Benchmark Dashboard" width="900" />
</p>

| Complex Scenario | Solver | Goal | Exact SAT `min_OBB` | Max `obsViol` | `roadViol` | `stopViol` | Speed Range | C++17 Avg (DP + Opt) |
|---|---|---|---:|---:|---:|---:|---|---:|
| **S1: 3-Lane Curved S-Road Overtake + Stop Line (6 Obs)** | `DP + CILQR` | YES (216) | +1.50 m | `0.0000` | `0.0 mm` | `90.0 mm` | 0.4–15.2 m/s | `2.16 + 0.30 ms` |
| **S1: 3-Lane Curved S-Road Overtake + Stop Line (6 Obs)** | **`DP + AL-iLQR`** | YES (219) | **+1.67 m** | **`0.0000`** | **`0.2 mm`** | **`0.4 mm` (-225×)** | 0.4–15.2 m/s | **`2.14 + 0.40 ms`** |
| **S2: Dual-Lane Blockade → Yield → Overtake + Stop Line** | `DP + CILQR` | YES (284) | +0.50 m | `0.0000` | `0.0 mm` | `111.4 mm` | 0.4–14.0 m/s | `1.57 + 0.22 ms` |
| **S2: Dual-Lane Blockade → Yield → Overtake + Stop Line** | **`DP + AL-iLQR`** | YES (287) | **+0.60 m** | **`0.0000`** | **`0.5 mm`** | **`0.5 mm` (-222×)** | 0.4–14.0 m/s | **`1.57 + 0.34 ms`** |
| **S3: Sudden Cut-In + Tight Corridor + Stop Line** | `DP + CILQR` | YES (196) | +0.94 m | `0.0000` | `0.0 mm` | `107.2 mm` | 0.4–15.2 m/s | `2.48 + 0.27 ms` |
| **S3: Sudden Cut-In + Tight Corridor + Stop Line** | **`DP + AL-iLQR`** | YES (198) | **+1.07 m** | **`0.0000`** | **`0.5 mm`** | **`0.5 mm` (-214×)** | 0.4–15.2 m/s | **`2.44 + 0.43 ms`** |
| **S4: Bidirectional Two-Lane RHT Ring (Opposing Overtake)** | `DP + CILQR` | YES (287) | +0.68 m | `0.0000` | `0.0 mm` | — (closed) | **4.1–11.5 m/s** | `5.82 + 0.51 ms` |
| **S4: Bidirectional Two-Lane RHT Ring (Opposing Overtake)** | **`DP + AL-iLQR`** | YES (287) | **+0.75 m** | **`0.0000`** | **`0.2 mm`** | — (closed) | **4.2–11.5 m/s** | **`5.62 + 0.48 ms`** |

<p align="center">
  <img src="docs/media/04_Live_Frames_Showcase_EN.png" alt="4-Scenario Live C++17 Demo Frames" width="900" />
</p>

---

## What Is Included in the Full Commercial Source Package

This public repository hosts the **technical whitepaper, benchmark data, and visual demos**. The complete buildable 3-language source package (`DP_AL_iLQR_3D_Spatiotemporal_Planner_3Lang_EN_v1.0.zip`) includes:
- `01_CPP17_5State_3D_STDP_AL_iLQR/` — Pure C++17 + Eigen3 only (zero Python compile deps, `dp_al_ilqr_sim` + `benchmark_cilqr_vs_alilqr`)
- `02_Python_5State_3D_STDP_AL_iLQR/` — 100% math-parity Pure-NumPy Python port + dark-HUD live GUI
- `03_MATLAB_5State_3D_STDP_AL_iLQR/` — 100% math-parity Base MATLAB port (0 paid toolboxes required)
- `run_live.sh`, `replay_dp_al_ilqr.py`, `visualize_dp_al_ilqr.py` — Unified Mode 1 live stream GUI & Mode 2 headless CSV recording / 1080p replay
- `reference_telemetry/cpp/` + `VIDEO_SOURCE_MANIFEST.json` + `VIDEO_REPRODUCTION.md`

👉 **[Get the Full 3-Language Source Package on Gumroad — Launch Price `$39`](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang)**

---

## Related Autonomous Driving & Robotics Tools
- 🏎️ **[GameCILQR C++17 (Zero Dependencies, 0.08 ms/step)](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving)** — Interactive continuous game planning (Online 2D Bayesian K-Level + 2-Round IBR + AL-CILQR) across 6 hard driving scenes ([Gumroad `$39`](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17))
- 🔍 **[PNC-Diag MCP (Open-Source ROS 2 / MCAP / DB3 Bag Diagnostics)](https://github.com/VictorLiu0725/pnc-diag-mcp)** — Offline First-Domino root-cause diagnosis for ROS 2 / Nav2 / Autoware ([Pro Edition `$39`](https://gumroadalbert.gumroad.com/l/pnc-diag-pro))
- 🛠️ **[Autonomy Debug Agent Skill (`$0+` Free / PWYW)](https://gumroadalbert.gumroad.com/l/autonomy-debug)** — 73-file evidence-gated ROS 2 / Nav2 / SLAM debugging skill for Claude Code, Codex, and Gemini

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV18UCqz7EwZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
