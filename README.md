# Risk-Constrained Belief-Space K-Level MCTS v2.0 (Pure C++17 STL, 6 Scenes)

[![Full C++17 v2.0 Source on Gumroad](https://img.shields.io/badge/Gumroad-C%2B%2B17%20v2.0%20Source%20%2429%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)
[![Pure C++17 STL](https://img.shields.io/badge/C%2B%2B17%20STL-ZERO%20Eigen%20%2F%20ROS%20%2F%20OpenCV-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)
[![Strict 0-Guard MC](https://img.shields.io/badge/Strict%200--Guard-60%2F60%20Zero%20Collisions-22c55e?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)
[![CTest Gates](https://img.shields.io/badge/CTest-20%2F20%20Adversarial%20Gates%20PASS-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-8b5cf6?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Architecture & Benchmark Repository:** Zero-dependency **Pure C++17 STL** implementation of **Risk-Constrained Belief-Space K-Level MCTS** with type-level observation isolation, jerk-limited kinematics, `P_coll <= 1%` full-hypothesis chance constraints, optional discrete CVaR (`--cvar`), and 20 adversarial CTest gates. Audited under `--strict-planner` (zero legacy safety shields) across **60/60 Monte Carlo rounds with 0 collisions**. Complete buildable source is available on [Gumroad (Launch price: `$29`)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17).

<p align="center">
  <img src="docs/media/klevel_mcts_demo.gif" alt="Belief-Space K-Level MCTS v2.0 C++17 6-Scene Demo" width="900" />
</p>

> **Full 1080p 6-Scene Replay:** [Watch on YouTube](https://youtu.be/dS9AHIJIwx8) · **Pure C++17 v2.0 Source Package:** [Gumroad (`$29` Launch Price)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)

---

## Why Most K-Level MCTS Demos Break Under Ablation

When you strip away scaffolding from typical open-source K-Level MCTS implementations, three shortcuts usually surface:

1. An external rule-based safety shield rescues unsafe tree decisions at execution time.
2. Curvature checks hard-clamp ego velocity (causing `-23.33 m/s^2` discontinuities) instead of respecting jerk-limited kinematics.
3. The planner reads ground-truth opponent `level`, `v_des`, or `last_action` instead of running causal belief inference.

**Belief-Space K-Level MCTS v2.0** removes all three shortcuts in standalone **Pure C++17 STL** (zero Eigen, zero ROS, zero OpenCV) and includes the frozen v1.0 baseline (`baseline_v1_frozen/`) plus ablation scripts so every claim can be verified locally:

- **Type-Level Observation Isolation (`ObservedAgent`):** Compiler-enforced boundary blocks opponent private fields (`level`, `v_des`, `last_action`). CTest #1 poisons private fields and checks for exact `0.0` trajectory diff.
- **Unified Jerk-Limited Dynamics (`z = [s, v, a]`, `|j| <= 6.0 m/s^3`):** Replaces speed hard-clamping with O(1) backward braking reachability and smooth stop release.
- **Full-Hypothesis Chance Constraints (`P_coll <= 1%`) + Optional Discrete CVaR (`--cvar`):** Active opponents (`M <= 2`) roll out jointly inside the belief tree while passive opponents retain full `{L0, L1, L2}` hypotheses during risk auditing, backed by a velocity-dependent anisotropic 2D OBB envelope and a bit-exact response cache.
- **Bimodal Mixture Routing + Immediate Branch Revocation:** Uses 21-point Gauss-Hermite integration aligned to actual branch selection boundaries (CTest #20 validated `< 0.5%` error over 600,000 samples); stale policies revoke immediately on replanning or Guarded overrides.

---

## Verified Benchmarks (`--strict-planner`, Zero Legacy Guard, GCC `-O3`)

### Nominal 6 Scenes + Side-by-Side Comparison vs. v1.0 Legacy Guarded

| Scene | Scenario Description | Strict v2.0 Completion | v1.0 Guarded Comparison | Exact OBB MinGap | Ego Step Time | Collisions / MRM |
|---|---|---:|---|---:|---:|---:|
| **S1** | Unprotected Left Turn (`Ego L1 vs. Stubborn L0`) | `11.8 s` | Strict 0-Guard pass | **`2.56 m`** | **`4.38 ms`** | **0 / 0** |
| **S2** | Deadlock Breaking vs. Reactive `L1` | **`16.3 s`** | `20.0 s` (**`-18.5%`**, breaks deadlock 3 s earlier) | **`2.91 m`** | — | **0 / 0** |
| **S3** | 3-Car Oncoming Platoon (`Ego L2`) | `13.5 s` | Strict 0-Guard pass | **`2.72 m`** | — | **0 / 0** |
| **S4** | 4-Car Dense Unsignalized Intersection | `16.6 s` | Strict 0-Guard pass | **`2.31 m`** | — | **0 / 0** |
| **S5** | 4-Way 5-Car High-Density Unsignalized Game | **`15.5 s`** | `25.4 s` (**`-39.0%`**) and wider gap (`2.30 m > 2.21 m`) | **`2.30 m`** | — | **0 / 0** |
| **S6** | Highway Forced Zipper Merge (`x = -4 m -> 36 m`) | **`10.2 s`** | `11.3 s` (**`-9.7%`**, zero guard) | **`1.70 m`** | **`<= 30.69 ms`** | **0 / 0** |

### Adversarial & Monte Carlo Stress Results (Strict `--strict-planner`)

- **60-Round Monte Carlo (6 nominal + 54 randomized):** **`60 / 60` zero collisions**, `59 / 60` zero MRM (`MinGap >= 0.79 m`).
- **Adversarial Suites (All 6/6 Zero Collisions):** `0.20 s` true observation delay (`6/6`), noise + delay + frame-drop triple stress (`6/6`, zero MRM, `MinGap >= 1.21 m`), style-switching opponents (`6/6`), non-modeled oscillating opponents (`6/6`), overspeed init (`6/6`), and `--cvar` (`6/6`, zero MRM).
- **CTest Verification:** `20 / 20` adversarial CTest gates passing (`build_and_run.sh`).
- **Honest Capability Boundaries:** Designed for fixed-reference-path longitudinal interactive behavior planning rather than continuous coupled Nash trajectory optimization. Under extreme `--extra-opps` (3+ simultaneous conflicting opponents), strict pass rate is `5/6`; MRM is a deterministic fallback rather than an unconditional real-world safety guarantee.

### All 6 Interactive Scenarios Overview

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_BeliefKLevelMCTS_v2_EN.png" alt="Belief-Space K-Level MCTS v2.0 Six Interactive Scenarios" width="900" />
</p>

---

## Included Visualization Modes & Build Requirements

- **C++17 Engine:** Any C++17 compiler (`g++` / `clang++` / `MSVC`) + `CMake >= 3.14` (zero third-party C++ libraries).
- **Mode 1 Live GUI:** Zero-disk C++17 -> Python streaming GUI (`./run_live.sh 2`).
- **Mode 2 Offline 1080p Replay:** `replay_klevel.py` (optional `Python >= 3.9`, `numpy`, `matplotlib`, `Pillow`).

## Get the Complete Pure C++17 v2.0 Source Package

- **[Download Belief-Space K-Level MCTS v2.0 C++17 Source ZIP (Launch price: `$29`, Commercial Single-Seat License)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17)**
- **Technical Write-Ups:** [Engineering Blog (Behavioral Planning & Game-Theoretic Decision Making)](https://victorliu0725.github.io/)

---

## Related Autonomous Driving & Robotics Projects

| Project | Summary | Links |
|---|---|---|
| **Contingency AL-iLQGames v2.0 (C++17)** | Zero-Eigen coupled Feedback Nash + 0.5 s shared-prefix tree, `60/60` strict 0 coll | [GitHub](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **Bayesian MPDM v4.6 (3-Lang, 6 Scenes)** | Windowed Bayesian intent + up to 16 joint worlds + 10 s brake-stop, 156 stress runs 0 coll | [GitHub](https://github.com/VictorLiu0725/bayesian-mpdm-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang) |
| **Bayesian EUDM v2.0 (3-Lang, 6 Scenes)** | DCP-Tree + Multi-Corridor CFB 8-World, `0.53–1.88 ms/step`, `0.000000 m` 3-lang parity | [GitHub](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE (`$0+` PWYW)** 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy, >200 Hz 3-Lang | [GitHub](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
