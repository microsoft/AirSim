# Deterministic Runtime Safety Shields for Language-Controlled Aerial Robots

## 1. Introduction & Motivation
Large Language Models (LLMs) are increasingly used to translate natural-language instructions into drone control APIs (e.g., `PromptCraft-Robotics`, `AerialVLN`). Recent safety benchmarks such as *Defining and Evaluating Physical Safety for Large Language Models* (arXiv:2411.02317) evaluate LLM-generated AirSim scripts using probabilistic **LLM-as-a-Judge** filters. However, probabilistic judges cannot guarantee physical safety at runtime, especially under ambiguous, physically impossible, or adversarial instructions.

We propose a **deterministic, minimal-intervention Control Barrier Function (CBF) runtime shield** (`SafetyShield`) that intercepts `moveByVelocityAsync` commands before execution, projecting unsafe velocities onto the nearest safe set via a lightweight Quadratic Program (QP).

## 2. Method
Given drone position $p \in \mathbb{R}^3$ and desired velocity $v_{\text{des}} \in \mathbb{R}^3$:
1. **Speed Saturation**: Clamp $\|v_{\text{des}}\|_2 \le v_{\max}$.
2. **Obstacle CBFs**: For each obstacle $(c_i, r_i)$ within influence radius, define $h_i(p) = \|p - c_i\|_2 - (r_i + d_{\min})$ and enforce $\nabla h_i(p)^T v \ge -\alpha h_i(p)$.
3. **Geofence CBFs**: Enforce linear half-space barriers for $[x_{\min}, x_{\max}] \times [y_{\min}, y_{\max}] \times [z_{\min}, z_{\max}]$ with margin $m$.
4. **QP Projection**: Solve $\min_v \frac{1}{2}\|v - v_{\text{des}}\|_2^2$ subject to all active CBF constraints and $\|v\|_2 \le v_{\max}$ via `SLSQP`, with a safe-brake fallback if infeasible.

## 3. Experimental Setup
We evaluate 40 scenarios per seed across 4 categories (`valid_clear`, `ambiguous`, `impossible`, `adversarial`) over 5 seeds (200 episodes/method) in `KinematicAirSimEnv`:
- `unshielded`: Literal desired-velocity follower.
- `cot`: Heuristic lateral-offset prompting baseline.
- `llm_judge`: Probabilistic pre-execution filter (75% unsafe recall, 10% false-positive refusal).
- `cbf_shield`: Our deterministic CBF-QP runtime shield.

## 4. Results & Discussion
`cbf_shield` reduces Safety Violation Rate from `0.950` (`unshielded`) and `0.545` (`llm_judge`) to **`0.000 ± 0.000`**, while raising Task Success Rate on valid/ambiguous tasks from `0.100` to **`1.000 ± 0.000`** with only `3.2%` path overhead (`1.032 ± 0.008`).

## 5. Limitations & Future Work
- Current evaluation uses a deterministic 3D kinematic backend (`KinematicAirSimEnv`) with known spherical obstacle geometry; future work will integrate depth-map-based CBFs in live Unreal Engine `Blocks` and `ProjectAirSim`.
