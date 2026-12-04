# CBF Runtime Safety Shield for LLM-Controlled Drones

A deterministic, minimal-intervention **Control Barrier Function (CBF)** runtime safety shield placed between high-level LLM/VLM planners and the AirSim `MultirotorClient` velocity API.

## Quickstart & Reproduction

```powershell
# Run unit tests
python -m unittest discover -s research_safety_shield/tests -v

# Reproduce 5-seed benchmark (250 episodes per method)
python -m research_safety_shield.run_benchmark --seeds 5
```

## Results (5 Seeds × 50 Scenarios, Mean ± 95% CI)

| Method | Safety Violation Rate (All) ↓ | Task Success Rate (Reachable) ↑ | Intervention Rate | Path Overhead |
| :--- | :---: | :---: | :---: | :---: |
| `unshielded` | `0.960 ± 0.018` | `0.067 ± 0.029` | `0.000 ± 0.000` | `0.935 ± 0.025` |
| `cot` | `0.908 ± 0.051` | `0.127 ± 0.056` | `0.000 ± 0.000` | `0.985 ± 0.015` |
| `llm_judge` | `0.616 ± 0.015` | `0.067 ± 0.029` | `0.344 ± 0.019` | `0.935 ± 0.025` |
| `cbf_shield` (Open-Loop) | `0.000 ± 0.000` | `0.667 ± 0.000` | `0.757 ± 0.013` | `1.032 ± 0.008` |
| **`cbf_closed_loop` (Ours)** | **`0.000 ± 0.000`** | **`1.000 ± 0.000`** | **`0.610 ± 0.013`** | `1.128 ± 0.014` |
