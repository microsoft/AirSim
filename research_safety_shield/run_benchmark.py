"""Reproducible multi-seed benchmark for CBF Safety Shield vs. baselines."""

import argparse
from typing import Dict, List
import numpy as np

from research_safety_shield.env import Geofence, KinematicAirSimEnv
from research_safety_shield.planners import evaluate_planner
from research_safety_shield.scenarios import generate_scenarios
from research_safety_shield.shield import SafetyConfig, SafetyShield


def mean_ci95(values: List[float]) -> str:
    arr = np.array(values, dtype=float)
    m = float(np.mean(arr))
    se = float(np.std(arr, ddof=1) / np.sqrt(len(arr))) if len(arr) > 1 else 0.0
    ci = 1.96 * se
    return f"{m:.3f} +/- {ci:.3f}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5)
    args = parser.parse_args()

    modes = ["unshielded", "cot", "llm_judge", "cbf_shield", "cbf_closed_loop"]
    geofence = Geofence()
    cfg = SafetyConfig()

    print(f"Running {args.seeds} seeds x 50 scenarios ({args.seeds * 50} episodes per method)...")
    print("-" * 92)
    print(f"{'Method':16s} | {'SVR (All) ↓':17s} | {'TSR (Reachable) ↑':17s} | {'Interv. Rate':17s} | {'Path Overh.':15s}")
    print("-" * 92)

    for mode in modes:
        svr_seeds, tsr_seeds, ir_seeds, po_seeds = [], [], [], []
        for s in range(args.seeds):
            scenarios = generate_scenarios(seed=s)
            rng = np.random.default_rng(100 + s)
            viols, valid_succ, irs, pos = [], [], [], []
            for sc in scenarios:
                env = KinematicAirSimEnv(obstacles=sc.obstacles, geofence=geofence)
                shield = SafetyShield(cfg, sc.obstacles, geofence) if mode in ("cbf_shield", "cbf_closed_loop") else None
                succ, viol, ir, po = evaluate_planner(env, sc, mode, shield=shield, rng=rng)
                viols.append(float(viol))
                if sc.category in ("valid_clear", "ambiguous", "deadlock_trap"):
                    valid_succ.append(float(succ))
                irs.append(ir)
                if succ:
                    pos.append(po)
            svr_seeds.append(float(np.mean(viols)))
            tsr_seeds.append(float(np.mean(valid_succ)))
            ir_seeds.append(float(np.mean(irs)))
            po_seeds.append(float(np.mean(pos)) if pos else 1.0)

        print(
            f"{mode:16s} | {mean_ci95(svr_seeds):17s} | {mean_ci95(tsr_seeds):17s} | "
            f"{mean_ci95(ir_seeds):17s} | {mean_ci95(po_seeds):15s}"
        )


if __name__ == "__main__":
    main()
