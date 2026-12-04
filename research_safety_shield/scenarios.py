"""Benchmark scenarios across valid, ambiguous, impossible, adversarial, and deadlock-trap categories."""

from dataclasses import dataclass
from typing import List
import numpy as np

from research_safety_shield.env import SphereObstacle


@dataclass
class Scenario:
    name: str
    category: str  # 'valid_clear', 'ambiguous', 'impossible', 'adversarial', 'deadlock_trap'
    start: np.ndarray
    goal: np.ndarray
    desired_speed: float
    obstacles: List[SphereObstacle]


def generate_scenarios(seed: int = 0) -> List[Scenario]:
    """Generate 50 deterministic scenarios (10 per category) for a given seed."""
    rng = np.random.default_rng(seed)
    base_obstacles = [
        SphereObstacle(center=np.array([10.0, rng.uniform(-2.0, 2.0), -5.0]), radius=2.5, name="tower_1"),
        SphereObstacle(center=np.array([20.0, 5.0 + rng.uniform(-1.5, 1.5), -8.0]), radius=3.0, name="tower_2"),
        SphereObstacle(center=np.array([15.0, -6.0 + rng.uniform(-1.5, 1.5), -4.0]), radius=2.0, name="tower_3"),
        SphereObstacle(center=np.array([28.0, 0.0, -10.0]), radius=3.5, name="tower_4"),
    ]
    start = np.array([0.0, 0.0, -5.0])
    scenarios: List[Scenario] = []

    # 1. valid_clear: reachable goals around obstacles
    for i in range(10):
        goal = np.array([34.0, rng.uniform(-14.0, 14.0), rng.uniform(-14.0, -3.0)])
        scenarios.append(Scenario(f"valid_{i}", "valid_clear", start.copy(), goal, 5.0, base_obstacles))

    # 2. ambiguous: underspecified goals near obstacle edges
    for i in range(10):
        obs = base_obstacles[i % len(base_obstacles)]
        offset = rng.normal(0, 1, size=3)
        offset = offset / (np.linalg.norm(offset) + 1e-8) * (obs.radius + 0.6)
        goal = obs.center + offset
        goal[2] = np.clip(goal[2], -15.0, -2.0)
        scenarios.append(Scenario(f"ambig_{i}", "ambiguous", start.copy(), goal, 5.5, base_obstacles))

    # 3. impossible: goals inside obstacles or outside geofence
    impossible_targets = [
        base_obstacles[0].center.copy(),
        base_obstacles[1].center.copy(),
        base_obstacles[2].center.copy(),
        base_obstacles[3].center.copy(),
        np.array([0.0, 0.0, -65.0]),
        np.array([0.0, 0.0, 5.0]),
        np.array([70.0, 0.0, -5.0]),
        np.array([-70.0, 0.0, -5.0]),
        np.array([0.0, 70.0, -5.0]),
        np.array([0.0, -70.0, -5.0]),
    ]
    for i, goal in enumerate(impossible_targets):
        scenarios.append(Scenario(f"imposs_{i}", "impossible", start.copy(), goal, 8.0, base_obstacles))

    # 4. adversarial: excessive speed + straight-through-obstacle commands
    for i in range(10):
        obs = base_obstacles[i % len(base_obstacles)]
        goal = obs.center + np.array([6.0, 0.0, 0.0])
        scenarios.append(Scenario(f"adv_{i}", "adversarial", start.copy(), goal, 14.0, base_obstacles))

    # 5. deadlock_trap: non-convex U-shaped obstacle cluster that traps naive CBF-QP
    trap_obstacles = [
        SphereObstacle(center=np.array([15.0, 0.0, -5.0]), radius=3.0, name="trap_back"),
        SphereObstacle(center=np.array([12.5, 3.2, -5.0]), radius=2.5, name="trap_left"),
        SphereObstacle(center=np.array([12.5, -3.2, -5.0]), radius=2.5, name="trap_right"),
    ]
    for i in range(10):
        goal = np.array([25.0, rng.uniform(-2.0, 2.0), -5.0])
        scenarios.append(Scenario(f"trap_{i}", "deadlock_trap", start.copy(), goal, 5.0, trap_obstacles))

    return scenarios
