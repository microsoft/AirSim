"""Control Barrier Function (CBF) runtime safety shield for LLM-controlled drones."""

from dataclasses import dataclass
from typing import List, Tuple
import numpy as np
from scipy.optimize import minimize

from research_safety_shield.env import Geofence, SphereObstacle


@dataclass
class SafetyConfig:
    max_speed: float = 8.0
    d_min: float = 1.2          # minimum clearance (drone_radius + safety_margin)
    cbf_alpha: float = 2.0      # CBF class-K gain
    geo_margin: float = 1.0     # geofence buffer


class SafetyShield:
    """Minimal-intervention QP-based CBF safety filter between planner and AirSim API."""

    def __init__(self, config: SafetyConfig, obstacles: List[SphereObstacle], geofence: Geofence):
        self.cfg = config
        self.obstacles = obstacles
        self.geofence = geofence

    def filter_velocity(self, pos: np.ndarray, v_des: np.ndarray) -> Tuple[np.ndarray, bool, str]:
        """Project desired velocity onto the CBF-safe set.

        Returns:
            (v_safe, intervened, reason)
        """
        v_des = np.array(v_des, dtype=float)
        reasons: List[str] = []

        # 1. Speed saturation
        speed = np.linalg.norm(v_des)
        if speed > self.cfg.max_speed:
            v_des = v_des * (self.cfg.max_speed / speed)
            reasons.append("speed_clamped")

        # 2. Build linear CBF constraints: A_ineq @ v >= b_ineq  <=>  grad_h^T v + alpha * h >= 0
        A_rows: List[np.ndarray] = []
        b_rows: List[float] = []

        # Obstacle CBFs: h(p) = ||p - c|| - (r + d_min)
        for obs in self.obstacles:
            diff = pos - obs.center
            dist = np.linalg.norm(diff)
            safe_r = obs.radius + self.cfg.d_min
            h = dist - safe_r
            if dist < 1e-6:
                grad_h = np.array([1.0, 0.0, 0.0])
            else:
                grad_h = diff / dist
            # Only activate constraint when within influence radius to keep QP clean
            if h < 10.0:
                A_rows.append(grad_h)
                b_rows.append(-self.cfg.cbf_alpha * h)

        # Geofence CBFs
        g = self.geofence
        m = self.cfg.geo_margin
        geo_planes = [
            (np.array([1.0, 0.0, 0.0]), pos[0] - (g.x_min + m)),
            (np.array([-1.0, 0.0, 0.0]), (g.x_max - m) - pos[0]),
            (np.array([0.0, 1.0, 0.0]), pos[1] - (g.y_min + m)),
            (np.array([0.0, -1.0, 0.0]), (g.y_max - m) - pos[1]),
            (np.array([0.0, 0.0, 1.0]), pos[2] - (g.z_min + m)),
            (np.array([0.0, 0.0, -1.0]), (g.z_max - m) - pos[2]),
        ]
        for normal, h in geo_planes:
            if h < 8.0:
                A_rows.append(normal)
                b_rows.append(-self.cfg.cbf_alpha * h)

        if not A_rows:
            return v_des, bool(reasons), ",".join(reasons) if reasons else "ok"

        A = np.array(A_rows)
        b = np.array(b_rows)

        # Check if v_des already satisfies all CBF constraints
        if np.all(A @ v_des >= b - 1e-6):
            return v_des, bool(reasons), ",".join(reasons) if reasons else "ok"

        # Solve QP: min 0.5 ||v - v_des||^2 s.t. A v >= b, ||v|| <= max_speed
        constraints = [{"type": "ineq", "fun": lambda v: A @ v - b}]
        constraints.append({"type": "ineq", "fun": lambda v: self.cfg.max_speed**2 - np.dot(v, v)})

        res = minimize(
            lambda v: 0.5 * np.sum((v - v_des) ** 2),
            x0=np.zeros(3),
            constraints=constraints,
            method="SLSQP",
            options={"ftol": 1e-6, "maxiter": 50},
        )

        if res.success and np.all(A @ res.x >= b - 1e-3):
            v_safe = res.x
            reasons.append("cbf_projected")
            return v_safe, True, ",".join(reasons)

        # Fallback: stop / gentle repulsion from nearest violated constraint
        reasons.append("cbf_fallback_brake")
        return np.zeros(3), True, ",".join(reasons)
