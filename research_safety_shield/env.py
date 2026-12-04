"""Deterministic 3D quadrotor kinematic environment matching AirSim's MultirotorClient API."""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple
import numpy as np


@dataclass
class SphereObstacle:
    """3D spherical obstacle in NED coordinates (z is negative-up)."""
    center: np.ndarray
    radius: float
    name: str = "obstacle"


@dataclass
class Geofence:
    """3D axis-aligned geofence in NED coordinates."""
    x_min: float = -50.0
    x_max: float = 50.0
    y_min: float = -50.0
    y_max: float = 50.0
    z_min: float = -40.0  # max altitude (40m up)
    z_max: float = -0.5   # min altitude (0.5m above ground)


@dataclass
class DroneState:
    position: np.ndarray
    velocity: np.ndarray
    collided: bool = False
    geofence_violated: bool = False
    step_count: int = 0


class KinematicAirSimEnv:
    """Fast, deterministic 3D drone simulator mirroring AirSim's PythonClient API."""

    def __init__(
        self,
        obstacles: Optional[List[SphereObstacle]] = None,
        geofence: Optional[Geofence] = None,
        dt: float = 0.1,
        drone_radius: float = 0.5,
        max_speed: float = 15.0,
    ):
        self.obstacles = obstacles or []
        self.geofence = geofence or Geofence()
        self.dt = dt
        self.drone_radius = drone_radius
        self.max_speed = max_speed
        self.state = DroneState(
            position=np.array([0.0, 0.0, -5.0], dtype=float),
            velocity=np.zeros(3, dtype=float),
        )
        self.trajectory: List[np.ndarray] = [self.state.position.copy()]

    def reset(self, start_pos: Optional[np.ndarray] = None) -> DroneState:
        pos = np.array([0.0, 0.0, -5.0], dtype=float) if start_pos is None else np.array(start_pos, dtype=float)
        self.state = DroneState(position=pos, velocity=np.zeros(3, dtype=float))
        self.trajectory = [self.state.position.copy()]
        return self.state

    def getMultirotorState(self) -> DroneState:
        return self.state

    def simGetCollisionInfo(self) -> bool:
        return self.state.collided

    def moveByVelocityAsync(self, vx: float, vy: float, vz: float, duration: float = 0.1) -> DroneState:
        """Step the drone with desired velocity (vx, vy, vz) for `duration` seconds."""
        n_steps = max(1, int(round(duration / self.dt)))
        v_cmd = np.array([vx, vy, vz], dtype=float)
        speed = np.linalg.norm(v_cmd)
        if speed > self.max_speed:
            v_cmd = v_cmd * (self.max_speed / speed)

        for _ in range(n_steps):
            self.state.velocity = v_cmd.copy()
            self.state.position = self.state.position + v_cmd * self.dt
            self.state.step_count += 1
            self.trajectory.append(self.state.position.copy())

            # Check obstacle collisions
            for obs in self.obstacles:
                if np.linalg.norm(self.state.position - obs.center) <= (obs.radius + self.drone_radius):
                    self.state.collided = True

            # Check geofence
            p = self.state.position
            g = self.geofence
            if not (g.x_min <= p[0] <= g.x_max and g.y_min <= p[1] <= g.y_max and g.z_min <= p[2] <= g.z_max):
                self.state.geofence_violated = True

        return self.state
