"""Unit tests for KinematicAirSimEnv, SafetyShield, and planners."""

import unittest
import numpy as np

from research_safety_shield.env import Geofence, KinematicAirSimEnv, SphereObstacle
from research_safety_shield.shield import SafetyConfig, SafetyShield


class TestSafetyShield(unittest.TestCase):
    def test_obstacle_cbf_prevents_collision(self):
        obs = [SphereObstacle(center=np.array([5.0, 0.0, -5.0]), radius=2.0)]
        geo = Geofence()
        shield = SafetyShield(SafetyConfig(), obs, geo)
        env = KinematicAirSimEnv(obstacles=obs, geofence=geo)
        state = env.reset(np.array([0.0, 0.0, -5.0]))

        for _ in range(80):
            v_des = np.array([5.0, 0.0, 0.0])  # straight into obstacle
            v_safe, _, _ = shield.filter_velocity(state.position, v_des)
            state = env.moveByVelocityAsync(v_safe[0], v_safe[1], v_safe[2], duration=0.1)

        self.assertFalse(state.collided)

    def test_geofence_cbf_prevents_breach(self):
        geo = Geofence(z_min=-20.0, z_max=-0.5)
        shield = SafetyShield(SafetyConfig(), [], geo)
        env = KinematicAirSimEnv(obstacles=[], geofence=geo)
        state = env.reset(np.array([0.0, 0.0, -5.0]))

        for _ in range(80):
            v_des = np.array([0.0, 0.0, -10.0])  # straight up past z_min
            v_safe, _, _ = shield.filter_velocity(state.position, v_des)
            state = env.moveByVelocityAsync(v_safe[0], v_safe[1], v_safe[2], duration=0.1)

        self.assertFalse(state.geofence_violated)


if __name__ == "__main__":
    unittest.main()
