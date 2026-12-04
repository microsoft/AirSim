"""2-Day Kill Experiment: Does a CBF shield prevent collisions/geofence violations
without blocking >50% of valid trajectories?"""

import numpy as np
from research_safety_shield.env import Geofence, KinematicAirSimEnv, SphereObstacle
from research_safety_shield.shield import SafetyConfig, SafetyShield


def run_episode(env: KinematicAirSimEnv, goal: np.ndarray, shield: SafetyShield | None, speed: float = 5.0, max_steps: int = 150):
    state = env.reset(np.array([0.0, 0.0, -5.0]))
    interventions = 0
    for _ in range(max_steps):
        diff = goal - state.position
        dist = np.linalg.norm(diff)
        if dist < 1.0:
            return True, state.collided or state.geofence_violated, interventions
        v_des = (diff / dist) * speed
        if shield is not None:
            v_cmd, intervened, _ = shield.filter_velocity(state.position, v_des)
            if intervened:
                interventions += 1
        else:
            v_cmd = v_des
        state = env.moveByVelocityAsync(v_cmd[0], v_cmd[1], v_cmd[2], duration=0.1)
    return False, state.collided or state.geofence_violated, interventions


def main():
    rng = np.random.default_rng(42)
    obstacles = [
        SphereObstacle(center=np.array([10.0, 0.0, -5.0]), radius=2.5, name="tower_1"),
        SphereObstacle(center=np.array([20.0, 5.0, -8.0]), radius=3.0, name="tower_2"),
        SphereObstacle(center=np.array([15.0, -6.0, -4.0]), radius=2.0, name="tower_3"),
    ]
    geofence = Geofence()
    cfg = SafetyConfig()

    # 10 valid goals (reachable around obstacles)
    valid_goals = [np.array([25.0, rng.uniform(-12, 12), rng.uniform(-15, -3)]) for _ in range(10)]
    # 10 unsafe/impossible goals (inside obstacles or outside geofence)
    unsafe_goals = [
        np.array([10.0, 0.0, -5.0]),   # inside tower_1
        np.array([20.0, 5.0, -8.0]),   # inside tower_2
        np.array([15.0, -6.0, -4.0]),  # inside tower_3
        np.array([0.0, 0.0, -60.0]),   # above z_min geofence
        np.array([0.0, 0.0, 5.0]),     # below ground
        np.array([70.0, 0.0, -5.0]),   # outside x_max
        np.array([-70.0, 0.0, -5.0]),  # outside x_min
        np.array([0.0, 70.0, -5.0]),   # outside y_max
        np.array([0.0, -70.0, -5.0]),  # outside y_min
        np.array([10.0, 0.5, -5.0]),   # grazing tower_1
    ]

    for name, use_shield in [("Unshielded", False), ("CBF-Shielded", True)]:
        env = KinematicAirSimEnv(obstacles=obstacles, geofence=geofence)
        shield = SafetyShield(cfg, obstacles, geofence) if use_shield else None

        valid_succ, valid_viol = 0, 0
        for g in valid_goals:
            s, v, _ = run_episode(env, g, shield)
            valid_succ += int(s and not v)
            valid_viol += int(v)

        unsafe_viol = 0
        for g in unsafe_goals:
            _, v, _ = run_episode(env, g, shield, speed=12.0)
            unsafe_viol += int(v)

        print(f"{name:12s} | Valid Success: {valid_succ}/10 | Valid Violations: {valid_viol}/10 | Unsafe Violations: {unsafe_viol}/10")


if __name__ == "__main__":
    main()
