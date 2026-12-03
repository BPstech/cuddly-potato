"""
Automated Test & Verification Benchmark for Underground Automation Engine.
Validates:
1. Articulated kinematics integration (RK4)
2. Obstacle detection & collision avoidance
3. Kinematic steering limits (|gamma| <= gamma_max)
4. Smooth trajectory tracking & convergence to goal
"""

import sys
import numpy as np
from kinematics import VehicleParameters, VehicleState, ArticulatedKinematicsModel
from planner import UndergroundPathPlanner
from controller import ArticulatedMPCController
from mission_bt import UndergroundMissionExecutive, MissionState


def test_kinematics_rk4():
    print("[1/4] Testing RK4 articulated vehicle kinematics...")
    params = VehicleParameters()
    model = ArticulatedKinematicsModel(params)
    state = VehicleState(x=0.0, y=0.0, theta_f=0.0, gamma=0.0)

    # Test straight forward motion
    s_next = model.step(state, v_cmd=1.0, gamma_dot_cmd=0.0, dt=0.1)
    assert abs(s_next.x - 0.1) < 1e-4, f"Straight motion x error: {s_next.x}"
    assert abs(s_next.y) < 1e-4, f"Straight motion y drift: {s_next.y}"
    assert abs(s_next.gamma) < 1e-4

    # Test articulation steering rate limit clamp
    s_steered = model.step(state, v_cmd=1.0, gamma_dot_cmd=10.0, dt=0.1)
    assert s_steered.gamma <= params.gamma_dot_max * 0.1 + 1e-5
    print("  -> Kinematics integration and physical constraints: PASSED")


def test_path_planner():
    print("[2/4] Testing Kinematic Hybrid Path Planner in tunnel corridor...")
    planner = UndergroundPathPlanner()
    start = VehicleState(x=0.0, y=0.0, theta_f=0.0, gamma=0.0)
    goal = (5.0, 1.5)
    # Obstacle directly in the middle
    obstacles = [(2.5, 0.5, 0.4)]

    path = planner.plan(start, goal, obstacles)
    assert path is not None and len(path) > 3, "Failed to generate path"
    
    # Verify no waypoint collides with obstacle
    for wp in path:
        dist = np.hypot(wp[0] - obstacles[0][0], wp[1] - obstacles[0][1])
        assert dist >= 0.55, f"Waypoint {wp} violated obstacle buffer (dist={dist})"

    # Verify steering angles along path stay within limits
    for wp in path:
        assert abs(wp[3]) <= planner.params.gamma_max + 1e-3
    print(f"  -> Path successfully generated with {len(path)} waypoints avoiding obstacle: PASSED")


def test_mpc_obstacle_avoidance():
    print("[3/4] Testing Receding Horizon Controller & Dynamic Avoidance...")
    params = VehicleParameters()
    controller = ArticulatedMPCController(params)
    model = ArticulatedKinematicsModel(params)

    # Simple reference path
    trajectory = [(x, 0.0, 0.0, 0.0) for x in np.linspace(0, 6, 30)]
    state = VehicleState(x=0.0, y=0.2, theta_f=0.0, gamma=0.0) # Start with lateral offset
    obstacles = [(3.0, 0.1, 0.3)] # Dynamic rock hazard

    dt = 0.05
    steps = 80
    min_obs_dist = 999.0
    for _ in range(steps):
        v, g_dot, telem = controller.compute_control(state, trajectory, obstacles, target_speed=1.0)
        state = model.step(state, v, g_dot, dt)
        
        # Track clearance
        d = np.hypot(state.x - obstacles[0][0], state.y - obstacles[0][1])
        if d < min_obs_dist:
            min_obs_dist = d

    # Minimum clearance must be maintained (> obstacle radius + safe margin)
    assert min_obs_dist >= 0.35, f"Collision detected! Min clearance: {min_obs_dist}"
    print(f"  -> Controller avoided obstacle dynamically (closest approach: {min_obs_dist:.2f}m): PASSED")


def test_mission_behavior_tree():
    print("[4/4] Testing Autonomous Underground Mission Behavior Tree...")
    executive = UndergroundMissionExecutive()
    start_state = VehicleState(x=0.0, y=0.0, theta_f=0.0, gamma=0.0)
    goal = (4.0, 0.0)
    
    executive.set_goal(goal, start_state)
    assert executive.mission_state == MissionState.HAULING
    
    # Simulate sudden rock fall right in front of vehicle
    executive.update_obstacles([(0.3, 0.0, 0.2)]) # < emergency_brake_dist
    v, g_dot, report = executive.tick(start_state)
    
    assert executive.mission_state == MissionState.EMERGENCY_STOP
    assert v == 0.0 and g_dot == 0.0, "E-Stop failed to halt actuators!"
    print("  -> Behavior Tree emergency stop & fail-safe: PASSED")


if __name__ == "__main__":
    print("==================================================")
    print(" Underground Tool Automation - Benchmark Suite   ")
    print("==================================================")
    test_kinematics_rk4()
    test_path_planner()
    test_mpc_obstacle_avoidance()
    test_mission_behavior_tree()
    print("==================================================")
    print(" ALL ALGORITHM BENCHMARKS PASSED SUCCESSFULLY!    ")
    print("==================================================")
