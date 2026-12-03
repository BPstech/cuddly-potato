"""
Behavior Tree (BT) Autonomous Executive for Underground Mining Operations.
Implements robust hierarchical decision-making, fault tolerance, and multi-mode autonomy.
"""

from enum import Enum
from typing import List, Tuple, Dict, Any, Optional
import math
from kinematics import VehicleParameters, VehicleState
from planner import UndergroundPathPlanner
from controller import ArticulatedMPCController


class NodeStatus(Enum):
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class MissionState(Enum):
    STANDBY = "STANDBY"
    PLANNING = "PLANNING"
    HAULING = "HAULING"
    AVOIDING_OBSTACLE = "AVOIDING_OBSTACLE"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    REPLANNING = "REPLANNING"
    DUMPING = "DUMPING"
    COMPLETED = "COMPLETED"


class UndergroundMissionExecutive:
    """
    Supervisory Controller managing autonomous underground cycles:
    Muckpile -> Load -> Haul -> Avoid Obstacles -> Dump Chute -> Return
    """

    def __init__(self, params: Optional[VehicleParameters] = None):
        self.params = params or VehicleParameters()
        self.planner = UndergroundPathPlanner(self.params)
        self.controller = ArticulatedMPCController(self.params)
        
        self.mission_state = MissionState.STANDBY
        self.current_trajectory: List[Tuple[float, float, float, float]] = []
        self.active_goal: Optional[Tuple[float, float]] = None
        self.obstacles: List[Tuple[float, float, float]] = []
        self.fault_log: List[str] = []

    def set_goal(self, goal: Tuple[float, float], current_state: VehicleState):
        """Dispatches a new navigation target."""
        self.active_goal = goal
        self.mission_state = MissionState.PLANNING
        self._replan(current_state)

    def update_obstacles(self, obstacles: List[Tuple[float, float, float]]):
        """Updates live obstacle list from LiDAR / proximity sensors."""
        self.obstacles = obstacles

    def _replan(self, current_state: VehicleState) -> bool:
        """Executes kinematic path replanning."""
        if not self.active_goal:
            return False
        
        path = self.planner.plan(current_state, self.active_goal, self.obstacles)
        if path and len(path) > 1:
            self.current_trajectory = path
            self.mission_state = MissionState.HAULING
            return True
        else:
            self.mission_state = MissionState.STANDBY
            self.fault_log.append("Planning failed: No collision-free route to target.")
            return False

    def tick(self, state: VehicleState) -> Tuple[float, float, Dict[str, Any]]:
        """
        Executes one evaluation cycle of the Behavior Tree.
        Returns: (v_cmd, gamma_dot_cmd, status_report)
        """
        # Condition 1: Emergency check
        repulsive_steer, speed_scale, e_stop = self.controller.compute_obstacle_repulsion(state, self.obstacles)
        if e_stop:
            self.mission_state = MissionState.EMERGENCY_STOP
            return 0.0, 0.0, {
                "mission_state": self.mission_state.value,
                "reason": "CRITICAL_PROXIMITY_VIOLATION",
                "trajectory_len": len(self.current_trajectory),
                "goal_distance": math.hypot(self.active_goal[0] - state.x, self.active_goal[1] - state.y) if self.active_goal else 0.0
            }

        # Condition 2: Goal reached check
        if self.active_goal:
            dist_to_goal = math.hypot(self.active_goal[0] - state.x, self.active_goal[1] - state.y)
            if dist_to_goal < 0.4:
                self.mission_state = MissionState.COMPLETED
                return 0.0, 0.0, {
                    "mission_state": self.mission_state.value,
                    "reason": "TARGET_REACHED",
                    "trajectory_len": len(self.current_trajectory),
                    "goal_distance": dist_to_goal
                }

        # Condition 3: Active haulage tracking
        if self.mission_state in [MissionState.HAULING, MissionState.AVOIDING_OBSTACLE]:
            if not self.current_trajectory:
                self._replan(state)
            
            v_cmd, gamma_dot_cmd, telemetry = self.controller.compute_control(
                state, self.current_trajectory, self.obstacles
            )
            
            # Check if dynamically avoiding
            if abs(repulsive_steer) > 0.05 or speed_scale < 0.8:
                self.mission_state = MissionState.AVOIDING_OBSTACLE
            else:
                self.mission_state = MissionState.HAULING

            telemetry.update({
                "mission_state": self.mission_state.value,
                "goal_distance": math.hypot(self.active_goal[0] - state.x, self.active_goal[1] - state.y) if self.active_goal else 0.0,
                "trajectory_len": len(self.current_trajectory)
            })
            return v_cmd, gamma_dot_cmd, telemetry

        # Default fallback
        return 0.0, 0.0, {"mission_state": self.mission_state.value}
