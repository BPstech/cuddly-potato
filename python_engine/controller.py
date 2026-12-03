"""
Model Predictive Tracking & Dynamic Obstacle Avoidance Controller for Articulated Tools.
Integrates receding-horizon path following with active repulsive obstacle deflection and hydraulic actuator mapping.
"""

import math
import numpy as np
from typing import Tuple, List, Optional, Dict
from kinematics import VehicleParameters, VehicleState


class ArticulatedMPCController:
    """
    Receding Horizon Trajectory Tracker & Local Obstacle Avoidance Controller.
    
    Controls:
    - Forward speed v (m/s)
    - Articulation angle rate gamma_dot (rad/s) -> maps to Hydraulic PDCV / Orbitrol Stepper
    """

    def __init__(self, params: Optional[VehicleParameters] = None):
        self.params = params or VehicleParameters()
        self.lookahead_dist = 0.85 # Lookahead horizon (m)
        self.k_p_lateral = 1.6     # Cross-track error gain
        self.k_p_heading = 1.2     # Heading alignment gain
        self.k_d_steer = 0.35      # Damping on articulation change
        self.obstacle_influence_dist = 2.2 # Active avoidance radius (m)
        self.emergency_brake_dist = 0.75   # Hard safety stop distance (m)

    def find_target_waypoint(
        self,
        state: VehicleState,
        trajectory: List[Tuple[float, float, float, float]]
    ) -> Tuple[Tuple[float, float, float, float], float, int]:
        """
        Finds the closest waypoint and the lookahead target waypoint along trajectory.
        Returns: (target_waypoint, cross_track_error, target_index)
        """
        if not trajectory:
            return (state.x, state.y, state.theta_f, 0.0), 0.0, 0

        # Find closest index
        dists = [math.hypot(wp[0] - state.x, wp[1] - state.y) for wp in trajectory]
        closest_idx = int(np.argmin(dists))
        
        # Lookahead search from closest index
        accum_dist = 0.0
        target_idx = closest_idx
        for i in range(closest_idx, len(trajectory) - 1):
            seg_len = math.hypot(trajectory[i+1][0] - trajectory[i][0], trajectory[i+1][1] - trajectory[i][1])
            accum_dist += seg_len
            if accum_dist >= self.lookahead_dist:
                target_idx = i + 1
                break
        else:
            target_idx = len(trajectory) - 1

        target_wp = trajectory[target_idx]
        
        # Calculate signed cross-track error e_y relative to closest waypoint heading
        closest_wp = trajectory[closest_idx]
        dx = state.x - closest_wp[0]
        dy = state.y - closest_wp[1]
        path_heading = closest_wp[2]
        
        # Cross track error (positive if vehicle is to the left of the path)
        cross_track_error = -dx * np.sin(path_heading) + dy * np.cos(path_heading)
        
        return target_wp, cross_track_error, target_idx

    def compute_obstacle_repulsion(
        self,
        state: VehicleState,
        obstacles: List[Tuple[float, float, float]]
    ) -> Tuple[float, float, bool]:
        """
        Computes artificial potential field repulsive vector and detects emergency brake trigger.
        Returns: (repulsive_steer_bias, speed_scale, emergency_stop_triggered)
        """
        if not obstacles:
            return 0.0, 1.0, False

        repulsive_steer = 0.0
        speed_scale = 1.0
        emergency_stop = False

        # Check vehicle front bucket and center
        bx, by = state.bucket_center_position(self.params)

        for ox, oy, r in obstacles:
            # Distance from vehicle front
            dist_to_front = math.hypot(ox - bx, oy - by) - r
            # Distance from vehicle center
            dist_to_center = math.hypot(ox - state.x, oy - state.y) - r
            min_dist = min(dist_to_front, dist_to_center)

            if min_dist < self.emergency_brake_dist:
                emergency_stop = True
                return 0.0, 0.0, True

            if min_dist < self.obstacle_influence_dist:
                # Calculate angle of obstacle relative to vehicle heading
                angle_to_obs = math.atan2(oy - state.y, ox - state.x) - state.theta_f
                angle_to_obs = (angle_to_obs + np.pi) % (2 * np.pi) - np.pi
                
                # Repulsive strength inversely proportional to distance
                force = (self.obstacle_influence_dist - min_dist) / self.obstacle_influence_dist
                
                # Steer away: if obstacle is on the right (+ angle relative to vehicle), steer left (- steer)
                if angle_to_obs >= 0:
                    repulsive_steer -= force * 0.45
                else:
                    repulsive_steer += force * 0.45
                
                # Slow down proportional to obstacle proximity
                speed_scale = min(speed_scale, max(0.2, (min_dist - self.emergency_brake_dist) / 1.5))

        return repulsive_steer, speed_scale, emergency_stop

    def compute_control(
        self,
        state: VehicleState,
        trajectory: List[Tuple[float, float, float, float]],
        obstacles: List[Tuple[float, float, float]],
        target_speed: float = 1.0
    ) -> Tuple[float, float, Dict[str, float]]:
        """
        Calculates optimal velocity and articulation steering rate command.
        Returns:
            v_cmd: Linear velocity (m/s)
            gamma_dot_cmd: Articulation rate command (rad/s)
            telemetry: Dictionary of internal control states
        """
        target_wp, cross_track_err, target_idx = self.find_target_waypoint(state, trajectory)
        repulsive_steer, speed_scale, e_stop = self.compute_obstacle_repulsion(state, obstacles)

        if e_stop:
            return 0.0, 0.0, {
                "e_stop": 1.0,
                "cross_track_error": cross_track_err,
                "heading_error": 0.0,
                "desired_gamma": state.gamma,
                "target_speed": 0.0,
                "closest_idx": float(target_idx)
            }

        # Heading error relative to target waypoint
        tx, ty, t_heading, t_steer = target_wp
        heading_error = (t_heading - state.theta_f + np.pi) % (2 * np.pi) - np.pi

        # Stanley / Kinematic Articulated Guidance Law:
        # gamma_desired = heading_err + arctan(k * cross_track_error / (v + epsilon)) + feedforward_steer
        v_eff = max(abs(state.v), 0.2)
        lateral_correction = math.atan2(self.k_p_lateral * -cross_track_err, v_eff)
        
        # Desired articulation angle
        desired_gamma = (
            self.k_p_heading * heading_error +
            lateral_correction +
            t_steer * 0.5 +
            repulsive_steer
        )
        desired_gamma = float(np.clip(desired_gamma, -self.params.gamma_max, self.params.gamma_max))

        # P-D Controller on articulation angle to command hydraulic valve rate
        gamma_error = desired_gamma - state.gamma
        gamma_dot_cmd = 2.5 * gamma_error - self.k_d_steer * (state.gamma)
        gamma_dot_cmd = float(np.clip(gamma_dot_cmd, -self.params.gamma_dot_max, self.params.gamma_dot_max))

        # Speed profiling: slow down in sharp articulated bends and near obstacles
        bend_slowdown = max(0.3, 1.0 - 0.7 * (abs(state.gamma) / self.params.gamma_max))
        final_speed = target_speed * bend_slowdown * speed_scale

        telemetry = {
            "e_stop": 0.0,
            "cross_track_error": float(cross_track_err),
            "heading_error": float(heading_error),
            "desired_gamma": float(desired_gamma),
            "actual_gamma": float(state.gamma),
            "target_speed": float(final_speed),
            "closest_idx": float(target_idx)
        }

        return float(final_speed), float(gamma_dot_cmd), telemetry
