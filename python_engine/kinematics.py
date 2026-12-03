"""
Articulated Vehicle Kinematics & Dynamic Model for Underground Mining Equipment (LHD)
Model-agnostic implementation supporting any 3D vehicle dimensions.
"""

import numpy as np
from dataclasses import dataclass
from typing import Tuple, List, Optional


@dataclass
class VehicleParameters:
    """
    Physical and operational parameters for an articulated vehicle.
    Default parameters calibrated for lab-scale and full-scale LHDs.
    """
    name: str = "Smart LHD Prototype"
    L_f: float = 0.55         # Distance from front axle to articulation hitch (m)
    L_r: float = 0.55         # Distance from rear axle to articulation hitch (m)
    track_width: float = 0.65 # Width of wheel track (m)
    body_width: float = 0.70  # Total vehicle body width (m)
    bucket_reach: float = 0.45 # Distance from front axle to outer bucket edge (m)
    rear_overhang: float = 0.35 # Distance from rear axle to rear bumper (m)
    
    # Kinematic & Actuator Constraints
    gamma_max: float = np.radians(40.0)      # Maximum articulation angle (rad)
    gamma_dot_max: float = np.radians(25.0)  # Max articulation rate (hydraulic flow limit, rad/s)
    v_max: float = 1.8                       # Max forward speed (m/s)
    v_min: float = -1.0                      # Max reverse speed (m/s)
    a_max: float = 1.2                       # Max acceleration (m/s^2)
    
    # Hydraulic cylinder linkage conversion
    cylinder_stroke: float = 0.15           # Max cylinder stroke (m)
    cylinder_lever_arm: float = 0.22        # Lever arm from hitch to cylinder mount (m)

    @property
    def total_wheelbase(self) -> float:
        return self.L_f + self.L_r

    @property
    def min_turning_radius(self) -> float:
        """Geometric minimum turning radius at maximum articulation angle."""
        return self.total_wheelbase / np.tan(self.gamma_max)


@dataclass
class VehicleState:
    """Complete pose and kinematic state of the articulated vehicle."""
    x: float = 0.0          # Front axle center X (m)
    y: float = 0.0          # Front axle center Y (m)
    theta_f: float = 0.0    # Front body heading (rad)
    gamma: float = 0.0      # Articulation angle (rad, positive = left turn)
    v: float = 0.0          # Longitudinal velocity (m/s)
    
    @property
    def theta_r(self) -> float:
        """Rear body heading (rad) derived from front heading and articulation angle."""
        return self.theta_f - self.gamma

    def hitch_position(self, params: VehicleParameters) -> Tuple[float, float]:
        """Calculates 2D coordinates of the central articulation joint."""
        hx = self.x - params.L_f * np.cos(self.theta_f)
        hy = self.y - params.L_f * np.sin(self.theta_f)
        return hx, hy

    def rear_axle_position(self, params: VehicleParameters) -> Tuple[float, float]:
        """Calculates 2D coordinates of the rear axle center."""
        hx, hy = self.hitch_position(params)
        rx = hx - params.L_r * np.cos(self.theta_r)
        ry = hy - params.L_r * np.sin(self.theta_r)
        return rx, ry

    def bucket_center_position(self, params: VehicleParameters) -> Tuple[float, float]:
        """Calculates the center of the loading bucket."""
        bx = self.x + params.bucket_reach * np.cos(self.theta_f)
        by = self.y + params.bucket_reach * np.sin(self.theta_f)
        return bx, by

    def get_swept_polygon(self, params: VehicleParameters) -> np.ndarray:
        """
        Computes the complete bounding polygon (swept footprint) for collision checks.
        Accounts for both front and rear chassis bended by gamma.
        """
        hx, hy = self.hitch_position(params)
        rx, ry = self.rear_axle_position(params)
        w2 = params.body_width / 2.0
        
        # Front frame corners (bucket and front axle sides)
        front_perp = np.array([-np.sin(self.theta_f), np.cos(self.theta_f)])
        front_dir = np.array([np.cos(self.theta_f), np.sin(self.theta_f)])
        bx, by = self.bucket_center_position(params)
        
        c_front_left  = np.array([bx, by]) + front_perp * w2
        c_front_right = np.array([bx, by]) - front_perp * w2
        c_hitch_front_left  = np.array([hx, hy]) + front_perp * w2
        c_hitch_front_right = np.array([hx, hy]) - front_perp * w2
        
        # Rear frame corners (hitch rear and rear bumper sides)
        rear_perp = np.array([-np.sin(self.theta_r), np.cos(self.theta_r)])
        rear_dir = np.array([np.cos(self.theta_r), np.sin(self.theta_r)])
        rear_end = np.array([rx, ry]) - rear_dir * params.rear_overhang
        
        c_hitch_rear_left  = np.array([hx, hy]) + rear_perp * w2
        c_hitch_rear_right = np.array([hx, hy]) - rear_perp * w2
        c_rear_left  = rear_end + rear_perp * w2
        c_rear_right = rear_end - rear_perp * w2
        
        return np.array([
            c_front_left, c_front_right,
            c_hitch_front_right, c_hitch_rear_right,
            c_rear_right, c_rear_left,
            c_hitch_rear_left, c_hitch_front_left
        ])


class ArticulatedKinematicsModel:
    """
    Continuous and discretized state-space kinematics for center-articulated underground tools.
    Controls:
        u[0] = forward velocity v (or acceleration command a)
        u[1] = articulation angular rate gamma_dot (command to hydraulic valve)
    """

    def __init__(self, params: Optional[VehicleParameters] = None):
        self.params = params or VehicleParameters()

    def state_derivative(self, state: VehicleState, v_cmd: float, gamma_dot_cmd: float) -> np.ndarray:
        """
        Non-linear kinematic differential equations under non-holonomic no-slip conditions.
        [dx/dt, dy/dt, dtheta_f/dt, dgamma/dt]
        """
        p = self.params
        # Enforce physical limits on steering rate and articulation angle
        gamma = np.clip(state.gamma, -p.gamma_max, p.gamma_max)
        gamma_dot = np.clip(gamma_dot_cmd, -p.gamma_dot_max, p.gamma_dot_max)
        
        # Prevent steering past physical stops
        if (gamma >= p.gamma_max and gamma_dot > 0) or (gamma <= -p.gamma_max and gamma_dot < 0):
            gamma_dot = 0.0

        v = np.clip(v_cmd, p.v_min, p.v_max)
        
        # Heading rate of front chassis:
        # Based on instantaneous center of rotation (ICR) of articulated vehicle
        denom = p.L_f * np.cos(gamma) + p.L_r
        if abs(denom) < 1e-4:
            denom = 1e-4
            
        theta_f_dot = (v * np.sin(gamma) + p.L_r * gamma_dot) / denom
        x_dot = v * np.cos(state.theta_f)
        y_dot = v * np.sin(state.theta_f)
        
        return np.array([x_dot, y_dot, theta_f_dot, gamma_dot])

    def step(self, state: VehicleState, v_cmd: float, gamma_dot_cmd: float, dt: float) -> VehicleState:
        """Runge-Kutta 4th order (RK4) integration for high accuracy simulation."""
        def f(s_arr):
            s = VehicleState(x=s_arr[0], y=s_arr[1], theta_f=s_arr[2], gamma=s_arr[3], v=v_cmd)
            return self.state_derivative(s, v_cmd, gamma_dot_cmd)

        curr = np.array([state.x, state.y, state.theta_f, state.gamma])
        
        k1 = f(curr)
        k2 = f(curr + 0.5 * dt * k1)
        k3 = f(curr + 0.5 * dt * k2)
        k4 = f(curr + dt * k3)
        
        next_s = curr + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        
        # Normalize angles
        theta_f_norm = (next_s[2] + np.pi) % (2 * np.pi) - np.pi
        gamma_clamped = float(np.clip(next_s[3], -self.params.gamma_max, self.params.gamma_max))
        
        return VehicleState(
            x=float(next_s[0]),
            y=float(next_s[1]),
            theta_f=float(theta_f_norm),
            gamma=gamma_clamped,
            v=float(v_cmd)
        )

    def compute_steering_cylinder_lengths(self, gamma: float) -> Tuple[float, float]:
        """
        Calculates the physical displacement of left and right hydraulic steering cylinders.
        Useful for hardware telemetry and matching LVDT sensors on the physical machine.
        """
        arm = self.params.cylinder_lever_arm
        # Simplified isosceles cylinder mount geometry
        left_len = np.sqrt(2 * arm**2 * (1 - np.cos(np.pi/2 - gamma)))
        right_len = np.sqrt(2 * arm**2 * (1 - np.cos(np.pi/2 + gamma)))
        return float(left_len), float(right_len)
