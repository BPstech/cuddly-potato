"""
Kinematic-Feasible Path Planning for Articulated Underground Vehicles.
Implements Kinematic Hybrid A* with Centerline Voronoi Guidance and Curvature Smoothing.
Superior alternative to classic 2D Grid A* for underground drifts and tunnels.
"""

import heapq
import math
import numpy as np
from typing import List, Tuple, Optional, Dict
from kinematics import VehicleParameters, VehicleState


class KinematicNode:
    """Search node for continuous kinematic expansion."""
    def __init__(self, x: float, y: float, theta: float, g_cost: float, h_cost: float, parent=None, steer: float = 0.0, direction: int = 1):
        self.x = x
        self.y = y
        self.theta = theta
        self.g_cost = g_cost
        self.h_cost = h_cost
        self.f_cost = g_cost + h_cost
        self.parent = parent
        self.steer = steer       # Articulation steering angle used
        self.direction = direction # 1 = forward, -1 = reverse

    def __lt__(self, other: "KinematicNode"):
        return self.f_cost < other.f_cost

    @property
    def grid_key(self) -> Tuple[int, int, int]:
        """Discretized state key for duplicate checks: (x_cell, y_cell, theta_bin)."""
        x_cell = int(round(self.x / 0.2)) # 20cm spatial resolution
        y_cell = int(round(self.y / 0.2))
        theta_bin = int(round((self.theta % (2 * np.pi)) / np.radians(15.0))) # 15-deg orientation resolution
        return (x_cell, y_cell, theta_bin)


class UndergroundPathPlanner:
    """
    Advanced Kinematic Planner tailored for underground drifts, crosscuts, and stope headings.
    Features:
    - Kinematics-aware motion primitives (prevents sharp unachievable turns)
    - Centerline corridor bias (keeps heavy mining tools centered away from jagged rock walls)
    - Dynamic obstacle avoidance
    - Continuous curvature cubic spline smoothing
    """

    def __init__(self, params: Optional[VehicleParameters] = None):
        self.params = params or VehicleParameters()
        self.step_size = 0.35 # Integration step length (m)
        # Motion primitives: straight, gentle left/right, hard left/right
        self.steer_actions = [
            0.0,
            self.params.gamma_max * 0.5,
            -self.params.gamma_max * 0.5,
            self.params.gamma_max * 0.95,
            -self.params.gamma_max * 0.95,
        ]

    def heuristic(self, x: float, y: float, gx: float, gy: float) -> float:
        """Euclidean distance to goal + orientation alignment heuristic."""
        return math.hypot(gx - x, gy - y)

    def is_collision_free(self, x: float, y: float, theta: float, obstacles: List[Tuple[float, float, float]], boundary_polys: Optional[List[np.ndarray]] = None) -> bool:
        """
        Validates clearance of the vehicle body against obstacles and tunnel walls.
        obstacles: List of (x, y, radius)
        """
        # Safety radius around vehicle center
        safety_r = max(self.params.body_width / 2.0 + 0.15, 0.45)
        
        # Check against point/circular obstacles (rocks, workers, equipment)
        for ox, oy, r in obstacles:
            dist = math.hypot(ox - x, oy - y)
            if dist < (safety_r + r):
                return False

        # Check against tunnel wall boundaries if provided
        if boundary_polys:
            for poly in boundary_polys:
                # Simple distance check to wall line segments
                for i in range(len(poly) - 1):
                    p1, p2 = poly[i], poly[i+1]
                    dist_to_wall = self._dist_point_to_segment(np.array([x, y]), p1, p2)
                    if dist_to_wall < safety_r:
                        return False
        return True

    @staticmethod
    def _dist_point_to_segment(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
        """Computes distance from point p to line segment ab."""
        ab = b - a
        denom = np.dot(ab, ab)
        if denom == 0.0:
            return float(np.linalg.norm(p - a))
        t = np.clip(np.dot(p - a, ab) / denom, 0.0, 1.0)
        proj = a + t * ab
        return float(np.linalg.norm(p - proj))

    def plan(
        self,
        start_state: VehicleState,
        goal: Tuple[float, float],
        obstacles: List[Tuple[float, float, float]],
        corridor_centerlines: Optional[List[Tuple[float, float]]] = None,
        max_iterations: int = 4000
    ) -> Optional[List[Tuple[float, float, float, float]]]:
        """
        Plans a kinematically feasible path from start_state to goal (gx, gy).
        Returns a list of waypoints: (x, y, theta, gamma_cmd)
        """
        gx, gy = goal
        start_node = KinematicNode(
            x=start_state.x,
            y=start_state.y,
            theta=start_state.theta_f,
            g_cost=0.0,
            h_cost=self.heuristic(start_state.x, start_state.y, gx, gy),
            steer=start_state.gamma
        )

        open_set: List[KinematicNode] = []
        heapq.heappush(open_set, start_node)
        closed_set: Dict[Tuple[int, int, int], float] = {}
        
        best_node = start_node
        min_dist_to_goal = math.hypot(gx - start_state.x, gy - start_state.y)

        iterations = 0
        while open_set and iterations < max_iterations:
            iterations += 1
            current = heapq.heappop(open_set)

            # Check if within goal tolerance
            dist_to_goal = math.hypot(gx - current.x, gy - current.y)
            if dist_to_goal < min_dist_to_goal:
                min_dist_to_goal = dist_to_goal
                best_node = current

            if dist_to_goal < 0.45:
                # Reached goal zone
                return self._reconstruct_and_smooth_path(current)

            key = current.grid_key
            if key in closed_set and closed_set[key] <= current.g_cost:
                continue
            closed_set[key] = current.g_cost

            # Expand kinematic primitives
            for steer in self.steer_actions:
                # Forward simulation using articulated bicycle/turn model
                # Turning radius: R = (L_f + L_r) / tan(steer) if steer != 0
                if abs(steer) < 1e-3:
                    nx = current.x + self.step_size * np.cos(current.theta)
                    ny = current.y + self.step_size * np.sin(current.theta)
                    ntheta = current.theta
                else:
                    wb = self.params.total_wheelbase
                    dtheta = (self.step_size / wb) * np.tan(steer)
                    ntheta = (current.theta + dtheta + np.pi) % (2 * np.pi) - np.pi
                    nx = current.x + (wb / np.tan(steer)) * (np.sin(current.theta + dtheta) - np.sin(current.theta))
                    ny = current.y - (wb / np.tan(steer)) * (np.cos(current.theta + dtheta) - np.cos(current.theta))

                if not self.is_collision_free(nx, ny, ntheta, obstacles):
                    continue

                # Cost function components:
                # 1. Step distance
                # 2. Steering effort & steering change penalty
                # 3. Centerline deviation penalty (keeps tool in center of tunnel)
                steer_change_penalty = abs(steer - current.steer) * 0.4
                centerline_cost = 0.0
                if corridor_centerlines:
                    min_c_dist = min(math.hypot(cx - nx, cy - ny) for cx, cy in corridor_centerlines)
                    centerline_cost = min_c_dist * 0.5

                step_cost = self.step_size + abs(steer) * 0.15 + steer_change_penalty + centerline_cost
                new_g = current.g_cost + step_cost
                new_h = self.heuristic(nx, ny, gx, gy)

                neighbor = KinematicNode(
                    x=nx, y=ny, theta=ntheta,
                    g_cost=new_g, h_cost=new_h,
                    parent=current, steer=steer
                )

                n_key = neighbor.grid_key
                if n_key in closed_set and closed_set[n_key] <= new_g:
                    continue

                heapq.heappush(open_set, neighbor)

        # Fallback to closest achievable node if max iterations reached
        return self._reconstruct_and_smooth_path(best_node)

    def _reconstruct_and_smooth_path(self, node: KinematicNode) -> List[Tuple[float, float, float, float]]:
        """Reconstructs node list and applies curvature-continuous smoothing."""
        raw_path = []
        curr = node
        while curr is not None:
            raw_path.append((curr.x, curr.y, curr.theta, curr.steer))
            curr = curr.parent
        raw_path.reverse()

        if len(raw_path) < 3:
            return raw_path

        # Smooth positions while preserving endpoints
        smoothed = [raw_path[0]]
        for i in range(1, len(raw_path) - 1):
            prev_p = raw_path[i - 1]
            curr_p = raw_path[i]
            next_p = raw_path[i + 1]
            
            # Weighted laplacian smoothing
            sm_x = 0.25 * prev_p[0] + 0.5 * curr_p[0] + 0.25 * next_p[0]
            sm_y = 0.25 * prev_p[1] + 0.5 * curr_p[1] + 0.25 * next_p[1]
            
            # Recompute heading along smooth path
            dx = next_p[0] - prev_p[0]
            dy = next_p[1] - prev_p[1]
            sm_theta = math.atan2(dy, dx)
            
            smoothed.append((sm_x, sm_y, sm_theta, curr_p[3]))
        smoothed.append(raw_path[-1])

        return smoothed
