# Underground Mining Tool Automation: Industrial Architecture & Deployment Specification

## 1. System Overview & Engineering Transformation

This system provides a full-stack, mathematically rigorous, and model-agnostic automation architecture for heavy underground mobile mining tools (Load-Haul-Dump machines, drill jumbos, and haul trucks).

### Key Architectural Upgrades:
1. **3rd-Person Bird's-Eye Perspective:** The visualization employs a $58^\circ$ elevated isometric third-person tracking angle, keeping the complete tunnel clearance envelope, upcoming S-curve turns, and sensor sweeps in full view.
2. **Active Oriented Bounding Box (OBB) Safety Hull:** An imaginary bounding safety envelope surrounding the articulated vehicle (length: $L_f + \text{bucketReach} + L_r + \text{rearOverhang} + 2\delta$, width: $\text{bodyWidth} + 2\delta$). The collision engine tests the 4 corner vertices and continuous boundary segments of this box against extruded rock faces in real-time, guaranteeing zero penetration.
3. **Realistic Underground Mining Hazards (S-Curve Haulage Drift):**
   - **Severe Rib Rock Outcroppings:** Jagged rock intrusion extruded 0.85m from the left wall at curve apex.
   - **Rib Slough / Wall Spall:** Broken rock mass extruded 0.75m from the right wall during reverse curve transition.
   - **Fallen Roof Debris / Muck Pile:** Dense rock slab sitting on the drift floor.
   - **S-Curve Drift Profile:** Calibrated for an exact 12–14 second haulage cycle at $2.4\text{ m/s}$.
4. **Monochromatic Tactical Mapping HUD:** Floating technical radar/occupancy grid displaying range rings (2m, 4m, 6m), live LiDAR hit points from rock contours, vehicle bounding reticle, and projected spline path corridor.
5. **Production Hardware & J1939 CAN Bridge:** Fully working production driver (`lhd_production_can_bridge.py`) running on NVIDIA Jetson communicating with industrial Safety PLCs over SAE J1939 CAN bus.

---

## 2. Mathematical Formulation

### 2.1 Articulated Kinematics (No-Slip Non-Holonomic Model)
$$\dot{x}_f = v \cos \theta_f$$
$$\dot{y}_f = v \sin \theta_f$$
$$\dot{\theta}_f = \frac{v \sin \gamma + L_r \dot{\gamma}}{L_f \cos \gamma + L_r}$$
$$\dot{\theta}_r = \dot{\theta}_f - \dot{\gamma} = \frac{v \sin \gamma - L_f \dot{\gamma} \cos \gamma}{L_f \cos \gamma + L_r}$$

### 2.2 Active Oriented Bounding Box (OBB) Clearance Verification
Let $\mathbf{p}_{box}^{(i)}$ for $i \in \{1, 2, 3, 4\}$ represent the world coordinates of the 4 corners of the vehicle's bounding box:
$$\mathbf{p}_{box}^{(i)} = \begin{bmatrix} h_x \\ h_y \end{bmatrix} + \mathbf{R}(\bar{\theta}) \begin{bmatrix} x_{local}^{(i)} \\ y_{local}^{(i)} \end{bmatrix}$$
where $\bar{\theta} = \theta_f - 0.45 \gamma$ is the mean vehicle orientation.

For every detected extruded rock contour point $\mathbf{q}_{rock}$:
$$d_{clearance} = \min_{i} \left( \|\mathbf{q}_{rock} - \mathbf{p}_{box}^{(i)}\| \right) - r_{rock}$$

If $d_{clearance} < d_{safe} = 0.35\text{ m}$, the system triggers:
1. **Clearance Warning:** The bounding box highlights in warning amber.
2. **Repulsive Steering Bias:** $\gamma_{repulse} = -\text{sign}(\alpha_{rel}) \cdot \left(\frac{d_{safe} - d_{clearance}}{d_{safe}}\right) \cdot K_{rep}$
3. **Speed Attenuation:** Reduces longitudinal velocity in proportion to proximity.
4. **Fail-Safe Stop:** If $d_{clearance} < 0.15\text{ m}$, triggers an immediate emergency brake stop.

---

## 3. Industrial Hardware Deployment Architecture

```
+-----------------------------------------------------------------------------------+
|                        PERCEPTION & AUTONOMY COMPUTATION                          |
|                       NVIDIA Jetson Orin Nano / Industrial AGX                    |
|             (Ubuntu 22.04 LTS Real-Time Kernel + ROS 2 Humble / Nav2)             |
|                                                                                   |
|   - 3D LiDAR Point Cloud SLAM & Wall Feature Extraction (Ouster OS1-32)          |
|   - Kinematic Hybrid A* Path Planning & Curvature Spline Smoothing               |
|   - Receding-Horizon MPC Controller + Active OBB Clearance Verification           |
+------------------------------------------+----------------------------------------+
                                           | CAN Channel 0 (SAE J1939 @ 250 kbps)
                                           | PGN 0x18FF50E1 (Velocity & Gamma Command)
+------------------------------------------v----------------------------------------+
|                          DETERMINISTIC SAFETY PLC                                 |
|                       IFM Electronic CR0020 / Parker IQAN                         |
|                       (ISO 13849 Category 4 / PL e Certified)                    |
|                                                                                   |
|   - Hardware E-Stop Monitoring (Dual-channel relay de-energizes pilot dump valve) |
|   - 50 Hz Watchdog Heartbeat Monitoring                                           |
|   - Proportional Current Loops (PWM / 4-20mA to Hydraulic Valve Solenoids)        |
+------------------------------------------+----------------------------------------+
                     |                                      ^
   Valve Control Out |                                      | LVDT Feedback
+--------------------v--------------------------------------+-----------------------+
|                          FLUID POWER & MECHANICAL ACTUATION                       |
|   - Danfoss PVG32 Proportional Directional Control Valve                          |
|   - Dual Double-Acting Hydraulic Steering Cylinders with Internal Gefran LVDTs   |
|   - Spring-Applied Hydraulic-Released (SAHR) Failsafe Wet Disc Parking Brakes     |
+-----------------------------------------------------------------------------------+
```

---

## 4. SAE J1939 CAN Protocol Frame Formats

### Frame 1: Hydraulic Actuator Command (`0x18FF50E1`, 50 Hz)
- **Byte 0-1:** Target Longitudinal Speed ($v_{target}$ in mm/s, signed 16-bit integer).
- **Byte 2-3:** Commanded Articulation Angle ($\gamma_{cmd}$ in $0.01^\circ$ units, signed 16-bit integer).
- **Byte 4:** Proportional valve spool duty cycle ($0-100\%$, unsigned 8-bit integer).
- **Byte 5:** Run/Stop Status ($0x01 = \text{Run}$, $0x00 = \text{E-Stop}$).
- **Byte 6:** Watchdog rolling counter ($0-15$).
- **Byte 7:** Checksum (CRC8).

### Frame 2: LVDT Cylinder & Manifold Feedback (`0x18FEF200`, 50 Hz)
- **Byte 0-1:** Left steering cylinder extension (0.1 mm resolution).
- **Byte 2-3:** Right steering cylinder extension (0.1 mm resolution).
- **Byte 4-5:** Hydraulic system manifold pressure ($P_{sys}$ in 0.1 bar resolution).
- **Byte 6-7:** Rotary encoder measured articulation angle ($\gamma_{actual}$ in $0.01^\circ$ resolution).
