# 3D Model Integration Guide: Underground Mining Tools

This automation engine is designed to be **completely model-agnostic**. You can use it with **any** underground vehicle:
- Load-Haul-Dump (LHD) loaders (lab-scale or 14-tonne production)
- Underground Drill Jumbos & Bolters
- Articulated Underground Haul Trucks
- Scalers and Shotcrete Sprayers

---

## 1. Supported 3D Formats
1. **GLTF / GLB (Recommended):** Modern, compact, includes hierarchy, textures, materials, and animations. Supported natively in our Web 3D simulation, Unity, Unreal Engine, and Three.js.
2. **OBJ + MTL:** Standard polygon mesh with material maps.
3. **URDF / SDF:** For ROS 2, Gazebo, PyBullet, and NVIDIA Isaac Sim.

---

## 2. Preparing CAD Models in SolidWorks / Fusion 360 / Blender

To achieve realistic articulation (the front and rear bodies bending at the hydraulic pivot pin):
1. **Coordinate System Alignment:**
   - Place the **Central Articulation Hitch Pin** at the model's local coordinate origin: $(0, 0, 0)$.
   - Vehicle forward travel direction should align with the $+X$ axis.
   - Vehicle upward vertical direction should align with the $+Y$ axis.
   - Lateral width should align with the $Z$ axis.
2. **Body Hierarchy (Two Main Groups):**
   - **`front_frame`**: Front chassis, front axle, front wheels, operator cabin, roll cage, boom arms, and bucket.
   - **`rear_frame`**: Rear chassis, rear axle, rear wheels, diesel/electric powerpack, hydraulic oil tank, and radiator.
3. **Exporting as GLTF/GLB:**
   - In Blender: `File -> Export -> glTF 2.0 (.glb)`.
   - Ensure `Apply Modifiers` is checked and `Y Up` is selected.

---

## 3. Configuring Dimensions (`vehicle_config.json`)

To calibrate the algorithm to your custom 3D model, create or edit a config file:

```json
{
  "name": "Custom Underground Machine",
  "Lf": 0.55,
  "Lr": 0.55,
  "trackWidth": 0.65,
  "bodyWidth": 0.70,
  "wheelRadius": 0.22,
  "wheelWidth": 0.16,
  "bucketReach": 0.45,
  "rearOverhang": 0.35,
  "gammaMaxDeg": 40.0,
  "gammaDotMaxDeg": 25.0,
  "maxSpeed": 1.8,
  "minTurningRadius": 1.31,
  "cylinderLeverArm": 0.22
}
```

### Parameter Reference:
- **`Lf`**: Distance from front axle to articulation hitch pin (meters).
- **`Lr`**: Distance from rear axle to articulation hitch pin (meters).
- **`trackWidth`**: Center-to-center distance between left and right wheels (meters).
- **`bodyWidth`**: Widest point across the vehicle chassis or bucket (meters).
- **`gammaMaxDeg`**: Maximum articulation angle in degrees (usually $35^\circ$ to $42^\circ$).

---

## 4. Testing Your 3D Model in the Interactive Simulator

1. Launch the local simulation server:
   ```powershell
   python web_3d_simulation\start_simulation.py
   ```
2. In the top-right control panel:
   - Click **"Import Custom 3D Model (.GLB / .GLTF)"**.
   - Select your `.glb` file.
3. The simulator immediately mounts your custom model onto the kinematic articulation rig:
   - Wheels rotate based on vehicle velocity.
   - Front and rear frames articulate realistically around the hitch pin.
   - 3D LiDAR beams project from the cabin roof.
   - Real-time path planning and dynamic obstacle avoidance run continuously!

---

## 5. Integrating with ROS 2 / Nav2 / Isaac Sim

If deploying to ROS 2 on an embedded computer (e.g. NVIDIA Jetson Orin Nano):
- Use `python_engine/kinematics.py` as your custom Kinematic Controller Plugin in Nav2 (`nav2_core::Controller`).
- Subscribe to `/scan` (LiDAR) and `/odom` (wheel encoders + IMU).
- Publish geometry_msgs/Twist to your hydraulic valve driver node (`linear.x` for traction, `angular.z` for $\dot{\gamma}$).
