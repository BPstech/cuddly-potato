# Autonomous Underground Mining Tool Control System

An industrial-grade, mathematically verified, and model-agnostic automation system designed for underground mining equipment (Load-Haul-Dump loaders, drill jumbos, and haul trucks).

Engineered to eliminate reliance on generic models, featuring an active **Oriented Bounding Box (OBB)** safety margin hull, an S-shaped haulage drift with realistic extruded rock intrusions, real-time monochromatic tactical occupancy mapping, and a production **SAE J1939 CAN-bus driver** for physical machine deployment.

---

## 🚀 Quick Start: 1-Click Launch

Double-click **`run.bat`** (or `run_simulation.bat`) in the root folder, or run:
```cmd
run.bat
```
This automatically verifies the kinematics algorithms and launches `http://localhost:8080/index.html` in your default browser.

### Key Industrial Features:
- **3rd-Person Bird's-Eye View:** Elevated $58^\circ$ tracking perspective showing the vehicle, full drift corridor clearance, and upcoming S-curve turns.
- **Active Oriented Bounding Box (OBB):** Dynamic wireframe safety envelope surrounding the articulated machine. Actively monitors clearance against extruded rock faces, highlighting in warning amber and repelling the vehicle to guarantee zero collision.
- **Realistic Underground S-Curve Drift:**
  - True underground S-curve haulage drift (~38 meters long).
  - Extruded sidewall rock outcroppings, rib slough / burst protrusions, and floor muck debris.
  - Exactly calibrated 12–14 second haulage traversal cycle with progress bar and replay control.
- **Monochromatic Tactical Mapping HUD:**
  - High-contrast monochromatic radar/occupancy grid popup showing real-time 3D LiDAR hit points, vehicle bounding box reticle, range rings (2m, 4m, 6m), and projected clearance corridor spline.
- **Industrial Dual-Tab Interface:**
  - **Tab 1: Tactical 3D Simulation:** Real-time visual autonomy, telemetry HUD, and cycle controls.
  - **Tab 2: Industrial Hardware & PLC Blueprint:** Full production architecture, wiring schematics, Jetson Orin Nano pinouts, CAN bus J1939 protocol tables, and hydraulic proportional valve integration.

---

## 🛠️ Production Machine Hardware Implementation (NVIDIA Jetson)

The system includes a fully functional, production-ready CAN-bus hardware driver:

| Script / Module | Description |
| :--- | :--- |
| `python_engine/lhd_production_can_bridge.py` | Direct SocketCAN / SAE J1939 driver communicating with IFM/Parker Safety PLCs via CAN ID `0x18FF50E1` and `0x18FEF200` |
| `python_engine/kinematics.py` | Non-linear articulated state-space equations with 4th-order Runge-Kutta (RK4) integration |
| `python_engine/planner.py` | Kinematic Hybrid A* with Voronoi tunnel corridor clearance heuristic |
| `python_engine/controller.py` | Receding-Horizon MPC with dynamic artificial potential field obstacle repulsion |
| `python_engine/test_benchmark.py` | Automated verification benchmark suite testing all mathematical constraints |

### Run Verification & CAN Driver Tests:
```powershell
# Run algorithmic test benchmarks
python python_engine\test_benchmark.py

# Test SAE J1939 CAN-bus hardware bridge
python python_engine\lhd_production_can_bridge.py
```

---

## 📚 Technical Documentation
- [ALGORITHM_ARCHITECTURE.md](docs/ALGORITHM_ARCHITECTURE.md): Mathematical derivation, OBB safety formulation, and J1939 CAN frame formats.
- [MODEL_INTEGRATION_GUIDE.md](docs/MODEL_INTEGRATION_GUIDE.md): Technical guide for mounting custom CAD models and configuring dimensional parameters.
