/**
 * Industrial Mission Controller & 3D Simulation Orchestrator.
 * Fully interactive 3rd-person bird's-eye tracking with dynamic user zoom & viewing angle adjustments.
 */

window.addEventListener('DOMContentLoaded', () => {
    // 1. Setup Three.js Canvas
    const container = document.getElementById('canvas-container');
    const width = container.clientWidth;
    const height = container.clientHeight;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x101318);
    scene.fog = new THREE.FogExp2(0x101318, 0.012);

    // Camera Configuration
    const camera = new THREE.PerspectiveCamera(48, width / height, 0.2, 200);
    camera.position.set(-8, 9, -5);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    // OrbitControls for Full User Interaction (Mouse Drag to Orbit, Wheel to Zoom)
    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 2.0;   // Allow very close inspection of cylinders & bucket
    controls.maxDistance = 50.0;  // Allow wide overview of all tunnel branches
    controls.maxPolarAngle = Math.PI / 2.05; // Prevent camera clipping below floor

    // 2. Instantiate Subsystems
    const env = new MineEnvironment(scene);
    const vehicle = new Articulated3DVehicle(scene);
    const lidar = new LidarSensorSimulator(scene, 48, 9.0);
    const navEngine = new ArticulatedNavigationEngine(scene, vehicle, env);
    const mappingHUD = new TacticalMappingHUD('tactical-mapping-canvas');
    const mindMapHUD = new MindMapHUD('mind-map-canvas');
    const hwMonitor = new RealTimeHardwareMonitor();

    navEngine.resetMission();

    // Initialize camera position relative to vehicle start
    const startPos = vehicle.getFrontAxleWorldPosition();
    controls.target.set(startPos.x, 0.5, startPos.z);
    camera.position.set(startPos.x - 6.5, 7.8, startPos.z - 5.5);
    controls.update();

    // 3. UI Elements
    const cycleTimeVal = document.getElementById('cycle-time-val');
    const circuitCountVal = document.getElementById('circuit-count-val');
    const speedVal = document.getElementById('speed-val');
    const gearVal = document.getElementById('gear-val');
    const missionPhaseVal = document.getElementById('mission-phase-val');
    const coalScanVal = document.getElementById('coal-scan-val');
    const gammaVal = document.getElementById('gamma-val');
    const boxClearanceVal = document.getElementById('box-clearance-val');
    const boxStatusVal = document.getElementById('box-status-val');
    const crossTrackVal = document.getElementById('crosstrack-val');
    const memNodesVal = document.getElementById('mem-nodes-val');
    const memExploredVal = document.getElementById('mem-explored-val');
    const memShortestVal = document.getElementById('mem-shortest-val');
    const playPauseBtn = document.getElementById('btn-play-pause');
    const restartBtn = document.getElementById('btn-restart');
    const stopBtn = document.getElementById('btn-stop') || document.getElementById('btn-estop');

    // Camera View & Zoom Controls
    const btnZoomIn = document.getElementById('btn-zoom-in');
    const btnZoomOut = document.getElementById('btn-zoom-out');
    const zoomIndicator = document.getElementById('zoom-indicator');
    const btnCamBird = document.getElementById('cam-preset-bird');
    const btnCamTop = document.getElementById('cam-preset-top');
    const btnCamClose = document.getElementById('cam-preset-close');
    const btnCamChase = document.getElementById('cam-preset-chase');

    let isRunning = true;

    playPauseBtn.addEventListener('click', () => {
        isRunning = !isRunning;
        playPauseBtn.textContent = isRunning ? '⏸ Pause' : '▶ Resume';
        playPauseBtn.classList.toggle('active', isRunning);
    });

    restartBtn.addEventListener('click', () => {
        navEngine.resetMission();
        isRunning = true;
        playPauseBtn.textContent = '⏸ Pause';
        playPauseBtn.classList.remove('active');
        stopBtn.classList.remove('stopped', 'estop-triggered');
        stopBtn.textContent = '⏹ Stop';
    });

    stopBtn.addEventListener('click', () => {
        if (navEngine.mode === 'STOP') {
            navEngine.mode = 'AUTONOMOUS';
            stopBtn.classList.remove('stopped', 'estop-triggered');
            stopBtn.textContent = '⏹ Stop';
        } else {
            navEngine.mode = 'STOP';
            stopBtn.classList.add('stopped');
            stopBtn.textContent = '▶ Resume';
        }
    });

    // Zoom Buttons
    if (btnZoomIn) {
        btnZoomIn.addEventListener('click', () => {
            const dir = new THREE.Vector3().subVectors(controls.target, camera.position).normalize();
            camera.position.addScaledVector(dir, 2.5);
            controls.update();
        });
    }

    if (btnZoomOut) {
        btnZoomOut.addEventListener('click', () => {
            const dir = new THREE.Vector3().subVectors(camera.position, controls.target).normalize();
            camera.position.addScaledVector(dir, 2.5);
            controls.update();
        });
    }

    // Camera Angle Presets
    function setCameraPreset(offsetDist, height, azimuthRelative = Math.PI) {
        const fp = vehicle.getFrontAxleWorldPosition();
        const heading = navEngine.state.thetaF;
        controls.target.set(fp.x, 0.5, fp.z);
        const theta = heading + azimuthRelative;
        camera.position.set(
            fp.x + Math.cos(theta) * offsetDist,
            height,
            fp.z + Math.sin(theta) * offsetDist
        );
        controls.update();
    }

    if (btnCamBird) {
        btnCamBird.addEventListener('click', () => {
            document.querySelectorAll('.cam-preset-btn').forEach(b => b.classList.remove('active'));
            btnCamBird.classList.add('active');
            setCameraPreset(6.5, 7.8, Math.PI); // Elevated 58 deg isometric bird's-eye
        });
    }

    if (btnCamTop) {
        btnCamTop.addEventListener('click', () => {
            document.querySelectorAll('.cam-preset-btn').forEach(b => b.classList.remove('active'));
            btnCamTop.classList.add('active');
            setCameraPreset(0.5, 22.0, 0); // 90 deg directly overhead map
        });
    }

    if (btnCamClose) {
        btnCamClose.addEventListener('click', () => {
            document.querySelectorAll('.cam-preset-btn').forEach(b => b.classList.remove('active'));
            btnCamClose.classList.add('active');
            setCameraPreset(3.2, 2.0, Math.PI * 0.8); // Close inspection of cylinders and bucket
        });
    }

    if (btnCamChase) {
        btnCamChase.addEventListener('click', () => {
            document.querySelectorAll('.cam-preset-btn').forEach(b => b.classList.remove('active'));
            btnCamChase.classList.add('active');
            setCameraPreset(4.8, 2.2, Math.PI); // Direct low rear chase camera
        });
    }

    // 4. Tab Navigation
    const tabSimBtn = document.getElementById('tab-sim-btn');
    const tabHwBtn = document.getElementById('tab-hw-btn');
    const simView = document.getElementById('simulation-view');
    const hwView = document.getElementById('hardware-view');

    tabSimBtn.addEventListener('click', () => {
        tabSimBtn.classList.add('active');
        tabHwBtn.classList.remove('active');
        simView.style.display = 'block';
        hwView.style.display = 'none';
    });

    tabHwBtn.addEventListener('click', () => {
        tabHwBtn.classList.add('active');
        tabSimBtn.classList.remove('active');
        simView.style.display = 'none';
        hwView.style.display = 'block';
    });

    // 5. Main Execution Clock
    const clock = new THREE.Clock();

    function animate() {
        requestAnimationFrame(animate);
        const dt = Math.min(clock.getDelta(), 0.05);

        let telem = {};
        if (isRunning) {
            telem = navEngine.update(dt);
        }

        // Update LiDAR Scanner
        const lidarWorldPos = vehicle.getLidarWorldPosition();
        lidar.update(lidarWorldPos, navEngine.state.thetaF, env.collidableObjects);

        // 6. Camera: Smooth Tracking while Preserving User Orbit & Zoom
        const frontPos = vehicle.getFrontAxleWorldPosition();
        const prevTarget = controls.target.clone();
        
        // Smoothly track target towards vehicle front center
        controls.target.lerp(new THREE.Vector3(frontPos.x, 0.5, frontPos.z), 0.12);
        
        // Translate camera by the exact same motion delta:
        // This ensures the user's manual zoom level and orbit viewing angle are NEVER fought or overridden!
        const targetDelta = new THREE.Vector3().subVectors(controls.target, prevTarget);
        camera.position.add(targetDelta);
        controls.update();

        // Update Zoom Indicator readout
        if (zoomIndicator) {
            const currentDist = camera.position.distanceTo(controls.target);
            zoomIndicator.textContent = `DIST: ${currentDist.toFixed(1)}m`;
        }

        // 7. Render Tactical HUDs (Radar & SLAM Mind Map)
        const activeTrajectory = (navEngine.stage === 'REV_HAUL_CHUTE' && navEngine.shortestReturnPath && navEngine.shortestReturnPath.length > 0)
            ? navEngine.shortestReturnPath
            : (navEngine.localPlannedHorizon || []);
        mappingHUD.render(vehicle, lidar.hitPoints, activeTrajectory, telem);
        mindMapHUD.render(navEngine, navEngine.state);

        // 8. Stream Real-Time Data to Tab 2 Hardware & Code Dataflow Monitor
        hwMonitor.update(telem);

        // 9. Update Simulation HUD
        if (telem.speed !== undefined) {
            speedVal.textContent = `${telem.speed.toFixed(2)} m/s`;
            if (gearVal) {
                gearVal.textContent = telem.gear || "FORWARD (1ST)";
                gearVal.style.color = telem.gear && telem.gear.includes("REVERSE") ? "#f59e0b" : "#38bdf8";
            }
            if (missionPhaseVal) {
                missionPhaseVal.textContent = telem.decisionLog || telem.missionPhase || "EXPLORING_HEADINGS";
            }
            if (coalScanVal) {
                if (telem.coalDetected) {
                    coalScanVal.textContent = `BITUMINOUS SEAM (${telem.coalConfidence}% MATCH)`;
                    coalScanVal.style.color = "#10b981";
                } else {
                    coalScanVal.textContent = `HOST ROCK (ALBEDO: ${telem.coalAlbedo.toFixed(2)})`;
                    coalScanVal.style.color = "#94a3b8";
                }
            }
            gammaVal.textContent = `${telem.gammaDeg.toFixed(1)}°`;
            crossTrackVal.textContent = `${Math.abs(telem.crossTrackError).toFixed(3)} m`;
            
            if (cycleTimeVal) cycleTimeVal.textContent = telem.timeFormatted;
            if (circuitCountVal) circuitCountVal.textContent = `CYCLE #${telem.cycleCount} (${telem.missionPhase})`;

            // Real-Time LiDAR Dynamic Clearance to Narrow Drift Ribs
            const realClearance = Math.max(0.01, (lidar.nearestDistance || 1.0) - (vehicle.config.bodyWidth / 2));
            boxClearanceVal.textContent = isFinite(realClearance) ? `${realClearance.toFixed(2)} m` : '> 1.0 m';
            
            if (realClearance < 0.20) {
                boxStatusVal.textContent = "TIGHT DRIFT (< 0.2m)";
                boxStatusVal.className = "status-pill warning";
            } else {
                boxStatusVal.textContent = "NARROW DRIFT NOMINAL";
                boxStatusVal.className = "status-pill safe";
            }

            // Memory SLAM Graph Readouts
            if (memNodesVal) {
                memNodesVal.textContent = telem.shortestPathFound 
                    ? `${telem.memNodesCount} NODES (${telem.memPrunedCount || 4} PRUNED)`
                    : `${telem.memNodesCount || 10} NODES LOGGED`;
                memNodesVal.style.color = telem.shortestPathFound ? "#10b981" : "#06b6d4";
            }
            if (memExploredVal) {
                memExploredVal.textContent = `${(telem.memExploredDist || 0).toFixed(1)} m`;
            }
            if (memShortestVal) {
                if (telem.shortestPathFound) {
                    memShortestVal.textContent = `${(telem.memShortestDist || 0).toFixed(1)} m (SAVED ${(telem.memDistanceSaved || 0).toFixed(1)}m)`;
                    memShortestVal.style.color = "#10b981";
                } else {
                    memShortestVal.textContent = "EXPLORING HEADINGS...";
                    memShortestVal.style.color = "#94a3b8";
                }
            }
        }

        renderer.render(scene, camera);
    }

    animate();

    window.addEventListener('resize', () => {
        const w = container.clientWidth;
        const h = container.clientHeight;
        camera.aspect = w / h;
        camera.updateProjectionMatrix();
        renderer.setSize(w, h);
    });
});
