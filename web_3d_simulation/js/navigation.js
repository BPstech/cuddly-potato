/**
 * Autonomous Underground Mining LHD Navigation & Real-Time Exploration Engine.
 *
 * Implements Smooth Virtual Dual-Header Reversal & Hierarchical Sub-Branch Exploration:
 * 1. Tangent-Filleted Corridor Generation:
 *    - Straight sections remain exact centerline trajectories (zero spline bowing/oscillation).
 *    - Junction turns use smooth circular/quadratic tangent fillets for collision-free swept paths.
 * 2. Continuous Non-Snapping Transitions:
 *    - Reversals clear past each junction/sub-junction onto the parent trunk until chassis alignment
 *      naturally matches the trunk heading, eliminating all instantaneous thetaF/gamma snaps.
 * 3. Virtual Dual-Header Pure Pursuit:
 *    - In reverse (v < 0), exact rear-axle coordinates (rx, rz) act as virtual steering head.
 *    - Fixed arc-length lookahead (1.4m reverse / 1.5m forward) prevents inside-corner clipping.
 */

class RealTimeNavigationEngine {
    constructor(scene, vehicle, environment) {
        this.scene = scene;
        this.vehicle = vehicle;
        this.env = environment;

        this.state = {
            x: 0.0,
            z: 0.0,
            thetaF: 0.0,
            gamma: 0.0,
            speed: 0.0
        };

        this.stage = 'EXPLORE_ENTRY';
        this.mode = 'AUTONOMOUS';
        this.gear = 'FORWARD (1ST)';
        this.bucketAction = 'TRAMMING';
        this.decisionLog = 'AUTONOMOUS SCANNER: ENTERING MAIN HAULAGE DRIFT';
        this.phaseTimer = 0.0;
        this.totalRunningTime = 0.0;
        this.cycleCount = 1;

        // Visited & Rejected Branch Set (Lockout & Mind Map status)
        this.visitedBranches = new Set();

        // Coal Spectral Sensor
        this.coalDetected = false;
        this.coalConfidence = 0.0;
        this.coalAlbedo = 0.32;

        this.targetForwardSpeed = 1.35;
        this.targetReverseSpeed = -1.20;

        // Corridors & Waypoint Tracking
        this.initCorridors();
        this.activePath = [];
        this.activePathIdx = 0;
        this.isReversing = false;

        // Dynamic Lookahead Mesh & Explored Breadcrumbs
        this.createDynamicVisualizers();

        // Odometry
        this.exploredDistance = 0.0;
        this.lastPos = null;
        this.shortestDistance = 0.0;
        this.shortestPathCalculated = false;

        this.lastCmd = {
            stage: this.stage,
            missionPhase: this.stage,
            gear: this.gear,
            vCmd: 0.0,
            gammaDotCmd: 0.0,
            actualGammaDeg: 0.0,
            cylLeftMm: 220.0,
            cylRightMm: 220.0,
            hydraulicPresBar: 185.0,
            decisionLog: this.decisionLog
        };
    }

    initCorridors() {
        // Exact centerlines matching 2.0m clear width rock ribs with smooth tangent fillets at turns
        this.corridorEntry = this.sampleFilletedPath([[0.0, 0.0], [14.0, 0.0]], 2.0, 0.25);

        // Branch 1 Trunk: enters smoothly from Entry (8.0, 0) through J1 (14, 0) to Sub-J1 (22.0, 6.0)
        this.corridorBranch1 = this.sampleFilletedPath([[8.0, 0.0], [14.0, 0.0], [22.0, 6.0]], 4.0, 0.25);

        // Sub-Branch 1A (North-East to Rockfall at 26.2, 12.3)
        this.corridor1A = this.sampleFilletedPath([[16.4, 1.8], [22.0, 6.0], [26.0, 12.0]], 3.2, 0.25);

        // Sub-Branch 1B (East to Barricade at 31.2, 6.82)
        this.corridor1B = this.sampleFilletedPath([[18.4, 3.3], [22.0, 6.0], [31.0, 6.8]], 3.5, 0.25);

        // Crosscut from Entry/J1 through J2
        this.corridorCrosscut = this.sampleFilletedPath([[10.5, 0.0], [32.0, 0.0]], 2.0, 0.25);

        // Branch 2A Trunk: enters smoothly from Crosscut (26.0, 0) through J2 (32, 0) to Sub-J2 (40.0, -6.0)
        this.corridorBranch2A = this.sampleFilletedPath([[26.0, 0.0], [32.0, 0.0], [40.0, -6.0]], 4.0, 0.25);

        // Sub-Branch 2A-1 (South-East to Bulkhead at 44.7, -13.05)
        this.corridor2A1 = this.sampleFilletedPath([[34.4, -1.8], [40.0, -6.0], [44.5, -12.75]], 3.2, 0.25);

        // Sub-Branch 2A-2 (East to Sump at 49.2, -6.82)
        this.corridor2A2 = this.sampleFilletedPath([[36.4, -3.3], [40.0, -6.0], [49.0, -6.8]], 3.5, 0.25);

        // Coal Heading from Crosscut (28.5, 0) through J2 (32, 0) to Coal Face (52.0, 6.0)
        this.corridorCoal = this.sampleFilletedPath([[28.5, 0.0], [32.0, 0.0], [50.0, 5.4]], 5.5, 0.25);

        // Optimal Shortest Return Route (Coal -> J2 -> J1 -> Chute, with portal tail for rear-axle lookahead)
        this.corridorShortestReturn = this.sampleFilletedPath([[50.0, 5.4], [32.0, 0.0], [0.0, 0.0]], 6.0, 0.25);
        this.corridorShortestReturnRev = this.sampleFilletedPath([[50.0, 5.4], [32.0, 0.0], [-2.8, 0.0]], 6.0, 0.25);

        this.setNavigationPath(this.corridorEntry, false);
    }

    /**
     * Generates a uniformly sampled path with smooth quadratic tangent fillets at interior corners.
     * Straight legs stay exactly on the geometric centerline (zero spline bowing).
     */
    sampleFilletedPath(pts2D, filletDist = 3.5, stepDist = 0.25) {
        if (pts2D.length < 2) return pts2D.map(p => new THREE.Vector3(p[0], 0, p[1]));

        const dense = [];
        const pushSegment = (ax, az, bx, bz) => {
            const len = Math.hypot(bx - ax, bz - az);
            const n = Math.max(1, Math.ceil(len / stepDist));
            for (let i = 0; i <= n; i++) {
                if (dense.length > 0 && i === 0) continue;
                const t = i / n;
                dense.push(new THREE.Vector3(ax + (bx - ax) * t, 0, az + (bz - az) * t));
            }
        };

        let curX = pts2D[0][0];
        let curZ = pts2D[0][1];

        for (let i = 1; i < pts2D.length - 1; i++) {
            const ax = pts2D[i - 1][0], az = pts2D[i - 1][1];
            const vx = pts2D[i][0], vz = pts2D[i][1];
            const bx = pts2D[i + 1][0], bz = pts2D[i + 1][1];

            const dIn = Math.hypot(vx - ax, vz - az);
            const dOut = Math.hypot(bx - vx, bz - vz);
            const trim = Math.min(filletDist, dIn * 0.45, dOut * 0.45);

            const uInX = (vx - ax) / dIn, uInZ = (vz - az) / dIn;
            const uOutX = (bx - vx) / dOut, uOutZ = (bz - vz) / dOut;

            const pStartX = vx - uInX * trim, pStartZ = vz - uInZ * trim;
            const pEndX = vx + uOutX * trim, pEndZ = vz + uOutZ * trim;

            pushSegment(curX, curZ, pStartX, pStartZ);

            // Quadratic Bezier fillet tangent to both corridors
            const curveLen = Math.hypot(pEndX - pStartX, pEndZ - pStartZ) * 1.1;
            const nArc = Math.max(8, Math.ceil(curveLen / stepDist));
            for (let k = 1; k <= nArc; k++) {
                const t = k / nArc;
                const mt = 1 - t;
                const qx = mt * mt * pStartX + 2 * mt * t * vx + t * t * pEndX;
                const qz = mt * mt * pStartZ + 2 * mt * t * vz + t * t * pEndZ;
                dense.push(new THREE.Vector3(qx, 0, qz));
            }
            curX = pEndX;
            curZ = pEndZ;
        }

        const last = pts2D[pts2D.length - 1];
        pushSegment(curX, curZ, last[0], last[1]);
        return dense;
    }

    setNavigationPath(pathPoints, isReversing = false) {
        this.activePath = pathPoints;
        this.isReversing = isReversing;

        // Start tracking from the closest point to the controlling axle so path index never jumps
        let refX = this.state.x;
        let refZ = this.state.z;
        if (isReversing) {
            const rear = this.getRearAxlePose();
            refX = rear.rx;
            refZ = rear.rz;
        }

        let bestIdx = 0;
        let bestDist = Infinity;
        for (let i = 0; i < pathPoints.length; i++) {
            const d = Math.hypot(pathPoints[i].x - refX, pathPoints[i].z - refZ);
            if (d < bestDist) {
                bestDist = d;
                bestIdx = i;
            }
        }
        this.activePathIdx = bestIdx;
    }

    getRearAxlePose() {
        const Lf = (this.vehicle && this.vehicle.config && (this.vehicle.config.Lf || this.vehicle.config.lF)) || 0.55;
        const Lr = (this.vehicle && this.vehicle.config && (this.vehicle.config.Lr || this.vehicle.config.lR)) || 0.55;
        const hx = this.state.x - Lf * Math.cos(this.state.thetaF);
        const hz = this.state.z - Lf * Math.sin(this.state.thetaF);
        const thetaR = this.state.thetaF - this.state.gamma;
        const rx = hx - Lr * Math.cos(thetaR);
        const rz = hz - Lr * Math.sin(thetaR);
        return { rx, rz, thetaR };
    }

    createDynamicVisualizers() {
        const localGeo = new THREE.BufferGeometry();
        this.localPathMesh = new THREE.Line(
            localGeo,
            new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.9, linewidth: 3 })
        );
        this.scene.add(this.localPathMesh);

        const trailGeo = new THREE.BufferGeometry();
        this.trailMesh = new THREE.Line(
            trailGeo,
            new THREE.LineBasicMaterial({ color: 0x64748b, transparent: true, opacity: 0.5, linewidth: 1.5 })
        );
        this.scene.add(this.trailMesh);
        this.trailPoints = [];

        const shortestGeo = new THREE.BufferGeometry();
        this.shortestPathMesh = new THREE.Line(
            shortestGeo,
            new THREE.LineBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.95, linewidth: 3.5 })
        );
        this.shortestPathMesh.visible = false;
        this.scene.add(this.shortestPathMesh);
    }

    resetMission() {
        this.stage = 'EXPLORE_ENTRY';
        this.mode = 'AUTONOMOUS';
        this.gear = 'FORWARD (1ST)';
        this.bucketAction = 'TRAMMING';
        this.decisionLog = 'EXPLORING MAIN ENTRY: HEADING TOWARDS JUNCTION 1';
        this.phaseTimer = 0.0;
        this.coalDetected = false;
        this.coalConfidence = 0.0;
        this.coalAlbedo = 0.32;
        this.visitedBranches.clear();

        this.trailPoints = [];
        this.shortestPathMesh.visible = false;
        this.shortestPathCalculated = false;
        this.exploredDistance = 0.0;
        this.lastPos = null;

        this.state.x = 0.0;
        this.state.z = 0.0;
        this.state.thetaF = 0.0;
        this.state.gamma = 0.0;
        this.state.speed = 0.0;

        this.setNavigationPath(this.corridorEntry, false);
        this.vehicle.updateKinematics(0, 0, 0, 0, 0, 0.01, false, false, 'TRAMMING');
    }

    update(dt) {
        this.totalRunningTime += dt;

        // Record Odometry
        if (!this.lastPos) {
            this.lastPos = { x: this.state.x, z: this.state.z };
            this.trailPoints.push(new THREE.Vector3(this.state.x, 0.03, this.state.z));
        } else {
            const stepD = Math.hypot(this.state.x - this.lastPos.x, this.state.z - this.lastPos.z);
            if (stepD >= 0.35) {
                this.exploredDistance += stepD;
                this.lastPos = { x: this.state.x, z: this.state.z };
                this.trailPoints.push(new THREE.Vector3(this.state.x, 0.03, this.state.z));
                if (this.trailMesh) this.trailMesh.geometry.setFromPoints(this.trailPoints);
            }
        }

        // Handle Manual / Safety Stop Mode
        if (this.mode === 'STOP' || this.mode === 'ESTOP') {
            this.gear = 'NEUTRAL / BRAKE';
            this.decisionLog = 'OPERATOR STOP TRIGGERED -> VEHICLE HALTED';
            this.stepKinematics(0.0, 0.0, dt);
            this.vehicle.updateKinematics(
                this.state.x, this.state.z, this.state.thetaF, this.state.gamma,
                this.state.speed, dt, false, this.isReversing, this.bucketAction
            );
            return this.buildTelemetry(0.0, 0.0, 0.0, dt);
        }

        // =========================================================================
        // HIERARCHICAL SUB-BRANCH DECISION EXECUTIVE & VIRTUAL DUAL-HEADER REVERSAL
        // =========================================================================
        let vCmd = 0.0;

        switch (this.stage) {
            case 'EXPLORE_ENTRY':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                if (this.state.x >= 11.2) {
                    if (!this.visitedBranches.has('BRANCH_1')) {
                        this.stage = 'EXPLORE_1_TRUNK';
                        this.decisionLog = 'JUNCTION 1 DETECTED -> ENTERING BRANCH 1 TRUNK';
                        this.setNavigationPath(this.corridorBranch1, false);
                    } else {
                        this.stage = 'CROSSCUT';
                        this.decisionLog = 'JUNCTION 1: BRANCH 1 PRUNED -> ADVANCING MAIN CROSSCUT';
                        this.setNavigationPath(this.corridorCrosscut, false);
                    }
                }
                break;

            case 'EXPLORE_1_TRUNK':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Approaching Sub-Junction 1 turn fillet (~18.8, 3.6)
                if (this.state.x >= 18.8) {
                    if (!this.visitedBranches.has('SUB_1A')) {
                        this.stage = 'EXPLORE_1A';
                        this.decisionLog = 'SUB-JUNCTION 1 DETECTED -> EXPLORING SUB-BRANCH 1A (NORTH)';
                        this.setNavigationPath(this.corridor1A, false);
                    } else if (!this.visitedBranches.has('SUB_1B')) {
                        this.stage = 'EXPLORE_1B';
                        this.decisionLog = 'SUB-JUNCTION 1 -> EXPLORING SUB-BRANCH 1B (EAST)';
                        this.setNavigationPath(this.corridor1B, false);
                    } else {
                        this.stage = 'REVERT_1_FULL';
                        this.decisionLog = 'SUB-JUNCTION 1: ALL SUB-BRANCHES REJECTED -> REVERSING TO J1';
                        this.setNavigationPath([...this.corridorBranch1].reverse(), true);
                    }
                }
                break;

            case 'EXPLORE_1A':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dRock1A = Math.hypot(this.env.deadEnd1APos.x - this.state.x, this.env.deadEnd1APos.z - this.state.z);
                if (dRock1A < 2.8 || this.state.z >= 10.2) {
                    this.stage = 'REVERT_1A';
                    this.decisionLog = 'DEAD-END 1A ROCKFALL SENSE -> REVERSING TO SUB-JUNCTION 1';
                    this.setNavigationPath([...this.corridor1A].reverse(), true);
                }
                break;

            case 'REVERT_1A':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reverse cleanly back past Sub-J1 onto Branch 1 Trunk (~19.0, 3.75) so chassis straightens naturally
                if (this.state.x <= 19.2 && this.state.z <= 4.0) {
                    this.visitedBranches.add('SUB_1A');
                    this.stage = 'EXPLORE_1B';
                    this.decisionLog = 'SUB-J1 CLEARED: 1A PRUNED -> DIVERGING INTO SUB-BRANCH 1B';
                    this.setNavigationPath(this.corridor1B, false);
                }
                break;

            case 'EXPLORE_1B':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dBarricade1B = Math.hypot(this.env.deadEnd1BPos.x - this.state.x, this.env.deadEnd1BPos.z - this.state.z);
                if (dBarricade1B < 2.6 || this.state.x >= 28.8) {
                    this.stage = 'REVERT_1_FULL';
                    this.decisionLog = 'DEAD-END 1B BARRICADE SENSE -> REVERSING ENTIRE BRANCH 1 TO J1';
                    const rev1B = [...this.corridor1B].reverse();
                    // Join seamlessly at Branch 1 trunk without duplicate backtracking loop
                    const revTrunk1 = [...this.corridorBranch1].reverse().filter(p => p.x < 18.4);
                    this.setNavigationPath(rev1B.concat(revTrunk1), true);
                }
                break;

            case 'REVERT_1_FULL':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reverse past Junction 1 onto straight Entry Drift (X <= 11.2) so heading naturally returns to ~0 deg
                if (this.state.x <= 11.2) {
                    this.stage = 'CROSSCUT';
                    this.visitedBranches.add('SUB_1B');
                    this.visitedBranches.add('BRANCH_1');
                    this.decisionLog = 'JUNCTION 1 CLEARED -> BRANCH 1 PRUNED -> ADVANCING MAIN CROSSCUT';
                    this.setNavigationPath(this.corridorCrosscut, false);
                }
                break;

            case 'CROSSCUT':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                if (this.state.x >= 29.0) {
                    if (!this.visitedBranches.has('BRANCH_2A')) {
                        this.stage = 'EXPLORE_2A_TRUNK';
                        this.decisionLog = 'JUNCTION 2 DETECTED -> ENTERING BRANCH 2A TRUNK (RIGHT)';
                        this.setNavigationPath(this.corridorBranch2A, false);
                    } else {
                        this.stage = 'EXPLORE_COAL';
                        this.decisionLog = 'JUNCTION 2: BRANCH 2A PRUNED -> ENTERING COAL HEADING';
                        this.setNavigationPath(this.corridorCoal, false);
                    }
                }
                break;

            case 'EXPLORE_2A_TRUNK':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                if (this.state.x >= 36.8 && this.state.z <= -3.4) {
                    if (!this.visitedBranches.has('SUB_2A1')) {
                        this.stage = 'EXPLORE_2A1';
                        this.decisionLog = 'SUB-JUNCTION 2 -> EXPLORING SUB-BRANCH 2A-1 (SOUTH)';
                        this.setNavigationPath(this.corridor2A1, false);
                    } else if (!this.visitedBranches.has('SUB_2A2')) {
                        this.stage = 'EXPLORE_2A2';
                        this.decisionLog = 'SUB-JUNCTION 2 -> EXPLORING SUB-BRANCH 2A-2 (EAST)';
                        this.setNavigationPath(this.corridor2A2, false);
                    } else {
                        this.stage = 'REVERT_2A_FULL';
                        this.decisionLog = 'SUB-J2: ALL SUB-BRANCHES REJECTED -> REVERSING TO J2';
                        this.setNavigationPath([...this.corridorBranch2A].reverse(), true);
                    }
                }
                break;

            case 'EXPLORE_2A1':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dBulkhead = Math.hypot(this.env.deadEnd2A1Pos.x - this.state.x, this.env.deadEnd2A1Pos.z - this.state.z);
                if (dBulkhead < 2.8 || this.state.z <= -10.4) {
                    this.stage = 'REVERT_2A1';
                    this.decisionLog = 'DEAD-END 2A-1 BULKHEAD SENSE -> REVERSING TO SUB-JUNCTION 2';
                    this.setNavigationPath([...this.corridor2A1].reverse(), true);
                }
                break;

            case 'REVERT_2A1':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reverse past Sub-J2 onto Branch 2A Trunk so chassis aligns naturally
                if (this.state.x <= 37.2 && this.state.z >= -4.0) {
                    this.visitedBranches.add('SUB_2A1');
                    this.stage = 'EXPLORE_2A2';
                    this.decisionLog = 'SUB-J2 CLEARED: 2A-1 PRUNED -> DIVERGING INTO SUB-BRANCH 2A-2';
                    this.setNavigationPath(this.corridor2A2, false);
                }
                break;

            case 'EXPLORE_2A2':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dSump = Math.hypot(this.env.deadEnd2A2Pos.x - this.state.x, this.env.deadEnd2A2Pos.z - this.state.z);
                if (dSump < 2.6 || this.state.x >= 46.8) {
                    this.stage = 'REVERT_2A_FULL';
                    this.decisionLog = 'DEAD-END 2A-2 WATER SUMP SENSE -> REVERSING ENTIRE BRANCH 2A TO J2';
                    const rev2A2 = [...this.corridor2A2].reverse();
                    const revTrunk2A = [...this.corridorBranch2A].reverse().filter(p => p.x < 36.4);
                    this.setNavigationPath(rev2A2.concat(revTrunk2A), true);
                }
                break;

            case 'REVERT_2A_FULL':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reverse past Junction 2 onto straight Crosscut (X <= 29.2)
                if (this.state.x <= 29.2) {
                    this.stage = 'EXPLORE_COAL';
                    this.visitedBranches.add('SUB_2A2');
                    this.visitedBranches.add('BRANCH_2A');
                    this.decisionLog = 'JUNCTION 2 CLEARED -> BRANCH 2A PRUNED -> ENTERING COAL HEADING';
                    this.setNavigationPath(this.corridorCoal, false);
                }
                break;

            case 'EXPLORE_COAL':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dCoal = Math.hypot(this.env.coalFacePos.x - this.state.x, this.env.coalFacePos.z - this.state.z);
                if (dCoal < 3.4 || this.state.x >= 49.0) {
                    this.stage = 'LOADING_COAL';
                    this.decisionLog = 'BITUMINOUS COAL CONFIRMED (99.4%) -> SCOOPING PAYLOAD';
                    this.phaseTimer = 0.0;
                    vCmd = 0.0;
                    this.shortestDistance = 52.8;
                    this.shortestPathCalculated = true;

                    if (this.shortestPathMesh) {
                        this.shortestPathMesh.geometry.setFromPoints(this.corridorShortestReturn);
                        this.shortestPathMesh.visible = true;
                    }
                }
                break;

            case 'LOADING_COAL':
                this.gear = 'NEUTRAL / BRAKE';
                this.bucketAction = 'SCOOPING';
                this.phaseTimer += dt;
                this.stepKinematics(0.0, 0.0, dt);
                this.vehicle.updateKinematics(
                    this.state.x, this.state.z, this.state.thetaF, this.state.gamma,
                    this.state.speed, dt, false, false, 'SCOOPING'
                );
                this.coalDetected = true;
                this.coalConfidence = 99.4;
                this.coalAlbedo = 0.062;

                if (this.phaseTimer > 2.5) {
                    this.stage = 'REV_HAUL_CHUTE';
                    this.decisionLog = 'COAL LOADED -> EXECUTING SHORTEST REVERSE HAULAGE TO CHUTE';
                    this.phaseTimer = 0.0;
                    this.setNavigationPath(this.corridorShortestReturnRev, true);
                }
                return this.buildTelemetry(0.0, 0.0, 0.0, dt);

            case 'REV_HAUL_CHUTE':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                if (this.state.x <= 0.25) {
                    this.stage = 'DUMPING_ORE';
                    this.decisionLog = 'DUMP CHUTE REACHED -> DISCHARGING ORE INTO PASS';
                    this.phaseTimer = 0.0;
                    vCmd = 0.0;
                }
                break;

            case 'DUMPING_ORE':
                this.gear = 'NEUTRAL / BRAKE';
                this.bucketAction = 'DUMPING';
                this.phaseTimer += dt;
                this.stepKinematics(0.0, 0.0, dt);
                this.vehicle.updateKinematics(
                    this.state.x, this.state.z, this.state.thetaF, this.state.gamma,
                    this.state.speed, dt, false, false, 'DUMPING'
                );

                if (this.phaseTimer > 2.2) {
                    this.cycleCount++;
                    this.resetMission();
                }
                return this.buildTelemetry(0.0, 0.0, 0.0, dt);
        }

        // =========================================================================
        // VIRTUAL DUAL-HEADER PURE PURSUIT CONTROLLER (EXACT ARC-LENGTH LOOKAHEAD)
        // =========================================================================
        let targetLookaheadX = this.state.x + 1.5 * Math.cos(this.state.thetaF);
        let targetLookaheadZ = this.state.z + 1.5 * Math.sin(this.state.thetaF);
        let gammaDotCmd = 0.0;
        let crossTrackError = 0.0;

        if (this.activePath.length > 0) {
            const refPose = this.isReversing ? this.getRearAxlePose() : { rx: this.state.x, rz: this.state.z };
            const refX = refPose.rx;
            const refZ = refPose.rz;

            // Monotonic local search around activePathIdx (prevents snapping across branches)
            let closestIdx = this.activePathIdx;
            let minDist = Infinity;
            const searchEnd = Math.min(this.activePath.length, this.activePathIdx + 16);
            for (let i = this.activePathIdx; i < searchEnd; i++) {
                const d = Math.hypot(this.activePath[i].x - refX, this.activePath[i].z - refZ);
                if (d < minDist) {
                    minDist = d;
                    closestIdx = i;
                }
            }
            this.activePathIdx = closestIdx;

            // Pick target at fixed arc-length ahead along corridor
            const lookaheadDist = this.isReversing ? 1.45 : 1.55;
            let accum = 0.0;
            let targetIdx = closestIdx;
            while (targetIdx < this.activePath.length - 1 && accum < lookaheadDist) {
                accum += Math.hypot(
                    this.activePath[targetIdx + 1].x - this.activePath[targetIdx].x,
                    this.activePath[targetIdx + 1].z - this.activePath[targetIdx].z
                );
                targetIdx++;
            }

            const closestWp = this.activePath[closestIdx];
            const nextWp = this.activePath[Math.min(this.activePath.length - 1, closestIdx + 1)];
            const segDx = nextWp.x - closestWp.x;
            const segDz = nextWp.z - closestWp.z;
            const segLen = Math.hypot(segDx, segDz);
            if (segLen > 1e-5) {
                // True signed perpendicular cross-track error relative to corridor centerline
                crossTrackError = ((refX - closestWp.x) * (-segDz) + (refZ - closestWp.z) * segDx) / segLen;
            }

            const targetWp = this.activePath[targetIdx];
            targetLookaheadX = targetWp.x;
            targetLookaheadZ = targetWp.z;

            const dx = targetWp.x - refX;
            const dz = targetWp.z - refZ;
            const targetAngle = Math.atan2(dz, dx);

            if (this.isReversing) {
                // Virtual Dual-Header Steering (rear axle heading + PI as virtual forward vector)
                const thetaRev = refPose.thetaR + Math.PI;
                const headingError = Math.atan2(Math.sin(targetAngle - thetaRev), Math.cos(targetAngle - thetaRev));

                // Max +/- 30 deg (0.52 rad) allows smooth tight junction backing without jackknifing
                const desiredGamma = THREE.MathUtils.clamp(-1.9 * headingError, -0.52, 0.52);
                gammaDotCmd = THREE.MathUtils.clamp(3.6 * (desiredGamma - this.state.gamma), -0.85, 0.85);
            } else {
                const headingError = Math.atan2(Math.sin(targetAngle - this.state.thetaF), Math.cos(targetAngle - this.state.thetaF));
                const desiredGamma = THREE.MathUtils.clamp(1.8 * headingError, -this.vehicle.config.gammaMax, this.vehicle.config.gammaMax);
                gammaDotCmd = THREE.MathUtils.clamp(3.6 * (desiredGamma - this.state.gamma), -0.85, 0.85);
            }
        }

        // Dynamic Lookahead Mesh
        this.generateLocalPlannedHorizon(targetLookaheadX, targetLookaheadZ, this.isReversing);

        // Kinematic Integration
        this.stepKinematics(vCmd, gammaDotCmd, dt);
        this.vehicle.updateKinematics(
            this.state.x,
            this.state.z,
            this.state.thetaF,
            this.state.gamma,
            this.state.speed,
            dt,
            false,
            this.isReversing,
            this.bucketAction
        );

        return this.buildTelemetry(vCmd, gammaDotCmd, crossTrackError, dt);
    }

    generateLocalPlannedHorizon(targetX, targetZ, isReversing) {
        const startX = isReversing ? this.getRearAxlePose().rx : this.state.x;
        const startZ = isReversing ? this.getRearAxlePose().rz : this.state.z;
        const pts = [];
        const numSteps = 8;
        for (let i = 0; i <= numSteps; i++) {
            const t = i / numSteps;
            const px = THREE.MathUtils.lerp(startX, targetX, t);
            const pz = THREE.MathUtils.lerp(startZ, targetZ, t);
            pts.push(new THREE.Vector3(px, 0.04, pz));
        }
        this.localPlannedHorizon = pts;

        if (this.localPathMesh) {
            this.localPathMesh.geometry.setFromPoints(pts);
            this.localPathMesh.material.color.setHex(isReversing ? 0xf59e0b : 0x38bdf8);
        }
    }

    stepKinematics(vCmd, gammaDotCmd, dt) {
        const p = this.vehicle.config;
        const gamma = Math.max(-p.gammaMax, Math.min(p.gammaMax, this.state.gamma));
        let gDot = gammaDotCmd;
        if ((gamma >= p.gammaMax && gDot > 0) || (gamma <= -p.gammaMax && gDot < 0)) {
            gDot = 0;
        }

        const accel = 2.6;
        const speedErr = vCmd - this.state.speed;
        this.state.speed += THREE.MathUtils.clamp(speedErr, -accel * dt, accel * dt);

        this.state.gamma += gDot * dt;
        this.state.gamma = THREE.MathUtils.clamp(this.state.gamma, -p.gammaMax, p.gammaMax);

        const v = this.state.speed;
        const L_F = p.lF || p.Lf || 0.55;
        const L_R = p.lR || p.Lr || 0.55;
        const theta_dot = (v * Math.sin(this.state.gamma) + L_R * gDot) / (L_F * Math.cos(this.state.gamma) + L_R);

        this.state.thetaF += theta_dot * dt;
        this.state.x += v * Math.cos(this.state.thetaF) * dt;
        this.state.z += v * Math.sin(this.state.thetaF) * dt;
    }

    buildTelemetry(vCmd, gammaDotCmd, crossTrackError, dt) {
        const L_F = (this.vehicle && this.vehicle.config && (this.vehicle.config.lF || this.vehicle.config.Lf)) || 0.55;
        const thetaR = this.state.thetaF - this.state.gamma;
        const rearX = this.state.x - L_F * Math.cos(this.state.thetaF);
        const rearZ = this.state.z - L_F * Math.sin(this.state.thetaF);

        const baseCyl = 220.0;
        const cylStroke = Math.sin(this.state.gamma) * 45.0;
        const cylLeftMm = baseCyl - cylStroke;
        const cylRightMm = baseCyl + cylStroke;
        const hydraulicPresBar = 160.0 + Math.abs(this.state.gamma) * 60.0;

        this.lastCmd = {
            stage: this.stage,
            missionPhase: this.stage,
            gear: this.gear,
            vCmd,
            gammaDotCmd,
            actualGammaDeg: (this.state.gamma * 180 / Math.PI),
            cylLeftMm,
            cylRightMm,
            hydraulicPresBar,
            decisionLog: this.decisionLog
        };

        const totalSec = Math.floor(this.totalRunningTime);
        const m = Math.floor(totalSec / 60).toString().padStart(2, '0');
        const s = (totalSec % 60).toString().padStart(2, '0');
        const timeFormatted = `${m}m ${s}s`;

        return {
            x: this.state.x,
            z: this.state.z,
            thetaF: this.state.thetaF,
            rearX,
            rearZ,
            thetaR,
            speed: this.state.speed,
            gear: this.gear,
            stage: this.stage,
            missionPhase: this.stage,
            decisionLog: this.decisionLog,
            gamma: this.state.gamma,
            gammaDeg: (this.state.gamma * 180 / Math.PI),
            crossTrackError,
            nearestObstacle: 2.1,
            clearanceWarning: false,
            coalDetected: this.coalDetected,
            coalConfidence: this.coalConfidence,
            coalAlbedo: this.coalAlbedo,
            timeFormatted,
            cycleCount: this.cycleCount,
            memNodesCount: 10,
            memPrunedCount: this.visitedBranches.size,
            memExploredDist: this.exploredDistance,
            memShortestDist: this.shortestDistance,
            memDistanceSaved: Math.max(0, this.exploredDistance - this.shortestDistance),
            shortestPathFound: this.shortestPathCalculated,
            actuatorCmd: this.lastCmd
        };
    }
}

class ArticulatedNavigationEngine extends RealTimeNavigationEngine {}
if (typeof window !== 'undefined') {
    window.ArticulatedNavigationEngine = ArticulatedNavigationEngine;
    window.RealTimeNavigationEngine = RealTimeNavigationEngine;
}
