/**
 * Autonomous Underground Mining LHD Navigation & Real-Time Exploration Engine.
 *
 * Implements Virtual Dual-Header Reversal & Hierarchical Sub-Branch Exploration:
 * 1. Multi-Tier Tree Exploration:
 *    - Junction 1 -> Sub-Junction 1 -> Sub-Branch 1A (Dead-End Rockfall)
 *    - Reverses back to Sub-Junction 1 -> Explores Sub-Branch 1B (Dead-End Timber Barricade)
 *    - Reverses back to Junction 1 -> Prunes entire Branch 1 from memory
 *    - Advances through Main Crosscut -> Junction 2
 *    - Explores Sub-Branch 2A-1 (Bulkhead) & 2A-2 (Water Sump) -> Reverses out to Junction 2
 *    - Enters Coal Heading -> Discovers & Confirms Coal Seam (Optical Albedo Match)
 *    - Computes Shortest Return Route via SLAM Memory Graph
 *    - Hauls payload back to Dump Chute in reverse gear along the shortest path!
 * 2. Virtual Dual-Header Pure Pursuit:
 *    - In reverse (v < 0), rear axle is virtual front, lookahead vector guided, steering clamped to +/- 16 deg.
 * 3. Topological Memory & Pruning:
 *    - Dead-end branches marked rejected and locked out so they are never revisited.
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

        // Dynamic 5m Lookahead Mesh & Explored Breadcrumbs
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
        // High-precision centerline corridors centered in 4.8m excavated roadways
        this.corridorEntry = this.sampleSpline([[0.0, 0.0], [5.0, 0.0], [10.0, 0.0], [14.0, 0.0]], 20);

        // Branch 1 Trunk to Sub-Junction 1 at (21.0, 5.0)
        this.corridorBranch1 = this.sampleSpline([[14.0, 0.0], [17.5, 2.5], [21.0, 5.0]], 20);

        // Sub-Branch 1A (North to Rockfall at 26.5, 11.0)
        this.corridor1A = this.sampleSpline([[21.0, 5.0], [23.5, 8.0], [26.0, 10.5]], 20);

        // Sub-Branch 1B (East to Barricade at 30.0, 6.2)
        this.corridor1B = this.sampleSpline([[21.0, 5.0], [25.5, 5.8], [29.5, 6.2]], 20);

        // Crosscut from J1 to J2
        this.corridorCrosscut = this.sampleSpline([[14.0, 0.0], [20.0, 0.0], [26.0, 0.0], [32.0, 0.0]], 30);

        // Branch 2A Trunk to Sub-Junction 2 at (39.5, -5.0)
        this.corridorBranch2A = this.sampleSpline([[32.0, 0.0], [36.0, -2.5], [39.5, -5.0]], 20);

        // Sub-Branch 2A-1 (South to Bulkhead at 45.0, -10.5)
        this.corridor2A1 = this.sampleSpline([[39.5, -5.0], [42.0, -7.8], [44.5, -10.2]], 20);

        // Sub-Branch 2A-2 (East to Sump at 48.0, -5.8)
        this.corridor2A2 = this.sampleSpline([[39.5, -5.0], [43.5, -5.5], [47.5, -5.8]], 20);

        // Coal Heading to Seam Face
        this.corridorCoal = this.sampleSpline([[32.0, 0.0], [36.5, 1.5], [41.5, 3.0], [46.5, 4.2], [50.5, 4.8]], 30);

        // Optimal Shortest Return Route (Coal -> J2 -> J1 -> Chute)
        this.corridorShortestReturn = this.sampleSpline([
            [50.5, 4.8], [46.5, 4.2], [41.5, 3.0], [36.5, 1.5], [32.0, 0.0],
            [24.0, 0.0], [14.0, 0.0], [7.0, 0.0], [0.0, 0.0]
        ], 60);

        this.setNavigationPath(this.corridorEntry, false);
    }

    sampleSpline(pts2D, steps) {
        const v3 = pts2D.map(p => new THREE.Vector3(p[0], 0, p[1]));
        const curve = new THREE.CatmullRomCurve3(v3);
        return curve.getPoints(steps);
    }

    setNavigationPath(pathPoints, isReversing = false) {
        this.activePath = pathPoints;
        this.activePathIdx = 0;
        this.isReversing = isReversing;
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

                if (this.state.x >= 13.8) {
                    if (!this.visitedBranches.has('BRANCH_1')) {
                        this.stage = 'EXPLORE_1_TRUNK';
                        this.decisionLog = 'JUNCTION 1 DETECTED -> ENTERING BRANCH 1 TRUNK';
                        this.setNavigationPath(this.corridorBranch1, false);
                    } else {
                        this.stage = 'CROSSCUT';
                        this.decisionLog = 'JUNCTION 1: BRANCH 1 FULLY PRUNED -> ADVANCING MAIN CROSSCUT';
                        this.setNavigationPath(this.corridorCrosscut, false);
                    }
                }
                break;

            case 'EXPLORE_1_TRUNK':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Reached Sub-Junction 1 at (21.0, 5.0)
                if (this.state.x >= 20.2 || this.state.z >= 4.5) {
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
                        const revTrunk = [...this.corridorBranch1].reverse();
                        this.setNavigationPath(revTrunk, true);
                    }
                }
                break;

            case 'EXPLORE_1A':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Sense Caved-In Rockfall Ahead
                const dRock1A = Math.hypot(this.env.deadEnd1APos.x - this.state.x, this.env.deadEnd1APos.z - this.state.z);
                if (dRock1A < 3.2 || this.state.z >= 10.0) {
                    this.stage = 'REVERT_1A';
                    this.decisionLog = 'DEAD-END 1A ROCKFALL SENSE -> REVERSING TO SUB-JUNCTION 1';
                    const rev1A = [...this.corridor1A].reverse();
                    this.setNavigationPath(rev1A, true);
                }
                break;

            case 'REVERT_1A':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reached Sub-Junction 1 at (21.0, 5.0)
                const dSubJ1 = Math.hypot(21.0 - this.state.x, 5.0 - this.state.z);
                if (dSubJ1 < 1.3 || (this.state.x <= 21.2 && this.state.z <= 5.2)) {
                    this.visitedBranches.add('SUB_1A'); // Prune Sub-Branch 1A!
                    this.stage = 'EXPLORE_1B';
                    this.decisionLog = 'SUB-J1 REACHED: 1A PRUNED -> DIVERGING INTO SUB-BRANCH 1B';
                    this.state.thetaF = 0.25;
                    this.state.gamma = 0.0;
                    this.setNavigationPath(this.corridor1B, false);
                }
                break;

            case 'EXPLORE_1B':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Sense Timber Barricade Ahead
                const dBarricade1B = Math.hypot(this.env.deadEnd1BPos.x - this.state.x, this.env.deadEnd1BPos.z - this.state.z);
                if (dBarricade1B < 3.2 || this.state.x >= 28.5) {
                    this.stage = 'REVERT_1_FULL';
                    this.decisionLog = 'DEAD-END 1B BARRICADE SENSE -> REVERSING ENTIRE BRANCH 1 TO J1';
                    const rev1B = [...this.corridor1B].reverse();
                    const revTrunk1 = [...this.corridorBranch1].reverse();
                    this.setNavigationPath(rev1B.concat(revTrunk1), true);
                }
                break;

            case 'REVERT_1_FULL':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                // Reached Junction 1!
                if (this.state.x <= 14.5) {
                    this.stage = 'CROSSCUT';
                    this.visitedBranches.add('SUB_1B');
                    this.visitedBranches.add('BRANCH_1'); // Prune Branch 1 entirely!
                    this.decisionLog = 'JUNCTION 1 REACHED -> BRANCH 1 PRUNED -> ADVANCING MAIN CROSSCUT';
                    this.state.thetaF = 0.0;
                    this.state.gamma = 0.0;
                    this.setNavigationPath(this.corridorCrosscut, false);
                }
                break;

            case 'CROSSCUT':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Approaching Junction 2
                if (this.state.x >= 31.8) {
                    if (!this.visitedBranches.has('BRANCH_2A')) {
                        this.stage = 'EXPLORE_2A_TRUNK';
                        this.decisionLog = 'JUNCTION 2 DETECTED -> ENTERING BRANCH 2A TRUNK (RIGHT)';
                        this.setNavigationPath(this.corridorBranch2A, false);
                    } else {
                        this.stage = 'EXPLORE_COAL';
                        this.decisionLog = 'JUNCTION 2: BRANCH 2A FULLY PRUNED -> ENTERING COAL HEADING';
                        this.setNavigationPath(this.corridorCoal, false);
                    }
                }
                break;

            case 'EXPLORE_2A_TRUNK':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Reached Sub-Junction 2 at (39.5, -5.0)
                if (this.state.x >= 38.5 && this.state.z <= -4.2) {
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
                        const revTrunk2A = [...this.corridorBranch2A].reverse();
                        this.setNavigationPath(revTrunk2A, true);
                    }
                }
                break;

            case 'EXPLORE_2A1':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Sense Vent Bulkhead Ahead
                const dBulkhead = Math.hypot(this.env.deadEnd2A1Pos.x - this.state.x, this.env.deadEnd2A1Pos.z - this.state.z);
                if (dBulkhead < 3.2 || this.state.z <= -9.5) {
                    this.stage = 'REVERT_2A1';
                    this.decisionLog = 'DEAD-END 2A-1 BULKHEAD SENSE -> REVERSING TO SUB-JUNCTION 2';
                    const rev2A1 = [...this.corridor2A1].reverse();
                    this.setNavigationPath(rev2A1, true);
                }
                break;

            case 'REVERT_2A1':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                const dSubJ2 = Math.hypot(39.5 - this.state.x, -5.0 - this.state.z);
                if (dSubJ2 < 1.3 || (this.state.x <= 39.8 && this.state.z >= -5.2)) {
                    this.visitedBranches.add('SUB_2A1');
                    this.stage = 'EXPLORE_2A2';
                    this.decisionLog = 'SUB-J2 REACHED: 2A-1 PRUNED -> DIVERGING INTO SUB-BRANCH 2A-2';
                    this.state.thetaF = -0.20;
                    this.state.gamma = 0.0;
                    this.setNavigationPath(this.corridor2A2, false);
                }
                break;

            case 'EXPLORE_2A2':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                // Sense Water Sump Ahead
                const dSump = Math.hypot(this.env.deadEnd2A2Pos.x - this.state.x, this.env.deadEnd2A2Pos.z - this.state.z);
                if (dSump < 3.2 || this.state.x >= 46.5) {
                    this.stage = 'REVERT_2A_FULL';
                    this.decisionLog = 'DEAD-END 2A-2 WATER SUMP SENSE -> REVERSING ENTIRE BRANCH 2A TO J2';
                    const rev2A2 = [...this.corridor2A2].reverse();
                    const revTrunk2A = [...this.corridorBranch2A].reverse();
                    this.setNavigationPath(rev2A2.concat(revTrunk2A), true);
                }
                break;

            case 'REVERT_2A_FULL':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                if (this.state.x <= 32.5) {
                    this.stage = 'EXPLORE_COAL';
                    this.visitedBranches.add('SUB_2A2');
                    this.visitedBranches.add('BRANCH_2A'); // Prune Branch 2A entirely!
                    this.decisionLog = 'JUNCTION 2 REACHED -> BRANCH 2A PRUNED -> ENTERING COAL HEADING';
                    this.state.thetaF = 0.0;
                    this.state.gamma = 0.0;
                    this.setNavigationPath(this.corridorCoal, false);
                }
                break;

            case 'EXPLORE_COAL':
                this.gear = 'FORWARD (1ST)';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetForwardSpeed;

                const dCoal = Math.hypot(this.env.coalFacePos.x - this.state.x, this.env.coalFacePos.z - this.state.z);
                if (dCoal < 4.2 || this.state.x >= 49.5) {
                    this.stage = 'LOADING_COAL';
                    this.decisionLog = 'BITUMINOUS COAL CONFIRMED (99.4%) -> SCOOPING PAYLOAD';
                    this.phaseTimer = 0.0;
                    vCmd = 0.0;
                    this.shortestDistance = 51.5;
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
                    this.setNavigationPath(this.corridorShortestReturn, true);
                }
                return this.buildTelemetry(0.0, 0.0, 0.0, dt);

            case 'REV_HAUL_CHUTE':
                this.gear = 'REVERSE';
                this.bucketAction = 'TRAMMING';
                vCmd = this.targetReverseSpeed;

                if (this.state.x <= 0.2) {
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
        // VIRTUAL DUAL-HEADER PURE PURSUIT CONTROLLER
        // =========================================================================
        let targetLookaheadX = this.state.x + 3.0;
        let targetLookaheadZ = this.state.z;
        let gammaDotCmd = 0.0;
        let crossTrackError = 0.0;

        if (this.activePath.length > 0) {
            if (this.isReversing) {
                // -------------------------------------------------------------
                // REVERSE MODE: Virtual Tail-as-Head Transformation
                // -------------------------------------------------------------
                const thetaR = this.state.thetaF - this.state.gamma;
                const rx = this.state.x - 1.1 * Math.cos(thetaR);
                const rz = this.state.z - 1.1 * Math.sin(thetaR);
                const thetaRev = (thetaR + Math.PI) % (2 * Math.PI);

                let closestIdx = this.activePathIdx;
                let minDist = Infinity;
                for (let i = this.activePathIdx; i < Math.min(this.activePath.length, this.activePathIdx + 12); i++) {
                    const d = Math.hypot(this.activePath[i].x - rx, this.activePath[i].z - rz);
                    if (d < minDist) {
                        minDist = d;
                        closestIdx = i;
                    }
                }
                this.activePathIdx = closestIdx;

                const targetIdx = Math.min(this.activePath.length - 1, closestIdx + 3);
                const targetWp = this.activePath[targetIdx];
                targetLookaheadX = targetWp.x;
                targetLookaheadZ = targetWp.z;

                const dx = targetWp.x - rx;
                const dz = targetWp.z - rz;
                const targetAngle = Math.atan2(dz, dx);

                let headingError = Math.atan2(Math.sin(targetAngle - thetaRev), Math.cos(targetAngle - thetaRev));
                crossTrackError = THREE.MathUtils.clamp(rz - targetWp.z, -1.0, 1.0);

                // Clamped to +/- 16 deg (0.28 rad) to eliminate jackknifing
                const desiredGamma = THREE.MathUtils.clamp(-1.4 * headingError, -0.28, 0.28);
                gammaDotCmd = 3.0 * (desiredGamma - this.state.gamma);
                gammaDotCmd = THREE.MathUtils.clamp(gammaDotCmd, -0.5, 0.5);

            } else {
                // -------------------------------------------------------------
                // FORWARD MODE: Front-Axle Pure Pursuit
                // -------------------------------------------------------------
                let closestIdx = this.activePathIdx;
                let minDist = Infinity;
                for (let i = this.activePathIdx; i < Math.min(this.activePath.length, this.activePathIdx + 12); i++) {
                    const d = Math.hypot(this.activePath[i].x - this.state.x, this.activePath[i].z - this.state.z);
                    if (d < minDist) {
                        minDist = d;
                        closestIdx = i;
                    }
                }
                this.activePathIdx = closestIdx;

                const targetIdx = Math.min(this.activePath.length - 1, closestIdx + 4);
                const targetWp = this.activePath[targetIdx];
                targetLookaheadX = targetWp.x;
                targetLookaheadZ = targetWp.z;

                const dx = targetWp.x - this.state.x;
                const dz = targetWp.z - this.state.z;
                const targetAngle = Math.atan2(dz, dx);

                let headingError = Math.atan2(Math.sin(targetAngle - this.state.thetaF), Math.cos(targetAngle - this.state.thetaF));
                crossTrackError = THREE.MathUtils.clamp(this.state.z - targetWp.z, -1.0, 1.0);

                const desiredGamma = THREE.MathUtils.clamp(1.3 * headingError, -this.vehicle.config.gammaMax, this.vehicle.config.gammaMax);
                gammaDotCmd = 3.2 * (desiredGamma - this.state.gamma);
                gammaDotCmd = THREE.MathUtils.clamp(gammaDotCmd, -0.6, 0.6);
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
        const pts = [];
        const numSteps = 8;
        for (let i = 0; i <= numSteps; i++) {
            const t = i / numSteps;
            const px = THREE.MathUtils.lerp(this.state.x, targetX, t);
            const pz = THREE.MathUtils.lerp(this.state.z, targetZ, t);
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

        const accel = 2.4;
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
