/**
 * Underground Mine Multi-Tunnel Network Environment.
 * Calibrated Industrial Narrow-Drift Architecture (W = 2.0m, H = 2.1m).
 *
 * Engineering Dimensioning Basis:
 * - Real underground coal & narrow-vein mining standard: Drift Width ≈ 2.2x to 2.5x vehicle width.
 * - Machine profile: LHD width = 0.78m, OBB envelope = 0.92m.
 * - Drift width W = 2.0m provides nominal static side clearance of 0.61m per rib (MSHA standard).
 * - Splayed / chamfered pillar noses at junctions prevent articulation swept-envelope collisions.
 *
 * Drift Layout:
 * - Main Entry Drift (X: -4 to 14, Z: 0) -> Dump Chute at X: 0
 * - Junction 1 (X: 14) -> Splayed junction into Branch 1 and Main Crosscut
 *   - Branch 1 Trunk -> Leads to Sub-Junction 1 at (21.0, 5.0)
 *     - Sub-Branch 1A (Left/North) -> Caved-in Rockfall DEAD END at (26.5, 11.0)
 *     - Sub-Branch 1B (Right/East) -> Sealed Timber Barricade DEAD END at (30.0, 6.2)
 * - Main Crosscut (X: 14 to 32, Z: 0) -> Connects J1 to J2
 * - Junction 2 (X: 32) -> Splayed Y-junction into Branch 2A and Coal Heading
 *   - Branch 2A Trunk -> Leads to Sub-Junction 2 at (39.5, -5.0)
 *     - Sub-Branch 2A-1 (South) -> Sealed Vent Bulkhead DEAD END at (45.0, -10.5)
 *     - Sub-Branch 2A-2 (East)  -> Flooded Water Sump DEAD END at (48.0, -5.8)
 *   - Branch 2B (Coal Extraction Heading) -> ACTIVE BITUMINOUS COAL SEAM at (52.0, 5.2)
 */

class MineEnvironment {
    constructor(scene) {
        this.scene = scene;
        this.tunnelWidth = 2.0;   // Narrow, authentic mining drift width (m)
        this.tunnelHeight = 2.1;  // Low-profile coal heading height (m)
        this.collidableObjects = [];
        this.extrudedRockHazards = [];

        // Exact Landmark Coordinates
        this.dumpChutePos  = { x: 0.0, z: 0.0 };
        this.deadEnd1APos  = { x: 26.5, z: 11.0 };
        this.deadEnd1BPos  = { x: 30.0, z: 6.2 };
        this.deadEnd2A1Pos = { x: 45.0, z: -10.5 };
        this.deadEnd2A2Pos = { x: 48.0, z: -5.8 };
        this.coalFacePos   = { x: 52.0, z: 5.2 };

        this.generateWatertightTunnelNetwork();
        this.setupMineLighting();
        this.setupLandmarks();
    }

    generateWatertightTunnelNetwork() {
        const rockWallMat = new THREE.MeshStandardMaterial({
            color: 0x3e3c3a,
            roughness: 0.88,
            metalness: 0.12,
            flatShading: true
        });

        const floorMat = new THREE.MeshStandardMaterial({
            color: 0x1e1d1c,
            roughness: 0.94,
            metalness: 0.06
        });

        const steelArchMat = new THREE.MeshStandardMaterial({
            color: 0x64748b,
            roughness: 0.55,
            metalness: 0.65
        });

        const ventDuctMat = new THREE.MeshStandardMaterial({
            color: 0x99731e,
            roughness: 0.6,
            metalness: 0.15
        });

        const h = this.tunnelHeight;
        const fw = 2.15; // Tight floor width matching 2.0m drift

        // 1. HAULAGE ROADWAY FLOORS (W = 2.15m for tight, seamless coverage)
        this.buildFloorStrip([-4.0, 0.0], [15.0, 0.0], fw, floorMat);       // Main Entry
        this.buildFloorStrip([14.0, 0.0], [21.5, 5.0], fw, floorMat);       // Branch 1 Trunk
        this.buildFloorStrip([21.0, 5.0], [26.8, 11.0], fw, floorMat);      // Sub-Branch 1A (North)
        this.buildFloorStrip([21.0, 5.0], [30.2, 6.2], fw, floorMat);       // Sub-Branch 1B (East)
        this.buildFloorStrip([14.0, 0.0], [33.0, 0.0], fw, floorMat);       // Main Crosscut
        this.buildFloorStrip([32.0, 0.0], [39.8, -5.0], fw, floorMat);      // Branch 2A Trunk
        this.buildFloorStrip([39.5, -5.0], [45.2, -10.5], fw, floorMat);    // Sub-Branch 2A-1 (South)
        this.buildFloorStrip([39.5, -5.0], [48.2, -5.8], fw, floorMat);     // Sub-Branch 2A-2 (East)
        this.buildFloorStrip([32.0, 0.0], [52.5, 5.2], fw, floorMat);       // Branch 2B (Coal Heading)

        // 2. SOLID CONTINUOUS ROCK RIBS (Narrow W = 2.0m drift width, half-width = 1.0m, wall thickness = 0.35m)

        // Outer North-West Wall: Main Entry -> Branch 1 -> Sub-Branch 1A dead-end face
        this.buildWallPolyline([
            [-4.0, 1.0],
            [14.0, 1.0],
            [16.2, 3.2],
            [18.8, 5.8],
            [21.2, 8.8],
            [23.8, 11.4],
            [25.8, 12.0],
            [27.5, 10.2]  // Sub-Branch 1A heading face back wall
        ], h, rockWallMat);

        // Splitter Pillar 1: Inner 1A -> Splayed Nose (23.0, 6.6) -> Inner 1B North Rib -> 1B Back Wall
        this.buildWallPolyline([
            [27.5, 10.2],
            [25.2, 9.2],
            [23.0, 6.6],  // Sub-Junction 1 splitter nose (splayed)
            [25.8, 6.8],
            [30.8, 7.0],
            [30.8, 5.2]   // Sub-Branch 1B heading face back wall
        ], h, rockWallMat);

        // Central Pillar 1: Inner 1B South Rib -> Splayed Pillar Nose 1 at (17.5, 1.0) -> Crosscut North Rib
        this.buildWallPolyline([
            [30.8, 5.2],
            [26.0, 4.8],
            [22.5, 4.0],
            [19.0, 2.2],
            [17.5, 1.0],  // Pillar Nose 1 cut back giving wide, open turning throat into Crosscut!
            [32.0, 1.0],  // Crosscut North wall
            [35.5, 2.4],
            [40.0, 3.8],
            [45.0, 5.0],
            [49.5, 5.8],
            [52.5, 6.1],
            [53.2, 4.2]   // Coal face back wall
        ], h, rockWallMat);

        // Central Pillar 2: Coal Heading South Rib -> Splayed Pillar Nose 2 at (35.0, 0.0) -> Sub-Branch 2A-2 North Rib
        this.buildWallPolyline([
            [53.2, 4.2],
            [49.5, 3.8],
            [45.0, 2.8],
            [41.0, 1.8],
            [37.5, 0.8],
            [35.0, 0.0],  // Pillar Nose 2 splayed giving wide throat at Junction 2!
            [37.2, -1.8],
            [40.5, -3.8],
            [44.0, -4.6],
            [48.8, -4.8],
            [49.0, -6.8]  // Sub-Branch 2A-2 heading face back wall
        ], h, rockWallMat);

        // Splitter Pillar 2: Inner 2A-2 -> Splayed Nose (41.5, -6.0) -> Inner 2A-1 East Rib
        this.buildWallPolyline([
            [49.0, -6.8],
            [44.5, -6.5],
            [41.5, -6.0],  // Sub-Junction 2 splitter nose (splayed)
            [43.2, -8.2],
            [45.8, -10.8],
            [44.0, -11.4]  // Sub-Branch 2A-1 heading face back wall
        ], h, rockWallMat);

        // Outer South-West Wall: Sub-Branch 2A-1 Outer Rib -> Branch 2A Outer Rib -> Crosscut South Rib -> Entry South Rib
        this.buildWallPolyline([
            [44.0, -11.4],
            [42.2, -10.8],
            [38.8, -7.8],
            [35.2, -4.8],
            [32.8, -2.4],
            [32.0, -1.0],  // Crosscut South wall
            [14.0, -1.0],  // Entry South wall
            [-4.0, -1.0],  // Entrance back corner
            [-4.0, 1.0]    // Mine Portal seal
        ], h, rockWallMat);

        // 3. STEEL SUPPORT ARCHES (Calibrated to W = 2.0m narrow roadway span)
        this.buildArchAt(2.0, 0.0, 0.0, steelArchMat);
        this.buildArchAt(6.5, 0.0, 0.0, steelArchMat);
        this.buildArchAt(11.0, 0.0, 0.0, steelArchMat);
        this.buildArchAt(23.5, 0.0, 0.0, steelArchMat);
        this.buildArchAt(27.5, 0.0, 0.0, steelArchMat);
        this.buildArchAt(31.0, 0.0, 0.0, steelArchMat);

        // 4. VENTILATION DUCTING (Hugging North rib overhead at Z = 0.82m)
        this.buildVentLine([[-4.0, 0.82], [13.0, 0.82]], h * 0.88, ventDuctMat);

        const fanCowl = new THREE.Mesh(
            new THREE.CylinderGeometry(0.18, 0.22, 0.45, 16),
            new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.8, roughness: 0.3 })
        );
        fanCowl.rotateZ(Math.PI / 2);
        fanCowl.position.set(13.3, h * 0.88, 0.82);
        this.scene.add(fanCowl);
    }

    buildFloorStrip(p1, p2, width, material) {
        const dx = p2[0] - p1[0];
        const dz = p2[1] - p1[1];
        const len = Math.hypot(dx, dz) + 0.4;
        const angle = Math.atan2(dz, dx);

        const geo = new THREE.PlaneGeometry(len, width);
        geo.rotateX(-Math.PI / 2);
        geo.rotateY(-angle);

        const mesh = new THREE.Mesh(geo, material);
        mesh.position.set((p1[0] + p2[0]) / 2, 0.005, (p1[1] + p2[1]) / 2);
        mesh.receiveShadow = true;
        this.scene.add(mesh);
    }

    buildWallPolyline(points, height, material) {
        const thickness = 0.35;
        for (let i = 0; i < points.length - 1; i++) {
            const x1 = points[i][0], z1 = points[i][1];
            const x2 = points[i + 1][0], z2 = points[i + 1][1];

            const dx = x2 - x1;
            const dz = z2 - z1;
            const len = Math.hypot(dx, dz) + 0.08;
            const angle = Math.atan2(dz, dx);

            const geo = new THREE.BoxGeometry(len, height, thickness);
            const mesh = new THREE.Mesh(geo, material);
            mesh.position.set((x1 + x2) / 2, height / 2, (z1 + z2) / 2);
            mesh.rotation.y = -angle;
            mesh.castShadow = true;
            mesh.receiveShadow = true;

            this.scene.add(mesh);
            this.collidableObjects.push(mesh);
        }
    }

    buildArchAt(x, z, rotY, material) {
        const arch = new THREE.Group();
        const height = this.tunnelHeight;
        const spanW = this.tunnelWidth * 0.96; // 1.92m inner clearance

        const legGeo = new THREE.BoxGeometry(0.06, height, 0.06);
        const lLeg = new THREE.Mesh(legGeo, material);
        lLeg.position.set(0, height * 0.5, spanW * 0.5);

        const rLeg = new THREE.Mesh(legGeo, material);
        rLeg.position.set(0, height * 0.5, -spanW * 0.5);

        const capGeo = new THREE.BoxGeometry(0.06, 0.06, spanW + 0.06);
        const cap = new THREE.Mesh(capGeo, material);
        cap.position.set(0, height, 0);

        arch.add(lLeg, rLeg, cap);
        arch.position.set(x, 0, z);
        arch.rotation.y = rotY;
        this.scene.add(arch);
    }

    buildVentLine(points, y, material) {
        for (let i = 0; i < points.length - 1; i++) {
            const p1 = new THREE.Vector3(points[i][0], y, points[i][1]);
            const p2 = new THREE.Vector3(points[i + 1][0], y, points[i + 1][1]);
            const dist = p1.distanceTo(p2);
            const geo = new THREE.CylinderGeometry(0.11, 0.11, dist, 12);
            geo.rotateX(Math.PI / 2);
            const mesh = new THREE.Mesh(geo, material);
            mesh.position.copy(p1).lerp(p2, 0.5);
            mesh.lookAt(p2);
            this.scene.add(mesh);
        }
    }

    setupLandmarks() {
        const hazardMat = new THREE.MeshStandardMaterial({
            color: 0x48423e,
            roughness: 0.95,
            flatShading: true
        });

        // 1. DEAD END 1A: Caved-in Rockfall Blockage at (26.5, 11.0)
        const caveIn1AGroup = new THREE.Group();
        caveIn1AGroup.position.set(this.deadEnd1APos.x, 0, this.deadEnd1APos.z);
        const boulder1A = this.createJaggedRock(1.4, 1.6, 1.2, hazardMat);
        boulder1A.position.set(0, 0.8, 0);
        caveIn1AGroup.add(boulder1A);
        this.collidableObjects.push(boulder1A);
        for (let i = 0; i < 4; i++) {
            const smallRock = this.createJaggedRock(0.5, 0.45, 0.5, hazardMat);
            smallRock.position.set((Math.random() - 0.5) * 1.0, 0.22, (Math.random() - 0.5) * 1.0);
            caveIn1AGroup.add(smallRock);
        }
        this.scene.add(caveIn1AGroup);
        this.extrudedRockHazards.push({
            name: "Dead-End 1A Rockfall",
            x: this.deadEnd1APos.x, z: this.deadEnd1APos.z, radius: 1.1, mesh: caveIn1AGroup
        });

        // 2. DEAD END 1B: Timber Barricade / Stoping Blockage at (30.0, 6.2)
        const seal1BGroup = new THREE.Group();
        seal1BGroup.position.set(this.deadEnd1BPos.x, 0, this.deadEnd1BPos.z);
        const timberMat = new THREE.MeshStandardMaterial({ color: 0x5c4033, roughness: 0.85 });
        const barricade1B = new THREE.Mesh(new THREE.BoxGeometry(0.30, 2.0, 1.95), timberMat);
        barricade1B.position.set(0, 1.0, 0);
        seal1BGroup.add(barricade1B);
        this.collidableObjects.push(barricade1B);
        this.scene.add(seal1BGroup);
        this.extrudedRockHazards.push({
            name: "Dead-End 1B Timber Barricade",
            x: this.deadEnd1BPos.x, z: this.deadEnd1BPos.z, radius: 1.0, mesh: seal1BGroup
        });

        // 3. DEAD END 2A-1: Sealed Ventilation Bulkhead at (45.0, -10.5)
        const seal2A1Group = new THREE.Group();
        seal2A1Group.position.set(this.deadEnd2A1Pos.x, 0, this.deadEnd2A1Pos.z);
        seal2A1Group.rotation.y = -0.7;
        const sealWall = new THREE.Mesh(new THREE.BoxGeometry(0.30, 2.0, 1.95), timberMat);
        sealWall.position.set(0, 1.0, 0);
        seal2A1Group.add(sealWall);
        this.collidableObjects.push(sealWall);
        const signMat = new THREE.MeshBasicMaterial({ color: 0xd97706 });
        const sign = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.22, 0.65), signMat);
        sign.position.set(0, 1.55, 0);
        seal2A1Group.add(sign);
        this.scene.add(seal2A1Group);
        this.extrudedRockHazards.push({
            name: "Dead-End 2A-1 Sealed Vent Bulkhead",
            x: this.deadEnd2A1Pos.x, z: this.deadEnd2A1Pos.z, radius: 1.0, mesh: seal2A1Group
        });

        // 4. DEAD END 2A-2: Flooded Water Sump Hazard at (48.0, -5.8)
        const sump2A2Group = new THREE.Group();
        sump2A2Group.position.set(this.deadEnd2A2Pos.x, 0, this.deadEnd2A2Pos.z);
        const boulder2A2 = this.createJaggedRock(1.3, 1.5, 1.1, hazardMat);
        boulder2A2.position.set(0, 0.75, 0);
        sump2A2Group.add(boulder2A2);
        this.collidableObjects.push(boulder2A2);
        this.scene.add(sump2A2Group);
        this.extrudedRockHazards.push({
            name: "Dead-End 2A-2 Flooded Water Sump",
            x: this.deadEnd2A2Pos.x, z: this.deadEnd2A2Pos.z, radius: 1.0, mesh: sump2A2Group
        });

        // 5. ACTIVE COAL SEAM FACE (Branch 2B End at 52.0, 5.2)
        const coalMat = new THREE.MeshStandardMaterial({
            color: 0x111214,
            roughness: 0.55,
            metalness: 0.45,
            flatShading: true
        });

        const coalGroup = new THREE.Group();
        coalGroup.position.set(this.coalFacePos.x, 0, this.coalFacePos.z);

        const coalSeamFace = this.createJaggedRock(1.8, 2.0, 1.4, coalMat);
        coalSeamFace.position.set(0, 0.95, 0);
        coalGroup.add(coalSeamFace);
        this.collidableObjects.push(coalSeamFace);

        for (let i = 0; i < 8; i++) {
            const chunk = new THREE.Mesh(new THREE.DodecahedronGeometry(0.18 + Math.random() * 0.12, 0), coalMat);
            chunk.position.set(
                -0.45 + (Math.random() - 0.5) * 0.9,
                0.12,
                (Math.random() - 0.5) * 1.0
            );
            chunk.rotation.set(Math.random(), Math.random(), Math.random());
            coalGroup.add(chunk);
        }
        this.scene.add(coalGroup);

        const faceLight = new THREE.PointLight(0xffeedd, 3.0, 10, 1.8);
        faceLight.position.set(this.coalFacePos.x - 1.2, 1.8, this.coalFacePos.z);
        this.scene.add(faceLight);

        // 6. Dump Chute / Ore Pass at Mine Entry (X: 0, Z: 0)
        const chuteGroup = new THREE.Group();
        chuteGroup.position.set(this.dumpChutePos.x, 0, this.dumpChutePos.z);

        const grateMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.85, roughness: 0.35 });
        const rim = new THREE.Mesh(new THREE.BoxGeometry(1.6, 0.10, 1.6), grateMat);
        rim.position.y = 0.05;
        chuteGroup.add(rim);

        for (let i = -2; i <= 2; i++) {
            const bar = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 1.5, 8), grateMat);
            bar.rotateZ(Math.PI / 2);
            bar.position.set(0, 0.07, i * 0.28);
            chuteGroup.add(bar);
        }

        const pitVoid = new THREE.Mesh(
            new THREE.PlaneGeometry(1.4, 1.4),
            new THREE.MeshBasicMaterial({ color: 0x050505 })
        );
        pitVoid.rotateX(-Math.PI / 2);
        pitVoid.position.y = 0.01;
        chuteGroup.add(pitVoid);
        this.scene.add(chuteGroup);
    }

    createJaggedRock(w, h, d, mat) {
        const geo = new THREE.DodecahedronGeometry(w * 0.5, 1);
        const pos = geo.attributes.position;
        for (let i = 0; i < pos.count; i++) {
            const vx = pos.getX(i);
            const vy = pos.getY(i);
            const vz = pos.getZ(i);
            const noise = 1.0 + (Math.sin(vx * 7) * Math.cos(vy * 7) * Math.sin(vz * 7)) * 0.22;
            pos.setXYZ(i, vx * noise, vy * noise * (h / w), vz * noise * (d / w));
        }
        geo.computeVertexNormals();
        return new THREE.Mesh(geo, mat);
    }

    setupMineLighting() {
        const ambient = new THREE.AmbientLight(0xffffff, 0.82);
        this.scene.add(ambient);

        const dirLight = new THREE.DirectionalLight(0xffeedd, 0.65);
        dirLight.position.set(20, 16, 8);
        dirLight.castShadow = true;
        dirLight.shadow.mapSize.width = 1024;
        dirLight.shadow.mapSize.height = 1024;
        dirLight.shadow.camera.near = 0.5;
        dirLight.shadow.camera.far = 70;
        dirLight.shadow.camera.left = -20;
        dirLight.shadow.camera.right = 40;
        dirLight.shadow.camera.top = 20;
        dirLight.shadow.camera.bottom = -20;
        this.scene.add(dirLight);

        // Warm industrial utility lamps mounted along drift ribs
        const lampPositions = [
            [0, 2.0, 0], [7, 2.0, 0], [14, 2.0, 0],
            [19, 2.0, 3.2], [23, 2.0, 0], [32, 2.0, 0],
            [37, 2.0, -3.0], [42, 2.0, 2.5]
        ];

        lampPositions.forEach(p => {
            const light = new THREE.PointLight(0xffd285, 2.0, 9, 1.8);
            light.position.set(p[0], p[1], p[2]);
            this.scene.add(light);

            const bulb = new THREE.Mesh(
                new THREE.SphereGeometry(0.06, 8, 8),
                new THREE.MeshBasicMaterial({ color: 0xffe6aa })
            );
            bulb.position.set(p[0], p[1], p[2]);
            this.scene.add(bulb);
        });
    }
}

if (typeof window !== 'undefined') {
    window.MineEnvironment = MineEnvironment;
}
