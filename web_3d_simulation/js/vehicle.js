/**
 * Industrial Articulated Mining LHD (Load-Haul-Dump) Machine 3D Model & Kinematic Rig.
 * Fixed engineering-calibrated scale with active Oriented Bounding Box (OBB) Safety Margin Hull.
 */

class Articulated3DVehicle {
    constructor(scene) {
        this.scene = scene;
        
        // Calibrated Specifications (Lab-Scale Prototype / 1:4 Scale LHD)
        this.config = {
            name: "Smart-LHD Underground Loader",
            Lf: 0.55,           // Front axle to hitch pin (m)
            Lr: 0.55,           // Rear axle to hitch pin (m)
            lF: 0.55,           // Compatibility alias
            lR: 0.55,           // Compatibility alias
            trackWidth: 0.62,   // Center-to-center wheel track (m)
            wheelRadius: 0.22,  // Wheel radius (m)
            wheelWidth: 0.16,   // Wheel tread width (m)
            bodyWidth: 0.68,    // Chassis width (m)
            bucketReach: 0.50,  // Front axle to bucket cutting edge (m)
            rearOverhang: 0.40, // Rear axle to rear counterweight bumper (m)
            gammaMax: 38 * (Math.PI / 180), // Max articulation angle (rad)
            safetyMargin: 0.12  // Safety boundary buffer around vehicle (m)
        };

        this.gamma = 0.0;         // Articulation angle (rad)
        this.wheelRotation = 0.0;  // Cumulative wheel rotation
        this.boundingCollisionWarning = false;

        this.buildIndustrialModel();
    }

    buildIndustrialModel() {
        this.rootGroup = new THREE.Group();
        this.scene.add(this.rootGroup);

        // Serious Industrial Matte Materials (Restrained, No Poppy Colors)
        // Powder-coat Industrial Ochre/Earth Yellow (Matte, Wear-Tolerant)
        const chassisMat = new THREE.MeshStandardMaterial({ 
            color: 0x9e7b28, 
            roughness: 0.75, 
            metalness: 0.25 
        });
        // Dark Cast Iron / Structural Heavy Steel
        const darkSteelMat = new THREE.MeshStandardMaterial({ 
            color: 0x22252a, 
            roughness: 0.65, 
            metalness: 0.6 
        });
        // Heavy Hardox Bucket Wear Plate
        const bucketSteelMat = new THREE.MeshStandardMaterial({ 
            color: 0x3d414a, 
            roughness: 0.7, 
            metalness: 0.5 
        });
        // Dense Vulcanized Rubber Tires
        const tireMat = new THREE.MeshStandardMaterial({ 
            color: 0x161719, 
            roughness: 0.9, 
            metalness: 0.05 
        });
        // Hydraulic Cylinder Rods (Polished Hard Chrome)
        const chromeRodMat = new THREE.MeshStandardMaterial({ 
            color: 0xd0d5dd, 
            roughness: 0.15, 
            metalness: 0.95 
        });

        // 1. Central Articulation Hitch Point
        this.hitchPivot = new THREE.Group();
        this.rootGroup.add(this.hitchPivot);

        // Heavy vertical kingpin joint
        const kingpin = new THREE.Mesh(
            new THREE.CylinderGeometry(0.045, 0.045, 0.35, 16),
            darkSteelMat
        );
        kingpin.position.y = this.config.wheelRadius + 0.14;
        this.hitchPivot.add(kingpin);

        // 2. FRONT FRAME ASSEMBLY
        this.frontFrame = new THREE.Group();
        this.hitchPivot.add(this.frontFrame);

        // Front Chassis Casting
        const frontBody = new THREE.Mesh(
            new THREE.BoxGeometry(this.config.Lf * 0.95, 0.24, this.config.bodyWidth * 0.78),
            chassisMat
        );
        frontBody.position.set(this.config.Lf * 0.5, this.config.wheelRadius + 0.12, 0);
        frontBody.castShadow = true;
        this.frontFrame.add(frontBody);

        // Heavy FOPS/ROPS Certified Mining Canopy (Roll Cage)
        const cabin = new THREE.Group();
        cabin.position.set(this.config.Lf * 0.45, this.config.wheelRadius + 0.24, -this.config.bodyWidth * 0.16);
        
        // Steel structural pillars
        const pillarMat = darkSteelMat;
        const pGeo = new THREE.BoxGeometry(0.03, 0.38, 0.03);
        const p1 = new THREE.Mesh(pGeo, pillarMat); p1.position.set(0.12, 0.19, 0.12);
        const p2 = new THREE.Mesh(pGeo, pillarMat); p2.position.set(-0.12, 0.19, 0.12);
        const p3 = new THREE.Mesh(pGeo, pillarMat); p3.position.set(0.12, 0.19, -0.12);
        const p4 = new THREE.Mesh(pGeo, pillarMat); p4.position.set(-0.12, 0.19, -0.12);
        
        // Overhead Heavy Steel Impact Roof
        const canopyRoof = new THREE.Mesh(
            new THREE.BoxGeometry(0.32, 0.03, 0.32),
            darkSteelMat
        );
        canopyRoof.position.y = 0.38;
        
        // Internal Operator Seat
        const seat = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.22, 0.18), darkSteelMat);
        seat.position.y = 0.11;
        cabin.add(p1, p2, p3, p4, canopyRoof, seat);
        this.frontFrame.add(cabin);

        // 3D LiDAR Sensor Mount (Calibrated Positioning)
        // Positioned centrally above cabin FOPS roof for unobstructed 360° horizon
        this.lidarMount = new THREE.Group();
        this.lidarMount.position.set(this.config.Lf * 0.45, this.config.wheelRadius + 0.65, -this.config.bodyWidth * 0.16);
        
        const lidarBase = new THREE.Mesh(
            new THREE.CylinderGeometry(0.04, 0.04, 0.04, 16),
            darkSteelMat
        );
        this.lidarHead = new THREE.Mesh(
            new THREE.CylinderGeometry(0.035, 0.035, 0.045, 16),
            new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.3, metalness: 0.8 })
        );
        this.lidarHead.position.y = 0.035;
        this.lidarMount.add(lidarBase, this.lidarHead);
        this.frontFrame.add(this.lidarMount);

        // Secondary Bumper Obstacle Laser Scanner
        this.bumperScanner = new THREE.Mesh(
            new THREE.BoxGeometry(0.05, 0.06, 0.14),
            new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4 })
        );
        this.bumperScanner.position.set(this.config.Lf + 0.05, this.config.wheelRadius + 0.05, 0);
        this.frontFrame.add(this.bumperScanner);

        // Twin Front Work Headlights (Industrial halogen/LED mine illumination)
        const hlGeo = new THREE.BoxGeometry(0.04, 0.06, 0.08);
        const hlMat = new THREE.MeshBasicMaterial({ color: 0xfff2cc });
        const hlL = new THREE.Mesh(hlGeo, hlMat);
        hlL.position.set(this.config.Lf * 0.9, this.config.wheelRadius + 0.18, this.config.bodyWidth * 0.32);
        const hlR = new THREE.Mesh(hlGeo, hlMat);
        hlR.position.set(this.config.Lf * 0.9, this.config.wheelRadius + 0.18, -this.config.bodyWidth * 0.32);
        this.frontFrame.add(hlL, hlR);

        // Directional Work Spotlights casting beam down the drift
        this.headlight = new THREE.SpotLight(0xfff7e6, 3.0, 16, Math.PI / 4.5, 0.45, 1.4);
        this.headlight.position.set(this.config.Lf * 0.9, this.config.wheelRadius + 0.2, 0);
        this.headlightTarget = new THREE.Object3D();
        this.headlightTarget.position.set(this.config.Lf + 6.0, this.config.wheelRadius, 0);
        this.frontFrame.add(this.headlight, this.headlightTarget);
        this.headlight.target = this.headlightTarget;

        // Bucket Boom Arms & Excavation Bucket
        this.boomArm = new THREE.Group();
        this.boomArm.position.set(this.config.Lf * 0.82, this.config.wheelRadius + 0.12, 0);
        
        const armBeam = new THREE.Mesh(
            new THREE.BoxGeometry(this.config.bucketReach * 0.8, 0.06, this.config.bodyWidth * 0.55),
            chassisMat
        );
        armBeam.position.set(this.config.bucketReach * 0.4, 0.03, 0);
        
        // Heavy Rock Bucket with side cutters
        const bucketGeo = new THREE.BoxGeometry(0.36, 0.26, this.config.bodyWidth * 0.94);
        this.bucket = new THREE.Mesh(bucketGeo, bucketSteelMat);
        this.bucket.position.set(this.config.bucketReach * 0.88, 0.04, 0);
        this.bucket.castShadow = true;

        // Coal Muckpile payload inside bucket (visible when loaded)
        const coalMat = new THREE.MeshStandardMaterial({ color: 0x111214, roughness: 0.65, metalness: 0.35, flatShading: true });
        this.bucketCoalPayload = new THREE.Mesh(new THREE.DodecahedronGeometry(0.18, 1), coalMat);
        this.bucketCoalPayload.scale.set(1.2, 0.7, 1.8);
        this.bucketCoalPayload.position.set(0, 0.12, 0);
        this.bucketCoalPayload.visible = false;
        this.bucket.add(this.bucketCoalPayload);

        this.boomArm.add(armBeam, this.bucket);
        this.frontFrame.add(this.boomArm);

        // Front Wheels
        this.frontWheels = [];
        this.createWheelPair(this.frontFrame, this.config.Lf, this.config.trackWidth, tireMat, darkSteelMat, true);

        // 3. REAR FRAME ASSEMBLY
        this.rearFrame = new THREE.Group();
        this.hitchPivot.add(this.rearFrame);

        // Rear Reverse Backup Spotlights (White LED illumination when reversing)
        this.reverseLight = new THREE.SpotLight(0xffffff, 0.0, 14, Math.PI / 4, 0.4, 1.2);
        this.reverseLight.position.set(-this.config.Lr - 0.2, this.config.wheelRadius + 0.25, 0);
        this.reverseLightTarget = new THREE.Object3D();
        this.reverseLightTarget.position.set(-this.config.Lr - 5.0, this.config.wheelRadius, 0);
        this.rearFrame.add(this.reverseLight, this.reverseLightTarget);
        this.reverseLight.target = this.reverseLightTarget;

        // Rear Engine Bay & Counterweight Bumper
        const rearBody = new THREE.Mesh(
            new THREE.BoxGeometry(this.config.Lr * 1.05, 0.26, this.config.bodyWidth * 0.82),
            chassisMat
        );
        rearBody.position.set(-this.config.Lr * 0.52, this.config.wheelRadius + 0.13, 0);
        rearBody.castShadow = true;
        this.rearFrame.add(rearBody);

        // Rear Heavy Steel Counterweight Bumper
        const counterweight = new THREE.Mesh(
            new THREE.BoxGeometry(0.12, 0.24, this.config.bodyWidth * 0.82),
            darkSteelMat
        );
        counterweight.position.set(-this.config.Lr - this.config.rearOverhang * 0.5, this.config.wheelRadius + 0.13, 0);
        this.rearFrame.add(counterweight);

        // Rear Radiator Protection Grille
        const grille = new THREE.Mesh(
            new THREE.BoxGeometry(0.03, 0.16, this.config.bodyWidth * 0.55),
            darkSteelMat
        );
        grille.position.set(-this.config.Lr * 1.05, this.config.wheelRadius + 0.15, 0);
        this.rearFrame.add(grille);

        // Rear Wheels
        this.rearWheels = [];
        this.createWheelPair(this.rearFrame, -this.config.Lr, this.config.trackWidth, tireMat, darkSteelMat, false);

        // 4. DUAL HYDRAULIC STEERING CYLINDERS
        this.setupHydraulicCylinders(darkSteelMat, chromeRodMat);

        // 5. ACTIVE ORIENTED BOUNDING BOX (OBB) SAFETY ENVELOPE
        this.createBoundingSafetyEnvelope();
    }

    createWheelPair(parentGroup, xPos, trackW, tireMat, hubMat, isFront) {
        const wheelGeo = new THREE.CylinderGeometry(this.config.wheelRadius, this.config.wheelRadius, this.config.wheelWidth, 20);
        wheelGeo.rotateX(Math.PI / 2);

        const hubGeo = new THREE.CylinderGeometry(this.config.wheelRadius * 0.5, this.config.wheelRadius * 0.5, this.config.wheelWidth * 1.04, 12);
        hubGeo.rotateX(Math.PI / 2);

        // Left Wheel
        const lGroup = new THREE.Group();
        lGroup.position.set(xPos, this.config.wheelRadius, trackW / 2);
        const lTire = new THREE.Mesh(wheelGeo, tireMat);
        const lHub = new THREE.Mesh(hubGeo, hubMat);
        lTire.castShadow = true;
        lGroup.add(lTire, lHub);
        parentGroup.add(lGroup);

        // Right Wheel
        const rGroup = new THREE.Group();
        rGroup.position.set(xPos, this.config.wheelRadius, -trackW / 2);
        const rTire = new THREE.Mesh(wheelGeo, tireMat);
        const rHub = new THREE.Mesh(hubGeo, hubMat);
        rTire.castShadow = true;
        rGroup.add(rTire, rHub);
        parentGroup.add(rGroup);

        if (isFront) {
            this.frontWheels.push(lGroup, rGroup);
        } else {
            this.rearWheels.push(lGroup, rGroup);
        }
    }

    setupHydraulicCylinders(barrelMat, rodMat) {
        const barrelGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.20, 12);
        barrelGeo.rotateZ(Math.PI / 2);
        const rodGeo = new THREE.CylinderGeometry(0.013, 0.013, 0.18, 12);
        rodGeo.rotateZ(Math.PI / 2);

        // Left Cylinder
        this.leftCylGroup = new THREE.Group();
        this.leftCylGroup.position.set(-0.06, this.config.wheelRadius + 0.10, this.config.bodyWidth * 0.24);
        const lBarrel = new THREE.Mesh(barrelGeo, barrelMat);
        this.leftRod = new THREE.Mesh(rodGeo, rodMat);
        this.leftRod.position.x = 0.09;
        this.leftCylGroup.add(lBarrel, this.leftRod);
        this.rearFrame.add(this.leftCylGroup);

        // Right Cylinder
        this.rightCylGroup = new THREE.Group();
        this.rightCylGroup.position.set(-0.06, this.config.wheelRadius + 0.10, -this.config.bodyWidth * 0.24);
        const rBarrel = new THREE.Mesh(barrelGeo, barrelMat);
        this.rightRod = new THREE.Mesh(rodGeo, rodMat);
        this.rightRod.position.x = 0.09;
        this.rightCylGroup.add(rBarrel, this.rightRod);
        this.rearFrame.add(this.rightCylGroup);
    }

    /**
     * Active Imaginary Bounding Border Box (OBB Safety Envelope).
     * Encompasses total swept outline of vehicle + safety buffer.
     */
    createBoundingSafetyEnvelope() {
        this.envelopeGroup = new THREE.Group();
        this.rootGroup.add(this.envelopeGroup);

        // 8 Corner Vertices forming 3D Box around vehicle footprint
        const m = this.config.safetyMargin;
        const totalW = this.config.bodyWidth + 2 * m;
        const hW = totalW / 2;
        const frontX = this.config.Lf + this.config.bucketReach + m;
        const rearX = -(this.config.Lr + this.config.rearOverhang + m);
        const topY = this.config.wheelRadius + 0.70;
        const botY = 0.02;

        // Line box segments
        const vertices = new Float32Array([
            // Bottom rectangle
            frontX, botY, hW,    rearX, botY, hW,
            rearX, botY, hW,     rearX, botY, -hW,
            rearX, botY, -hW,    frontX, botY, -hW,
            frontX, botY, -hW,   frontX, botY, hW,
            // Top rectangle
            frontX, topY, hW,    rearX, topY, hW,
            rearX, topY, hW,     rearX, topY, -hW,
            rearX, topY, -hW,    frontX, topY, -hW,
            frontX, topY, -hW,   frontX, topY, hW,
            // 4 Vertical Pillars
            frontX, botY, hW,    frontX, topY, hW,
            rearX, botY, hW,     rearX, topY, hW,
            rearX, botY, -hW,    rearX, topY, -hW,
            frontX, botY, -hW,   frontX, topY, -hW
        ]);

        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.BufferAttribute(vertices, 3));
        
        // Technical Engineering Wireframe Style (Clean, Muted Technical White/Amber)
        this.envelopeMat = new THREE.LineBasicMaterial({
            color: 0x94a3b8, // Normal: Muted slate
            transparent: true,
            opacity: 0.75,
            linewidth: 1.5
        });
        this.envelopeWireframe = new THREE.LineSegments(geo, this.envelopeMat);
        this.envelopeGroup.add(this.envelopeWireframe);

        // Ground projected clearance shadow (monochromatic hatched bounds)
        const groundQuadGeo = new THREE.PlaneGeometry(frontX - rearX, totalW);
        groundQuadGeo.rotateX(-Math.PI / 2);
        this.groundClearanceMesh = new THREE.Mesh(
            groundQuadGeo,
            new THREE.MeshBasicMaterial({
                color: 0x64748b,
                transparent: true,
                opacity: 0.12,
                wireframe: true
            })
        );
        this.groundClearanceMesh.position.set((frontX + rearX) / 2, 0.03, 0);
        this.envelopeGroup.add(this.groundClearanceMesh);
    }

    /**
     * Updates kinematics, articulation bending, steering cylinder stroke,
     * reverse backup lights, and bucket articulation.
     */
    updateKinematics(x, z, thetaF, gamma, speed, dt, clearanceWarning = false, isReversing = false, bucketState = 'TRAMMING') {
        this.gamma = Math.max(-this.config.gammaMax, Math.min(this.config.gammaMax, gamma));
        
        // Wheel rotation
        const dAngle = (speed * dt) / this.config.wheelRadius;
        this.wheelRotation += dAngle;
        for (const w of this.frontWheels) {
            w.children[0].rotation.z = -this.wheelRotation;
        }
        for (const w of this.rearWheels) {
            w.children[0].rotation.z = -this.wheelRotation;
        }

        // Reverse backup lights
        if (this.reverseLight) {
            this.reverseLight.intensity = isReversing ? 2.8 : 0.0;
        }

        // Bucket Articulation (Loading Coal / Dumping at Ore Pass)
        if (this.boomArm && this.bucket) {
            if (bucketState === 'SCOOPING') {
                this.boomArm.rotation.z = THREE.MathUtils.lerp(this.boomArm.rotation.z, -0.06, 0.1);
                this.bucket.rotation.z = THREE.MathUtils.lerp(this.bucket.rotation.z, 0.25, 0.1);
                if (this.bucketCoalPayload) this.bucketCoalPayload.visible = true;
            } else if (bucketState === 'DUMPING') {
                this.boomArm.rotation.z = THREE.MathUtils.lerp(this.boomArm.rotation.z, 0.32, 0.1);
                this.bucket.rotation.z = THREE.MathUtils.lerp(this.bucket.rotation.z, -0.42, 0.1);
                if (this.bucketCoalPayload) this.bucketCoalPayload.visible = false;
            } else {
                this.boomArm.rotation.z = THREE.MathUtils.lerp(this.boomArm.rotation.z, 0.0, 0.1);
                this.bucket.rotation.z = THREE.MathUtils.lerp(this.bucket.rotation.z, 0.05, 0.1);
            }
        }

        // LiDAR Rotor scan spin
        if (this.lidarHead) {
            this.lidarHead.rotation.y += 10.0 * dt;
        }

        // Hitch position
        const hx = x - this.config.Lf * Math.cos(thetaF);
        const hz = z - this.config.Lf * Math.sin(thetaF);

        this.rootGroup.position.set(hx, 0, hz);
        
        // Orient front and rear frames
        this.frontFrame.rotation.y = -thetaF;
        const thetaR = thetaF - this.gamma;
        this.rearFrame.rotation.y = -thetaR;

        // Orient bounding envelope along mean vehicle heading
        const meanHeading = thetaF - this.gamma * 0.45;
        this.envelopeGroup.rotation.y = -meanHeading;

        // Dynamic Hydraulic Cylinder Stroke (Piston extension in mm)
        const maxStroke = 0.055;
        const normGamma = this.gamma / this.config.gammaMax;
        this.leftRod.position.x = 0.09 + normGamma * maxStroke;
        this.rightRod.position.x = 0.09 - normGamma * maxStroke;

        // Update Bounding Box Warning Color if approaching wall/obstacle
        if (clearanceWarning) {
            this.envelopeMat.color.setHex(0xd97706); // Amber warning
            this.envelopeMat.opacity = 0.95;
            this.groundClearanceMesh.material.color.setHex(0xd97706);
            this.groundClearanceMesh.material.opacity = 0.25;
        } else {
            this.envelopeMat.color.setHex(0x94a3b8); // Safe: Neutral slate
            this.envelopeMat.opacity = 0.70;
            this.groundClearanceMesh.material.color.setHex(0x64748b);
            this.groundClearanceMesh.material.opacity = 0.12;
        }
    }

    getFrontAxleWorldPosition() {
        const wp = new THREE.Vector3();
        this.frontFrame.getWorldPosition(wp);
        return wp;
    }

    getLidarWorldPosition() {
        const wp = new THREE.Vector3();
        this.lidarMount.getWorldPosition(wp);
        return wp;
    }

    /**
     * Returns 2D Oriented Bounding Box polygon vertices in world coordinates
     * for exact collision checking against extruded rock faces.
     */
    getOBBWorldVertices() {
        const m = this.config.safetyMargin;
        const w2 = (this.config.bodyWidth / 2) + m;
        const hx = this.rootGroup.position.x;
        const hz = this.rootGroup.position.z;
        const rot = -this.envelopeGroup.rotation.y;

        const frontX = this.config.Lf + this.config.bucketReach + m;
        const rearX = -(this.config.Lr + this.config.rearOverhang + m);

        const localCorners = [
            { x: frontX, z: w2 },
            { x: frontX, z: -w2 },
            { x: rearX, z: -w2 },
            { x: rearX, z: w2 }
        ];

        return localCorners.map(pt => {
            const wx = hx + pt.x * Math.cos(rot) - pt.z * Math.sin(rot);
            const wz = hz + pt.x * Math.sin(rot) + pt.z * Math.cos(rot);
            return { x: wx, z: wz };
        });
    }
}
