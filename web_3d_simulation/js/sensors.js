/**
 * Industrial LiDAR Sensor Array Simulator for Underground Mining Machines.
 * Simulates roof-mounted 3D scanning LiDAR and bumper safety proximity laser.
 * Uses monochromatic technical visualization (subdued, engineering-grade).
 */

class LidarSensorSimulator {
    constructor(scene, numRays = 48, maxRange = 10.0) {
        this.scene = scene;
        this.numRays = numRays;
        this.maxRange = maxRange;
        this.raycaster = new THREE.Raycaster();
        
        this.nearestDistance = maxRange;
        this.nearestAngle = 0;
        this.hitPoints = []; // 2D/3D points relative to sensor and world

        // Monochromatic Technical Scan Ray Mesh (Subdued Technical Slate-Gray)
        const lineGeo = new THREE.BufferGeometry();
        const positions = new Float32Array(this.numRays * 2 * 3);
        lineGeo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
        
        this.laserLinesMesh = new THREE.LineSegments(
            lineGeo,
            new THREE.LineBasicMaterial({
                color: 0x94a3b8, // Muted slate gray
                transparent: true,
                opacity: 0.35
            })
        );
        this.scene.add(this.laserLinesMesh);

        // Monochromatic Technical Point Cloud Hits (High-contrast technical white/silver)
        const hitGeo = new THREE.BufferGeometry();
        const hitPositions = new Float32Array(this.numRays * 3);
        hitGeo.setAttribute('position', new THREE.BufferAttribute(hitPositions, 3));
        
        this.hitPointsMesh = new THREE.Points(
            hitGeo,
            new THREE.PointsMaterial({
                color: 0xe2e8f0, // Crisp off-white reflection points
                size: 0.10,
                transparent: true,
                opacity: 0.85
            })
        );
        this.scene.add(this.hitPointsMesh);
    }

    /**
     * Executes radial laser raycasting against tunnel rock ribs and hazards.
     * @param {THREE.Vector3} sensorWorldPos World coordinate of roof LiDAR
     * @param {number} heading Vehicle front heading (rad)
     * @param {Array<THREE.Object3D>} collidables Meshes to test for ray intersection
     */
    update(sensorWorldPos, heading, collidables) {
        const linePos = this.laserLinesMesh.geometry.attributes.position.array;
        const hitPos = this.hitPointsMesh.geometry.attributes.position.array;

        this.nearestDistance = this.maxRange;
        this.nearestAngle = 0;
        this.hitPoints = [];

        const dAngle = (2 * Math.PI) / this.numRays;

        for (let i = 0; i < this.numRays; i++) {
            const angle = heading + i * dAngle;
            const dir = new THREE.Vector3(Math.cos(angle), 0, Math.sin(angle)).normalize();

            this.raycaster.set(sensorWorldPos, dir);
            this.raycaster.far = this.maxRange;

            const intersects = this.raycaster.intersectObjects(collidables, false);

            let hitDist = this.maxRange;
            let hitX = sensorWorldPos.x + dir.x * this.maxRange;
            let hitY = sensorWorldPos.y;
            let hitZ = sensorWorldPos.z + dir.z * this.maxRange;

            if (intersects.length > 0) {
                const hit = intersects[0];
                hitDist = hit.distance;
                hitX = hit.point.x;
                hitY = hit.point.y;
                hitZ = hit.point.z;

                if (hitDist < this.nearestDistance) {
                    this.nearestDistance = hitDist;
                    let relAngle = (angle - heading) % (2 * Math.PI);
                    if (relAngle > Math.PI) relAngle -= 2 * Math.PI;
                    if (relAngle < -Math.PI) relAngle += 2 * Math.PI;
                    this.nearestAngle = relAngle;
                }

                // Store relative to sensor for local mapping grid
                const relX = (hitX - sensorWorldPos.x) * Math.cos(-heading) - (hitZ - sensorWorldPos.z) * Math.sin(-heading);
                const relZ = (hitX - sensorWorldPos.x) * Math.sin(-heading) + (hitZ - sensorWorldPos.z) * Math.cos(-heading);
                this.hitPoints.push({
                    worldX: hitX, worldZ: hitZ,
                    relX, relZ,
                    dist: hitDist,
                    angle
                });
            }

            // Update line segment
            const idx6 = i * 6;
            linePos[idx6 + 0] = sensorWorldPos.x;
            linePos[idx6 + 1] = sensorWorldPos.y;
            linePos[idx6 + 2] = sensorWorldPos.z;
            linePos[idx6 + 3] = hitX;
            linePos[idx6 + 4] = hitY;
            linePos[idx6 + 5] = hitZ;

            // Update point cloud dot
            const idx3 = i * 3;
            hitPos[idx3 + 0] = hitX;
            hitPos[idx3 + 1] = hitY;
            hitPos[idx3 + 2] = hitZ;
        }

        this.laserLinesMesh.geometry.attributes.position.needsUpdate = true;
        this.hitPointsMesh.geometry.attributes.position.needsUpdate = true;
    }

    setVisible(visible) {
        this.laserLinesMesh.visible = visible;
        this.hitPointsMesh.visible = visible;
    }
}
