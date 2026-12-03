/**
 * Monochromatic Tactical Sensor & Path Mapping HUD.
 * Renders real-time 2D local occupancy grid strictly in the VEHICLE'S EGO-CENTRIC FRAME.
 * Heading is always pointing UP (+Forward). Detected rocks, walls, and planned path rotate around vehicle.
 * Also visualizes the active Memory-SLAM shortest return path.
 */

class TacticalMappingHUD {
    constructor(canvasId) {
        this.canvas = document.getElementById(canvasId);
        if (!this.canvas) return;
        this.ctx = this.canvas.getContext('2d');
        this.width = this.canvas.width;
        this.height = this.canvas.height;
        this.scale = 22; // Pixels per meter (~10m forward range)
    }

    /**
     * Renders monochromatic occupancy mapping frame strictly relative to vehicle.
     * @param {Object} vehicle Vehicle instance
     * @param {Array} lidarHitPoints Points detected by LiDAR in world space
     * @param {Array} trajectory Forward planned waypoints in world space
     * @param {Object} telemetry Live telemetry status
     */
    render(vehicle, lidarHitPoints, trajectory, telemetry) {
        if (!this.ctx) return;
        const ctx = this.ctx;
        const w = this.width;
        const h = this.height;

        // 1. Clear background to technical deep matte black
        ctx.fillStyle = '#080a0e';
        ctx.fillRect(0, 0, w, h);

        // Vehicle origin pinned at center horizontally, 75px from bottom
        const originX = w / 2;
        const originY = h - 65;

        // Vehicle current pose in world
        const vx = telemetry.x || 0;
        const vz = telemetry.z || 0;
        const vHeading = telemetry.heading || 0; // Front body heading in world

        // 2. Technical Monochrome Radar / Range Grid
        ctx.strokeStyle = '#181e26';
        ctx.lineWidth = 1;

        // Range rings (2m, 4m, 6m, 8m forward)
        [2, 4, 6, 8].forEach(r => {
            const radPx = r * this.scale;
            ctx.beginPath();
            ctx.arc(originX, originY, radPx, Math.PI, 2 * Math.PI);
            ctx.stroke();

            ctx.fillStyle = '#3e4956';
            ctx.font = '9px monospace';
            ctx.fillText(`${r}m`, originX + radPx - 18, originY - 4);
        });

        // Azimuth Guide Rays
        ctx.beginPath();
        ctx.moveTo(originX, originY); ctx.lineTo(originX, 10); // Centerline (Straight ahead)
        ctx.moveTo(originX, originY); ctx.lineTo(originX - 90, 20); // 30 deg left
        ctx.moveTo(originX, originY); ctx.lineTo(originX + 90, 20); // 30 deg right
        ctx.stroke();

        // 3. Render Projected Path Corridor Spline (Transformed to Vehicle Ego-Frame)
        if (trajectory && trajectory.length > 0) {
            const isShortestReturn = (telemetry.missionPhase === 'REV_HAUL_CHUTE');
            ctx.strokeStyle = isShortestReturn ? '#10b981' : '#e2e8f0'; // Glowing emerald if shortest return path!
            ctx.lineWidth = isShortestReturn ? 2.5 : 2.0;
            ctx.setLineDash(isShortestReturn ? [6, 3] : [4, 4]);
            ctx.beginPath();

            let firstPt = true;
            for (let i = 0; i < trajectory.length; i++) {
                const wp = trajectory[i];
                const dx = wp.x - vx;
                const dz = wp.z - vz;

                // Rotate into vehicle-relative frame (Heading UP)
                const localForward = dx * Math.cos(vHeading) + dz * Math.sin(vHeading);
                const localLateral = -dx * Math.sin(vHeading) + dz * Math.cos(vHeading);

                // Only draw points within radar view
                if (localForward >= -3.0 && localForward <= 11.0) {
                    const px = originX + localLateral * this.scale;
                    const py = originY - localForward * this.scale;

                    if (firstPt) {
                        ctx.moveTo(px, py);
                        firstPt = false;
                    } else {
                        ctx.lineTo(px, py);
                    }
                }
            }
            ctx.stroke();
            ctx.setLineDash([]);
        }

        // 4. Render Detected Rock Walls & Hazards (Transformed to Vehicle Ego-Frame)
        if (lidarHitPoints && lidarHitPoints.length > 0) {
            ctx.fillStyle = '#cbd5e1'; // Monochromatic reflection points
            for (const pt of lidarHitPoints) {
                const dx = pt.worldX - vx;
                const dz = pt.worldZ - vz;

                const localForward = dx * Math.cos(vHeading) + dz * Math.sin(vHeading);
                const localLateral = -dx * Math.sin(vHeading) + dz * Math.cos(vHeading);

                const px = originX + localLateral * this.scale;
                const py = originY - localForward * this.scale;

                if (px >= 0 && px <= w && py >= 0 && py <= h) {
                    ctx.beginPath();
                    ctx.arc(px, py, 2.2, 0, 2 * Math.PI);
                    ctx.fill();
                }
            }
        }

        // 5. Render Fixed Ego Vehicle Footprint & Active Bounding Border Box
        const m = vehicle.config.safetyMargin;
        const boxW = (vehicle.config.bodyWidth + 2 * m) * this.scale;
        const boxL = (vehicle.config.Lf + vehicle.config.bucketReach + vehicle.config.Lr + vehicle.config.rearOverhang + 2 * m) * this.scale;

        ctx.save();
        ctx.translate(originX, originY);

        // Draw Imaginary Bounding Border Box
        ctx.strokeStyle = telemetry.clearanceWarning ? '#d97706' : '#94a3b8';
        ctx.lineWidth = 1.5;
        ctx.strokeRect(-boxW / 2, -boxL * 0.65, boxW, boxL);

        // Reticle Corner Accents
        const cLen = 6;
        ctx.strokeStyle = '#ffffff';
        ctx.beginPath();
        ctx.moveTo(-boxW/2, -boxL*0.65 + cLen); ctx.lineTo(-boxW/2, -boxL*0.65); ctx.lineTo(-boxW/2 + cLen, -boxL*0.65);
        ctx.moveTo(boxW/2, -boxL*0.65 + cLen); ctx.lineTo(boxW/2, -boxL*0.65); ctx.lineTo(boxW/2 - cLen, -boxL*0.65);
        ctx.stroke();

        // Vehicle Chassis
        ctx.fillStyle = '#1e242d';
        ctx.fillRect(-boxW * 0.38, -boxL * 0.55, boxW * 0.76, boxL * 0.85);

        // Bucket Front Edge
        ctx.fillStyle = '#475569';
        ctx.fillRect(-boxW * 0.44, -boxL * 0.62, boxW * 0.88, boxL * 0.12);

        // Central Articulation Pivot Dot
        ctx.fillStyle = '#cbd5e1';
        ctx.beginPath();
        ctx.arc(0, 0, 3, 0, 2 * Math.PI);
        ctx.fill();

        ctx.restore();

        // 6. Header Overlays
        ctx.fillStyle = '#94a3b8';
        ctx.font = '9px monospace';
        ctx.fillText("EGO-CENTRIC RADAR (BASE_LINK)", 8, 16);
        ctx.fillText(`CLEARANCE: ${telemetry.nearestObstacle ? telemetry.nearestObstacle.toFixed(2) + 'm' : 'NOMINAL'}`, 8, 28);

        // Show Gear & Coal Detection Index
        const gearText = telemetry.gear || "FORWARD";
        ctx.fillStyle = gearText.includes("REVERSE") ? '#f59e0b' : '#38bdf8';
        ctx.fillText(`GEAR: ${gearText}`, w - 110, 16);

        if (telemetry.coalDetected) {
            ctx.fillStyle = '#10b981';
            ctx.fillText(`COAL: ${telemetry.coalConfidence}% MATCH`, w - 110, 28);
        } else {
            ctx.fillStyle = '#64748b';
            ctx.fillText(`COAL: SEARCHING`, w - 110, 28);
        }

        // 7. Memory SLAM Map Status Footer
        if (telemetry.shortestPathFound) {
            ctx.fillStyle = '#10b981';
            ctx.font = '9px monospace';
            ctx.fillText(`● SHORTEST PATH ACTIVE (${(telemetry.memDistanceSaved || 0).toFixed(1)}m SAVED)`, 8, h - 8);
        } else {
            ctx.fillStyle = '#06b6d4';
            ctx.font = '9px monospace';
            ctx.fillText(`● MEM SLAM: ${telemetry.memNodesCount || 1} NODES LOGGED`, 8, h - 8);
        }
    }
}
