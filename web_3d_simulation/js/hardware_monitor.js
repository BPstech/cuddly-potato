/**
 * Real-Time Code-to-Code and Hardware-to-Hardware Dataflow Monitor.
 * Drives live dynamic I/O telemetry, streaming CAN frames, and physical signal displays for Tab 2.
 */

class RealTimeHardwareMonitor {
    constructor() {
        this.packetCounter = 10420;
        this.canRollingCounter = 0;
        this.canTerminalLogs = [];
        this.maxTerminalLogs = 12;
        this.isPaused = false;
        this.setupEventListeners();
    }

    setupEventListeners() {
        const pauseBtn = document.getElementById('btn-pause-stream');
        if (pauseBtn) {
            pauseBtn.addEventListener('click', () => {
                this.isPaused = !this.isPaused;
                pauseBtn.textContent = this.isPaused ? "▶ Resume Stream" : "⏸ Pause Stream";
            });
        }
    }

    /**
     * Updates all real-time software registers and hardware signal flows.
     * Called at 20-50 Hz from the main animation clock.
     */
    update(telemetry) {
        if (this.isPaused || !telemetry) return;
        this.packetCounter++;

        const act = telemetry.actuatorCmd || {};
        const speed = telemetry.speed || 0.0;
        const gammaDeg = telemetry.gammaDeg || 0.0;
        const gammaRad = telemetry.gamma || 0.0;
        const ey = telemetry.crossTrackError || 0.0;
        const clearance = telemetry.nearestObstacle || 3.0;

        // 1. UPDATE SOFTWARE PIPELINE DATAFLOW (Code -> Code)
        this.updateSoftwarePipeline(speed, gammaDeg, gammaRad, ey, clearance, act);

        // 2. UPDATE PHYSICAL HARDWARE BUS & SIGNALS (Hardware -> Hardware)
        this.updateHardwareSignals(speed, gammaDeg, act);

        // 3. GENERATE LIVE STREAMING J1939 CAN FRAMES IN CONSOLE
        if (this.packetCounter % 3 === 0) {
            this.pushLiveCANMessage(act, speed, gammaDeg);
        }
    }

    updateSoftwarePipeline(speed, gammaDeg, gammaRad, ey, clearance, act) {
        // Module 1: Perception Node
        const elPercClearance = document.getElementById('flow-perc-clearance');
        const elPercRays = document.getElementById('flow-perc-rays');
        const elPercRepulse = document.getElementById('flow-perc-repulse');
        if (elPercClearance) elPercClearance.textContent = `${clearance.toFixed(2)} m`;
        if (elPercRays) elPercRays.textContent = `48 valid / 48 rays`;
        if (elPercRepulse) {
            const rep = clearance < 0.65 ? (0.65 - clearance).toFixed(3) : "0.000";
            elPercRepulse.textContent = `[dx: 0.00, dz: ${rep}]`;
        }

        // Module 2: Memory SLAM & Graph Planner
        const elPlanMem = document.getElementById('flow-plan-mem');
        const elPlanEy = document.getElementById('flow-plan-ey');
        const elPlanShortest = document.getElementById('flow-plan-shortest');
        if (elPlanMem) {
            elPlanMem.textContent = act.shortestPathFound
                ? `${act.memNodesCount} nodes / ${act.memEdgesCount} edges (2 dead-ends pruned)`
                : `${act.memNodesCount || 1} nodes / ${act.memEdgesCount || 0} edges`;
        }
        if (elPlanEy) elPlanEy.textContent = `${ey.toFixed(3)} m`;
        if (elPlanShortest) {
            elPlanShortest.textContent = act.shortestPathFound
                ? `Cost: ${act.memShortestDist}m (Saved: ${act.memDistanceSaved}m)`
                : `Mapping Drift... (${(act.memExploredDist || 0).toFixed(1)}m traveled)`;
            elPlanShortest.style.color = act.shortestPathFound ? '#10b981' : '#94a3b8';
        }

        // Module 3: Model Predictive Controller (MPC)
        const elMpcVcmd = document.getElementById('flow-mpc-vcmd');
        const elMpcGdot = document.getElementById('flow-mpc-gdot');
        const elMpcDuty = document.getElementById('flow-mpc-duty');
        if (elMpcVcmd) elMpcVcmd.textContent = `${(act.vCmd || speed).toFixed(2)} m/s`;
        if (elMpcGdot) elMpcGdot.textContent = `${(act.gammaDotCmd || 0.0).toFixed(3)} rad/s`;
        if (elMpcDuty) elMpcDuty.textContent = `${act.pdcvDuty || 0}%`;

        // Module 4: Behavior Tree & Safety Executive
        const elBtState = document.getElementById('flow-bt-state');
        const elBtHeartbeat = document.getElementById('flow-bt-heartbeat');
        if (elBtState) {
            const phase = act.missionPhase || act.stage || "EXPLORE_1A";
            elBtState.textContent = phase;
            elBtState.style.color = (phase.includes("REV_") || phase.includes("REVERSE")) ? "#f59e0b" : (phase.includes("COAL") ? "#10b981" : "#38bdf8");
        }
        if (elBtHeartbeat) elBtHeartbeat.textContent = `GEAR: ${act.gear || "FORWARD"} | ALBEDO: ${(act.coalAlbedo || 0.32).toFixed(3)}`;
    }

    updateHardwareSignals(speed, gammaDeg, act) {
        // Physical Signal 1: LiDAR Ethernet Stream
        const elHwEth = document.getElementById('hw-eth-pkts');
        if (elHwEth) elHwEth.textContent = `${this.packetCounter} pkts | 1280 B | 20 Hz`;

        // Physical Signal 2: CAN0 J1939 Differential Bus
        const elHwCan = document.getElementById('hw-can-baud');
        if (elHwCan) elHwCan.textContent = `CAN0 @ 250 kbps | Load: 38.4% | ISO 11898`;

        // Physical Signal 3: PWM Proportional Valve Solenoids
        const duty = act.pdcvDuty || 0;
        const currentA = gammaDeg >= 0 ? Math.round(200 + duty * 7.5) : 200;
        const currentB = gammaDeg < 0 ? Math.round(200 + duty * 7.5) : 200;
        const elCoilA = document.getElementById('hw-coil-a');
        const elCoilB = document.getElementById('hw-coil-b');
        const elSpool = document.getElementById('hw-spool-stroke');
        if (elCoilA) elCoilA.textContent = `${currentA} mA`;
        if (elCoilB) elCoilB.textContent = `${currentB} mA`;
        if (elSpool) elSpool.textContent = `${(gammaDeg * 0.12).toFixed(2)} mm`;

        // Physical Signal 4: Hydraulic Fluid Line Pressure
        const elHydPres = document.getElementById('hw-hyd-pres');
        if (elHydPres) elHydPres.textContent = `${act.hydraulicPresBar || 185.0} bar (ISO VG 46)`;

        // Physical Signal 5: Magnetostrictive LVDT Analog Feedback
        const elLvdtL = document.getElementById('hw-lvdt-l');
        const elLvdtR = document.getElementById('hw-lvdt-r');
        const elLvdtmA = document.getElementById('hw-lvdt-ma');
        if (elLvdtL) elLvdtL.textContent = `${act.cylLeftMm || 220.0} mm`;
        if (elLvdtR) elLvdtR.textContent = `${act.cylRightMm || 220.0} mm`;
        if (elLvdtmA) {
            const mA = 4.0 + (act.cylLeftMm / 400.0) * 16.0;
            elLvdtmA.textContent = `${mA.toFixed(2)} mA (4-20mA loop)`;
        }
    }

    pushLiveCANMessage(act, speed, gammaDeg) {
        const consoleEl = document.getElementById('live-can-console');
        if (!consoleEl) return;

        this.canRollingCounter = (this.canRollingCounter + 1) % 16;
        
        // Pack realistic J1939 Hex Frame for 0x18FF50E1
        const speedMms = Math.round(speed * 1000);
        const gammaScaled = Math.round(gammaDeg * 100);
        const byte0 = (speedMms >> 8) & 0xFF;
        const byte1 = speedMms & 0xFF;
        const byte2 = (gammaScaled >> 8) & 0xFF;
        const byte3 = gammaScaled & 0xFF;
        const byte4 = (act.pdcvDuty || 0) & 0xFF;
        const byte5 = 0x01; // Run status
        const byte6 = this.canRollingCounter & 0x0F;
        const byte7 = (byte0 + byte1 + byte2 + byte3 + byte4 + byte5 + byte6) & 0xFF; // CRC8

        const toHex = (b) => b.toString(16).padStart(2, '0').toUpperCase();
        const hexStr = `${toHex(byte0)} ${toHex(byte1)} ${toHex(byte2)} ${toHex(byte3)} ${toHex(byte4)} ${toHex(byte5)} ${toHex(byte6)} ${toHex(byte7)}`;

        const now = new Date();
        const timeStr = `${String(now.getMinutes()).padStart(2,'0')}:${String(now.getSeconds()).padStart(2,'0')}.${String(Math.floor(now.getMilliseconds()/10)).padStart(2,'0')}`;

        // Format J1939 Frame lines
        const gearByte = (act.gear && act.gear.includes("REVERSE")) ? "7E" : "01";
        const line1 = `[${timeStr}] can0 TX 0x18FF50E1 [8] ${hexStr} | v=${(speed).toFixed(2)}m/s gamma=${gammaDeg.toFixed(1)}° duty=${byte4}%`;
        const line2 = `[${timeStr}] can0 TX 0x18F00503 [8] ${gearByte} 00 00 FF FF FF 0F 22 | ETC2_GEAR: ${act.gear || "FWD"} | BUCKET: ${act.bucketAction || "TRAM"}`;

        this.canTerminalLogs.push(line1);
        if (this.packetCounter % 6 === 0) {
            this.canTerminalLogs.push(line2);
        }
        while (this.canTerminalLogs.length > this.maxTerminalLogs) {
            this.canTerminalLogs.shift();
        }

        consoleEl.textContent = this.canTerminalLogs.join('\n');
    }
}
