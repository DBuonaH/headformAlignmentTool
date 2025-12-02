(function () {
    /* --------------------------
       BASIC LOGGING
    --------------------------- */
    const consoleDiv = document.getElementById("console");
    const MAX_LOG_LINES = 400;

    function log(msg, type = "info") {
        const t = new Date().toLocaleTimeString();
        const line = document.createElement("div");
        line.className = type;
        line.innerHTML = `<span class="timestamp">[${t}]</span> ${msg}`;
        consoleDiv.appendChild(line);
        while (consoleDiv.childElementCount > MAX_LOG_LINES) {
            consoleDiv.removeChild(consoleDiv.firstChild);
        }
        consoleDiv.scrollTop = consoleDiv.scrollHeight;
    }

    /* --------------------------
       DOM ELEMENTS
    --------------------------- */
    const connectBtn = document.getElementById("connectBtn");
    const disconnectBtn = document.getElementById("disconnectBtn");
    const startBtn = document.getElementById("startBtn");
    const stopBtn = document.getElementById("stopBtn");
    const setGhostBtn = document.getElementById("setGhostBtn");
    const calibrateBtn = document.getElementById("calibrateBtn");

    const batteryFill = document.getElementById("batteryFill");
    const batteryText = document.getElementById("batteryText");

    const statusDiv = document.getElementById("status");
    const angleValueEl = document.getElementById("angleValue");
    const rollValEl = document.getElementById("rollVal");
    const pitchValEl = document.getElementById("pitchVal");
    const yawValEl = document.getElementById("yawVal");

    const toleranceSlider = document.getElementById("toleranceSlider");
    const toleranceLabel = document.getElementById("toleranceLabel");

    const stepFileInput = document.getElementById("stepFileInput");
    const impactList = document.getElementById("impactList");

    const ghostOpacityInput = document.getElementById("ghostOpacity");
    const ghostOpacityVal = document.getElementById("ghostOpacityVal");

    const alignRollInput = document.getElementById("alignRoll");
    const alignPitchInput = document.getElementById("alignPitch");
    const alignYawInput = document.getElementById("alignYaw");
    const alignRollVal = document.getElementById("alignRollVal");
    const alignPitchVal = document.getElementById("alignPitchVal");
    const alignYawVal = document.getElementById("alignYawVal");

    const viewFrontBtn = document.getElementById("viewFrontBtn");
    const viewSideBtn = document.getElementById("viewSideBtn");
    const viewTopBtn = document.getElementById("viewTopBtn");
    const viewIsoBtn = document.getElementById("viewIsoBtn");

    const showGridCheckbox = document.getElementById("showGrid");
    const showAxesCheckbox = document.getElementById("showAxes");
    const showLiveCheckbox = document.getElementById("showLive");
    const showGhostCheckbox = document.getElementById("showGhost");

    const themeToggleBtn = document.getElementById("themeToggleBtn");

    // Resizable layout elements
    const sidebar = document.getElementById("sidebar");
    const sidebarMain = document.getElementById("sidebarMain");
    const sidebarBottom = document.getElementById("sidebarBottom");
    const sidebarSplitter = document.getElementById("sidebarSplitter");
    const treeConsoleSplitter = document.getElementById("treeConsoleSplitter");

    let isConnected = false;
    let isMeasuring = false;
    let tolerance = parseFloat(toleranceSlider.value);

    function setStatus(connected) {
        isConnected = connected;
        if (connected) {
            statusDiv.textContent = "CONNECTED";
            statusDiv.className = "status connected";
        } else {
            statusDiv.textContent = "DISCONNECTED";
            statusDiv.className = "status disconnected";
        }
        updateButtons();
    }

    function updateButtons() {
        connectBtn.disabled = isConnected;
        disconnectBtn.disabled = !isConnected;
        startBtn.disabled = !isConnected || isMeasuring;
        stopBtn.disabled = !isConnected || !isMeasuring;
        setGhostBtn.disabled = !isConnected || !isMeasuring;
        calibrateBtn.disabled = !isConnected;
    }

    toleranceSlider.addEventListener("input", () => {
        tolerance = parseFloat(toleranceSlider.value);
        toleranceLabel.textContent = `±${tolerance.toFixed(1)}°`;
    });

    /* --------------------------
       BASIC MATH HELPERS
    --------------------------- */
    function normalizeVec(v) {
        const len = Math.hypot(v[0], v[1], v[2]) || 1;
        return [v[0] / len, v[1] / len, v[2] / len];
    }

    function dotVec(a, b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    function crossVec(a, b) {
        return [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]
        ];
    }

    function normalizeQuat(q) {
        const len = Math.hypot(q.w, q.x, q.y, q.z) || 1;
        return { w: q.w / len, x: q.x / len, y: q.y / len, z: q.z / len };
    }

    function quatMultiply(a, b) {
        return {
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
        };
    }

    function quatInverse(q) {
        const n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        if (!n) return { w: 1, x: 0, y: 0, z: 0 };
        return { w: q.w / n, x: -q.x / n, y: -q.y / n, z: -q.z / n };
    }

    function quatAngleDeg(a, b) {
        a = normalizeQuat(a);
        b = normalizeQuat(b);
        let d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
        d = Math.max(-1, Math.min(1, d));
        const angleRad = 2 * Math.acos(Math.abs(d));
        return angleRad * 180 / Math.PI;
    }

    function quatToEulerZYX(q) {
        const { w, x, y, z } = q;

        const sinr_cosp = 2 * (w * x + y * z);
        const cosr_cosp = 1 - 2 * (x * x + y * y);
        const roll = Math.atan2(sinr_cosp, cosr_cosp);

        const sinp = 2 * (w * y - z * x);
        let pitch;
        if (Math.abs(sinp) >= 1) pitch = Math.sign(sinp) * Math.PI / 2;
        else pitch = Math.asin(sinp);

        const siny_cosp = 2 * (w * z + x * y);
        const cosy_cosp = 1 - 2 * (y * y + z * z);
        const yaw = Math.atan2(siny_cosp, cosy_cosp);

        return { roll, pitch, yaw };
    }

    function eulerZYXToQuat(roll, pitch, yaw) {
        const cy = Math.cos(yaw * 0.5);
        const sy = Math.sin(yaw * 0.5);
        const cp = Math.cos(pitch * 0.5);
        const sp = Math.sin(pitch * 0.5);
        const cr = Math.cos(roll * 0.5);
        const sr = Math.sin(roll * 0.5);

        return {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy
        };
    }

    function degToRad(d) { return d * Math.PI / 180; }
    function radToDeg(r) { return r * 180 / Math.PI; }

    function smoothQuat(prev, current, alpha) {
        const q = {
            w: (1 - alpha) * prev.w + alpha * current.w,
            x: (1 - alpha) * prev.x + alpha * current.x,
            y: (1 - alpha) * prev.y + alpha * current.y,
            z: (1 - alpha) * prev.z + alpha * current.z
        };
        return normalizeQuat(q);
    }

    function rotationMatrixToQuat(m) {
        const m00 = m[0], m01 = m[1], m02 = m[2];
        const m10 = m[3], m11 = m[4], m12 = m[5];
        const m20 = m[6], m21 = m[7], m22 = m[8];

        const trace = m00 + m11 + m22;
        let w, x, y, z;

        if (trace > 0) {
            const s = Math.sqrt(trace + 1.0) * 2;
            w = 0.25 * s;
            x = (m21 - m12) / s;
            y = (m02 - m20) / s;
            z = (m10 - m01) / s;
        } else if (m00 > m11 && m00 > m22) {
            const s = Math.sqrt(1.0 + m00 - m11 - m22) * 2;
            w = (m21 - m12) / s;
            x = 0.25 * s;
            y = (m01 + m10) / s;
            z = (m02 + m20) / s;
        } else if (m11 > m22) {
            const s = Math.sqrt(1.0 + m11 - m00 - m22) * 2;
            w = (m02 - m20) / s;
            x = (m01 + m10) / s;
            y = 0.25 * s;
            z = (m12 + m21) / s;
        } else {
            const s = Math.sqrt(1.0 + m22 - m00 - m11) * 2;
            w = (m10 - m01) / s;
            x = (m02 + m20) / s;
            y = (m12 + m21) / s;
            z = 0.25 * s;
        }
        return normalizeQuat({ w, x, y, z });
    }

    /* --------------------------
       ORIENTATION STATE (HFCS)
       +Z up, +Y forward, +X right
    --------------------------- */
    let liveQuatRaw = { w: 1, x: 0, y: 0, z: 0 };
    let liveQuatFiltered = { w: 1, x: 0, y: 0, z: 0 };
    let calibrationOffsetQuat = { w: 1, x: 0, y: 0, z: 0 };
    let liveQuat = { w: 1, x: 0, y: 0, z: 0 };

    let ghostBaseQuat = { w: 1, x: 0, y: 0, z: 0 };
    let ghostAlignEulerDeg = { roll: 0, pitch: 0, yaw: 0 };
    let ghostQuat = { w: 1, x: 0, y: 0, z: 0 };

    function updateGhostQuat() {
        const r = degToRad(ghostAlignEulerDeg.roll);
        const p = degToRad(ghostAlignEulerDeg.pitch);
        const y = degToRad(ghostAlignEulerDeg.yaw);
        const alignQ = eulerZYXToQuat(r, p, y);
        ghostQuat = normalizeQuat(quatMultiply(alignQ, ghostBaseQuat));
    }

    /* --------------------------
       BLUETOOTH (Movella / Xsens DOT)
    --------------------------- */
    const MEAS_SVC = "15172000-4947-11e9-8646-d663bd873d93";
    const CTRL_CHAR = "15172001-4947-11e9-8646-d663bd873d93";
    const SHORT_CHAR = "15172004-4947-11e9-8646-d663bd873d93";
    const BATT_SVC = "15173000-4947-11e9-8646-d663bd873d93";
    const BATT_CHAR = "15173001-4947-11e9-8646-d663bd873d93";

    let device = null;
    let server = null;
    let measService = null;
    let ctrlCharacteristic = null;
    let shortCharacteristic = null;
    let battCharacteristic = null;
    let batteryInterval = null;

    async function connectDot() {
        try {
            if (!navigator.bluetooth) {
                log("Web Bluetooth not supported in this browser", "error");
                return;
            }

            log("Requesting Movella/Xsens DOT…");
            device = await navigator.bluetooth.requestDevice({
                filters: [
                    { namePrefix: "Xsens" },
                    { namePrefix: "Movella" }
                ],
                optionalServices: [MEAS_SVC, BATT_SVC]
            });

            device.addEventListener("gattserverdisconnected", () => {
                log("Device disconnected", "warning");
                isMeasuring = false;
                if (batteryInterval) {
                    clearInterval(batteryInterval);
                    batteryInterval = null;
                }
                setStatus(false);
                updateBatteryGauge(null);
            });

            log("Connecting to GATT server…");
            server = await device.gatt.connect();

            log("Getting measurement service…");
            measService = await server.getPrimaryService(MEAS_SVC);

            log("Getting control characteristic…");
            ctrlCharacteristic = await measService.getCharacteristic(CTRL_CHAR);

            log("Getting SHORT payload characteristic…");
            shortCharacteristic = await measService.getCharacteristic(SHORT_CHAR);

            log("Getting battery service…");
            const battSvc = await server.getPrimaryService(BATT_SVC);
            log("Getting battery characteristic…");
            battCharacteristic = await battSvc.getCharacteristic(BATT_CHAR);

            log("Connected to " + device.name, "success");
            setStatus(true);

            // Read battery immediately and then every 30 seconds
            await readBattery();
            batteryInterval = setInterval(() => {
                readBattery();
            }, 30000);
        } catch (err) {
            log("Connect error: " + err.message, "error");
            setStatus(false);
            updateBatteryGauge(null);
        }
    }

    async function disconnectDot() {
        try {
            if (isMeasuring && ctrlCharacteristic) {
                await stopMeasurement();
            }
            if (batteryInterval) {
                clearInterval(batteryInterval);
                batteryInterval = null;
            }
            if (device && device.gatt && device.gatt.connected) {
                device.gatt.disconnect();
                log("Disconnected from DOT", "warning");
            }
        } catch (err) {
            log("Disconnect error: " + err.message, "error");
        } finally {
            isMeasuring = false;
            setStatus(false);
            updateBatteryGauge(null);
        }
    }

    function updateBatteryGauge(percent) {
        if (percent === null || percent === undefined) {
            batteryFill.style.width = "0%";
            batteryFill.className = "battery-fill";
            batteryText.textContent = "--";
            return;
        }

        batteryFill.style.width = percent + "%";
        batteryText.textContent = percent + "%";

        // Update color based on level
        batteryFill.className = "battery-fill";
        if (percent <= 20) {
            batteryFill.classList.add("low");
        } else if (percent <= 50) {
            batteryFill.classList.add("medium");
        } else {
            batteryFill.classList.add("high");
        }
    }

    async function readBattery() {
        try {
            if (!battCharacteristic) {
                log("Battery characteristic not ready", "error");
                return;
            }
            const v = await battCharacteristic.readValue();
            const pct = v.getUint8(0);
            updateBatteryGauge(pct);
            log("Battery: " + pct + "%", "info");
        } catch (err) {
            log("Battery read error: " + err.message, "error");
            updateBatteryGauge(null);
        }
    }

    async function startMeasurement() {
        try {
            if (!shortCharacteristic || !ctrlCharacteristic) {
                log("Measurement not ready (no characteristic)", "error");
                return;
            }

            log("Starting notifications on SHORT payload…");
            await shortCharacteristic.startNotifications();
            shortCharacteristic.addEventListener("characteristicvaluechanged", onMeasurement);

            log("Sending start command (payload 5 = quaternion)…");
            const cmd = new Uint8Array([1, 1, 5]);
            await ctrlCharacteristic.writeValue(cmd);

            isMeasuring = true;
            updateButtons();
            log("Measurement started", "success");
        } catch (err) {
            log("Start measurement error: " + err.message, "error");
        }
    }

    async function stopMeasurement() {
        try {
            if (!shortCharacteristic || !ctrlCharacteristic) return;

            log("Sending stop command…");
            const cmd = new Uint8Array([1, 0, 0]);
            await ctrlCharacteristic.writeValue(cmd);

            await shortCharacteristic.stopNotifications();
            shortCharacteristic.removeEventListener("characteristicvaluechanged", onMeasurement);

            isMeasuring = false;
            updateButtons();
            log("Measurement stopped", "warning");
        } catch (err) {
            log("Stop measurement error: " + err.message, "error");
        }
    }

    function onMeasurement(event) {
        const dv = event.target.value;
        if (dv.byteLength !== 20) {
            log("Unexpected packet size: " + dv.byteLength, "warning");
            return;
        }

        const w = dv.getFloat32(4, true);
        const x = dv.getFloat32(8, true);
        const y = dv.getFloat32(12, true);
        const z = dv.getFloat32(16, true);

        liveQuatRaw = normalizeQuat({ w, x, y, z });

        const alpha = 0.08;
        liveQuatFiltered = smoothQuat(liveQuatFiltered, liveQuatRaw, alpha);

        const corrected = quatMultiply(calibrationOffsetQuat, liveQuatFiltered);
        liveQuat = normalizeQuat(corrected);

        let errDeg = quatAngleDeg(liveQuat, ghostQuat);
        const deadband = 0.2;
        if (Math.abs(errDeg) < deadband) errDeg = 0;
        angleValueEl.textContent = errDeg.toFixed(2) + "°";

        const rel = quatMultiply(quatInverse(ghostQuat), liveQuat);
        const e = quatToEulerZYX(rel);
        let rollDeg = radToDeg(e.roll);
        let pitchDeg = radToDeg(e.pitch);
        let yawDeg = radToDeg(e.yaw);

        const axisDeadband = 0.2;
        if (Math.abs(rollDeg) < axisDeadband) rollDeg = 0;
        if (Math.abs(pitchDeg) < axisDeadband) pitchDeg = 0;
        if (Math.abs(yawDeg) < axisDeadband) yawDeg = 0;

        rollValEl.textContent = rollDeg.toFixed(2) + "°";
        pitchValEl.textContent = pitchDeg.toFixed(2) + "°";
        yawValEl.textContent = yawDeg.toFixed(2) + "°";
    }

    function setGhostFromCurrent() {
        ghostBaseQuat = { ...liveQuat };
        updateGhostQuat();
        log("Ghost orientation set from current live orientation", "success");
    }

    function calibrateZero() {
        calibrationOffsetQuat = quatInverse(liveQuatRaw);
        log("Zero calibrated from current orientation", "success");
    }

    /* --------------------------
       THREE.JS VIEWER (Z-up, +Y into screen in front view)
    --------------------------- */
    let renderer = null;
    let scene = null;
    let camera = null;
    let liveMesh = null;
    let ghostMesh = null;
    let occtModule = null;
    let gridHelper = null;
    let axesHelper = null;
    let updateSceneBackground = null;

    const orbitState = {
        yaw: 0,        // 0 → camera at -Y
        pitch: 0,
        distance: 5,
        zoom: 1.0,     // zoom factor for orthographic camera
        target: new THREE.Vector3(0, 0, 0),
        isDragging: false,
        dragMode: "rotate",
        lastX: 0,
        lastY: 0
    };

    // Camera animation state
    let cameraAnimation = {
        active: false,
        startYaw: 0,
        startPitch: 0,
        targetYaw: 0,
        targetPitch: 0,
        startTime: 0,
        duration: 600  // milliseconds
    };

    // Easing function for smooth animation (ease-in-out)
    function easeInOutCubic(t) {
        return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
    }

    // Normalize angle to [-PI, PI] range
    function normalizeAngle(angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    // Find shortest rotation path between two angles
    function shortestAnglePath(from, to) {
        const diff = normalizeAngle(to - from);
        return from + diff;
    }

    function updateCameraFromOrbit() {
        if (!camera) return;
        const { yaw, pitch, distance, target } = orbitState;

        const cosPitch = Math.cos(pitch);
        const sinPitch = Math.sin(pitch);
        const cosYaw = Math.cos(yaw);
        const sinYaw = Math.sin(yaw);

        // Front (yaw=0): camera at (0, -distance, 0), +Y into screen
        const x = target.x + distance * cosPitch * sinYaw;
        const z = target.z + distance * sinPitch;
        const y = target.y - distance * cosPitch * cosYaw;

        camera.position.set(x, y, z);
        camera.lookAt(target);
    }

    function setPresetView(view) {
        const maxPitch = Math.PI / 2 - 0.01;
        let targetYaw, targetPitch;

        if (view === "front") {
            targetYaw = 0;
            targetPitch = 0;
        } else if (view === "side") {
            targetYaw = Math.PI / 2;  // from +X
            targetPitch = 0;
        } else if (view === "top") {
            targetYaw = 0;
            targetPitch = maxPitch;   // from +Z down
        } else if (view === "iso") {
            // Isometric: 45° yaw, ~35.26° pitch (arctan(1/sqrt(2)))
            targetYaw = Math.PI / 4;       // 45°
            targetPitch = Math.atan(1 / Math.sqrt(2));  // ~35.26°
        }

        // Start camera animation
        cameraAnimation.active = true;
        cameraAnimation.startYaw = orbitState.yaw;
        cameraAnimation.startPitch = orbitState.pitch;
        cameraAnimation.targetYaw = shortestAnglePath(orbitState.yaw, targetYaw);
        cameraAnimation.targetPitch = targetPitch;
        cameraAnimation.startTime = performance.now();
    }

    function initThree() {
        if (typeof THREE === "undefined") {
            log("Three.js not loaded – 3D viewer disabled", "warning");
            return;
        }

        const container = document.getElementById("threeContainer");
        const width = container.clientWidth || 600;
        const height = container.clientHeight || 400;

        try {
            if (THREE.Object3D && THREE.Object3D.DefaultUp) {
                THREE.Object3D.DefaultUp.set(0, 0, 1);
            } else {
                log("THREE.Object3D.DefaultUp not available – using camera.up only", "warning");
            }
        } catch (e) {
            log("Failed to set DefaultUp: " + e.message, "warning");
        }

        renderer = new THREE.WebGLRenderer({
            antialias: true,
            powerPreference: "high-performance",
            preserveDrawingBuffer: false,
            alpha: false
        });
        renderer.setSize(width, height);
        // Limit pixel ratio to 2 to prevent memory issues on high-DPI displays
        renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
        container.appendChild(renderer.domElement);

        scene = new THREE.Scene();

        // Create gradient background function
        updateSceneBackground = function() {
            if (!scene) return;
            const isLightMode = document.body.classList.contains('light-mode');
            const canvas = document.createElement('canvas');
            canvas.width = 2;
            canvas.height = 256;
            const ctx = canvas.getContext('2d');
            const gradient = ctx.createLinearGradient(0, 0, 0, 256);

            if (isLightMode) {
                // Light mode: light grey at top to very dark grey at bottom
                gradient.addColorStop(0, '#c0c0c0');  // Light grey at top
                gradient.addColorStop(1, '#3a3a3a');  // Very dark grey at bottom
            } else {
                // Dark mode: very dark gradient
                gradient.addColorStop(0, '#0f0f0f');  // Very dark grey at top
                gradient.addColorStop(1, '#000000');  // Pure black at bottom
            }

            ctx.fillStyle = gradient;
            ctx.fillRect(0, 0, 2, 256);

            const texture = new THREE.CanvasTexture(canvas);
            scene.background = texture;
        };

        updateSceneBackground();

        // Orthographic camera instead of perspective
        const aspect = width / height;
        const frustumSize = 3;
        camera = new THREE.OrthographicCamera(
            frustumSize * aspect / -2,
            frustumSize * aspect / 2,
            frustumSize / 2,
            frustumSize / -2,
            0.1,
            100
        );
        camera.up.set(0, 0, 1); // Z-up

        orbitState.distance = 5;
        orbitState.yaw = 0;
        orbitState.pitch = 0;
        orbitState.target.set(0, 0, 0);
        updateCameraFromOrbit();

        const ambient = new THREE.AmbientLight(0xffffff, 0.6);
        scene.add(ambient);

        const dlight = new THREE.DirectionalLight(0xffffff, 0.8);
        dlight.position.set(4, -4, 6);
        scene.add(dlight);

        axesHelper = new THREE.AxesHelper(1.5);
        scene.add(axesHelper);

        // Grid in XY plane
        gridHelper = new THREE.GridHelper(4, 8);
        gridHelper.rotation.x = Math.PI / 2;
        gridHelper.position.z = -1.5;
        scene.add(gridHelper);

        const baseGeom = new THREE.BoxGeometry(1, 1, 1);

        liveMesh = new THREE.Mesh(
            baseGeom.clone(),
            new THREE.MeshPhongMaterial({
                color: 0xaaaaaa,
                shininess: 40
            })
        );

        // Add edges to live mesh
        const liveEdges = new THREE.EdgesGeometry(baseGeom.clone());
        const liveEdgesMesh = new THREE.LineSegments(
            liveEdges,
            new THREE.LineBasicMaterial({ color: 0x000000, linewidth: 1 })
        );
        liveMesh.add(liveEdgesMesh);

        ghostMesh = new THREE.Mesh(
            baseGeom.clone(),
            new THREE.MeshPhongMaterial({
                color: 0xff0000,
                wireframe: false,
                transparent: true,
                opacity: parseFloat(ghostOpacityInput.value),
                shininess: 40,
                side: THREE.DoubleSide
            })
        );

        // Add edges to ghost mesh
        const ghostEdges = new THREE.EdgesGeometry(baseGeom.clone());
        const ghostEdgesMesh = new THREE.LineSegments(
            ghostEdges,
            new THREE.LineBasicMaterial({ color: 0x000000, linewidth: 1, transparent: true, opacity: 0.6 })
        );
        ghostMesh.add(ghostEdgesMesh);

        scene.add(ghostMesh);
        scene.add(liveMesh);

        setupOrbitMouseControls(container);

        window.addEventListener("resize", onWindowResize);
        animate();

        log("Three.js scene initialized (HFCS: X right, Y forward, Z up)", "success");
    }

    function onWindowResize() {
        if (!renderer || !camera || !scene) return;
        const container = document.getElementById("threeContainer");
        const width = container.clientWidth || 600;
        const height = container.clientHeight || 400;

        // Update orthographic camera frustum
        const aspect = width / height;
        const frustumSize = 3;
        camera.left = frustumSize * aspect / -2;
        camera.right = frustumSize * aspect / 2;
        camera.top = frustumSize / 2;
        camera.bottom = frustumSize / -2;
        camera.updateProjectionMatrix();
        renderer.setSize(width, height);
    }

    function setupOrbitMouseControls(container) {
        const ROTATE_SPEED = 0.005;
        const PAN_SPEED = 0.005;
        const ZOOM_FACTOR = 0.1;

        function getPointerPosition(e) {
            if (e.touches && e.touches.length > 0) {
                return { x: e.touches[0].clientX, y: e.touches[0].clientY };
            }
            return { x: e.clientX, y: e.clientY };
        }

        function onPointerDown(e) {
            e.preventDefault();
            container.classList.add("dragging");
            orbitState.isDragging = true;
            const pos = getPointerPosition(e);
            orbitState.lastX = pos.x;
            orbitState.lastY = pos.y;

            // Touch or left mouse button = rotate, right mouse = pan
            if (e.touches || e.button === 0) {
                orbitState.dragMode = "rotate";
            } else {
                orbitState.dragMode = "pan";
            }
        }

        function onPointerMove(e) {
            if (!orbitState.isDragging) return;
            const pos = getPointerPosition(e);
            const dx = pos.x - orbitState.lastX;
            const dy = pos.y - orbitState.lastY;
            orbitState.lastX = pos.x;
            orbitState.lastY = pos.y;

            if (orbitState.dragMode === "rotate") {
                orbitState.yaw -= dx * ROTATE_SPEED;
                orbitState.pitch -= dy * ROTATE_SPEED;

                const maxPitch = Math.PI / 2 - 0.01;
                orbitState.pitch = Math.max(-maxPitch, Math.min(maxPitch, orbitState.pitch));
            } else if (orbitState.dragMode === "pan") {
                camera.updateMatrixWorld();
                const xAxis = new THREE.Vector3();
                const yAxis = new THREE.Vector3();
                const zAxis = new THREE.Vector3();
                camera.matrix.extractBasis(xAxis, yAxis, zAxis);

                const pan = new THREE.Vector3();
                pan.addScaledVector(xAxis, -dx * PAN_SPEED * orbitState.distance * 0.2);
                pan.addScaledVector(yAxis, dy * PAN_SPEED * orbitState.distance * 0.2);

                orbitState.target.add(pan);
            }
        }

        function onPointerUp() {
            orbitState.isDragging = false;
            container.classList.remove("dragging");
        }

        function onWheel(e) {
            e.preventDefault();
            const delta = e.deltaY;
            const factor = 1 + ZOOM_FACTOR * Math.sign(delta);
            orbitState.zoom *= factor;
            orbitState.zoom = Math.max(0.2, Math.min(5.0, orbitState.zoom));
            updateOrthographicZoom();
        }

        function updateOrthographicZoom() {
            if (!camera) return;
            const container = document.getElementById("threeContainer");
            const width = container.clientWidth || 600;
            const height = container.clientHeight || 400;
            const aspect = width / height;
            const frustumSize = 3 / orbitState.zoom;
            camera.left = frustumSize * aspect / -2;
            camera.right = frustumSize * aspect / 2;
            camera.top = frustumSize / 2;
            camera.bottom = frustumSize / -2;
            camera.updateProjectionMatrix();
        }

        // Pinch-to-zoom for touch devices
        let lastTouchDistance = 0;
        function onTouchMove(e) {
            if (e.touches.length === 2) {
                e.preventDefault();
                const dx = e.touches[0].clientX - e.touches[1].clientX;
                const dy = e.touches[0].clientY - e.touches[1].clientY;
                const distance = Math.sqrt(dx * dx + dy * dy);

                if (lastTouchDistance > 0) {
                    const delta = distance - lastTouchDistance;
                    const factor = 1 + delta * 0.01;
                    orbitState.zoom *= factor;
                    orbitState.zoom = Math.max(0.2, Math.min(5.0, orbitState.zoom));
                    updateOrthographicZoom();
                }
                lastTouchDistance = distance;
            } else {
                lastTouchDistance = 0;
                onPointerMove(e);
            }
        }

        function onTouchEnd() {
            lastTouchDistance = 0;
            onPointerUp();
        }

        // Mouse events
        container.addEventListener("mousedown", onPointerDown);
        window.addEventListener("mousemove", onPointerMove);
        window.addEventListener("mouseup", onPointerUp);
        container.addEventListener("wheel", onWheel, { passive: false });

        // Touch events
        container.addEventListener("touchstart", onPointerDown, { passive: false });
        container.addEventListener("touchmove", onTouchMove, { passive: false });
        container.addEventListener("touchend", onTouchEnd);
    }

    function animate() {
        requestAnimationFrame(animate);
        if (!renderer || !scene || !camera || !liveMesh || !ghostMesh) return;

        try {
            // Update camera animation if active
            if (cameraAnimation.active) {
                const elapsed = performance.now() - cameraAnimation.startTime;
                const progress = Math.min(elapsed / cameraAnimation.duration, 1.0);
                const eased = easeInOutCubic(progress);

                // Interpolate yaw and pitch
                orbitState.yaw = cameraAnimation.startYaw +
                    (cameraAnimation.targetYaw - cameraAnimation.startYaw) * eased;
                orbitState.pitch = cameraAnimation.startPitch +
                    (cameraAnimation.targetPitch - cameraAnimation.startPitch) * eased;

                // End animation when complete
                if (progress >= 1.0) {
                    cameraAnimation.active = false;
                    orbitState.yaw = normalizeAngle(orbitState.yaw);
                }
            }

            updateCameraFromOrbit();

            const L = new THREE.Quaternion(liveQuat.x, liveQuat.y, liveQuat.z, liveQuat.w);
            const G = new THREE.Quaternion(ghostQuat.x, ghostQuat.y, ghostQuat.z, ghostQuat.w);

            liveMesh.setRotationFromQuaternion(L);
            ghostMesh.setRotationFromQuaternion(G);

            const text = angleValueEl.textContent || "0";
            let numericErr = parseFloat(text);
            if (isNaN(numericErr)) numericErr = 0;

            const maxErr = tolerance * 2;
            let norm = maxErr > 0 ? numericErr / maxErr : 0;
            norm = Math.max(0, Math.min(1, norm));

            let r, g, b;
            if (norm <= 0.5) {
                const t = norm / 0.5;
                r = t;
                g = 1;
                b = 0;
            } else {
                const t = (norm - 0.5) / 0.5;
                r = 1;
                g = 1 - t;
                b = 0;
            }
            ghostMesh.material.color.setRGB(r, g, b);

            if (numericErr <= tolerance) {
                liveMesh.material.color.set(0x00ff00);
            } else {
                liveMesh.material.color.set(0xaaaaaa);
            }

            renderer.render(scene, camera);
        } catch (err) {
            console.error("Animation error:", err);
            // Continue animating even if there's an error
        }
    }

    /* --------------------------
       STEP IMPORT + ICS PARSING
    --------------------------- */
    let impactPoses = []; // { id, label, quat, ... }

    if (typeof occtimportjs === "function") {
        occtimportjs().then(mod => {
            occtModule = mod;
            log("STEP loader initialized", "info");
        }).catch(err => {
            log("STEP loader init error: " + err.message, "error");
        });
    } else {
        log("occt-import-js.js not found – STEP import disabled", "warning");
    }

    stepFileInput.addEventListener("change", async (e) => {
        const file = e.target.files[0];
        if (!file) return;
        if (!occtModule) {
            log("STEP loader not ready", "error");
            return;
        }
        if (typeof THREE === "undefined") {
            log("Viewer not ready – cannot apply STEP geometry", "error");
            return;
        }

        log(`Loading STEP: ${file.name}`, "info");

        try {
            const buffer = await file.arrayBuffer();
            const fileBuffer = new Uint8Array(buffer);
            const result = occtModule.ReadStepFile(fileBuffer, {
                linearUnit: "millimeter",
                linearDeflectionType: "bounding_box_ratio",
                linearDeflection: 0.001,
                angularDeflection: 0.1
            });

            if (!result.success) {
                log("STEP import failed (success=false)", "error");
                return;
            }

            const geom = mergeOcctMeshesToGeometry(result);
            if (!geom) {
                log("STEP import produced no geometry", "error");
                return;
            }
            applyGeometryToMeshes(geom);
            log("Headform geometry applied", "success");

            const text = await file.text();
            impactPoses = parseICSFromStepText(text);
            populateImpactList();

            if (impactPoses.length > 0) {
                ghostBaseQuat = impactPoses[0].quat;
                updateGhostQuat();
                if (impactList) {
                    const first = impactList.querySelector(".impact-item");
                    if (first) first.classList.add("selected");
                }
                log(`Loaded ${impactPoses.length} ICS from STEP`, "success");
            } else {
                log("No ICS found in STEP (supplemental geometry)", "warning");
            }
        } catch (err) {
            log("Error loading STEP: " + err.message, "error");
        }
    });

    function mergeOcctMeshesToGeometry(result) {
        if (!result.meshes || result.meshes.length === 0) return null;

        const positions = [];
        const indices = [];
        let vertexOffset = 0;

        for (const mesh of result.meshes) {
            if (!mesh.attributes || !mesh.attributes.position || !mesh.index) continue;
            const pos = mesh.attributes.position.array;
            const idx = mesh.index.array;
            if (!pos || !idx || pos.length === 0 || idx.length === 0) continue;

            for (let v of pos) positions.push(v);
            for (let i of idx) indices.push(i + vertexOffset);
            vertexOffset += pos.length / 3;
        }

        if (positions.length === 0 || indices.length === 0) return null;

        const geom = new THREE.BufferGeometry();
        geom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(positions), 3));
        geom.setIndex(new THREE.BufferAttribute(new Uint32Array(indices), 1));
        geom.computeVertexNormals();

        geom.computeBoundingBox();
        const box = geom.boundingBox;
        const center = new THREE.Vector3();
        box.getCenter(center);
        geom.applyMatrix4(new THREE.Matrix4().makeTranslation(-center.x, -center.y, -center.z));

        const size = new THREE.Vector3();
        box.getSize(size);
        const maxDim = Math.max(size.x, size.y, size.z) || 1;
        const scaleFactor = 2.0 / maxDim;
        geom.scale(scaleFactor, scaleFactor, scaleFactor);

        return geom;
    }

    function applyGeometryToMeshes(geom) {
        if (liveMesh) {
            // Remove old edges
            const oldLiveEdges = liveMesh.children.find(child => child instanceof THREE.LineSegments);
            if (oldLiveEdges) {
                oldLiveEdges.geometry.dispose();
                oldLiveEdges.material.dispose();
                liveMesh.remove(oldLiveEdges);
            }

            // Update geometry
            liveMesh.geometry.dispose();
            liveMesh.geometry = geom.clone();

            // Add new edges
            const liveEdges = new THREE.EdgesGeometry(geom.clone(), 30); // 30 degree threshold for edge detection
            const liveEdgesMesh = new THREE.LineSegments(
                liveEdges,
                new THREE.LineBasicMaterial({ color: 0x000000, linewidth: 1 })
            );
            liveMesh.add(liveEdgesMesh);
        }
        if (ghostMesh) {
            // Remove old edges
            const oldGhostEdges = ghostMesh.children.find(child => child instanceof THREE.LineSegments);
            if (oldGhostEdges) {
                oldGhostEdges.geometry.dispose();
                oldGhostEdges.material.dispose();
                ghostMesh.remove(oldGhostEdges);
            }

            // Update geometry
            ghostMesh.geometry.dispose();
            ghostMesh.geometry = geom.clone();

            // Add new edges
            const ghostEdges = new THREE.EdgesGeometry(geom.clone(), 30); // 30 degree threshold for edge detection
            const ghostEdgesMesh = new THREE.LineSegments(
                ghostEdges,
                new THREE.LineBasicMaterial({ color: 0x000000, linewidth: 1, transparent: true, opacity: 0.6 })
            );
            ghostMesh.add(ghostEdgesMesh);
        }
    }

    function parseICSFromStepText(stepText) {
        const icsArray = [];

        const normalized = stepText.replace(/\s+/g, " ");

        const repRegex = /CONSTRUCTIVE_GEOMETRY_REPRESENTATION\('supplemental geometry'\s*,\s*\(([^)]*)\)/i;
        const repMatch = repRegex.exec(normalized);
        if (!repMatch) {
            log("No CONSTRUCTIVE_GEOMETRY_REPRESENTATION('supplemental geometry', ...) found", "warning");
            return icsArray;
        }

        const idListStr = repMatch[1];
        const idTokens = idListStr.split(",").map(s => s.trim()).filter(s => s.startsWith("#"));
        if (idTokens.length === 0) {
            log("Supplemental geometry has no AXIS2_PLACEMENT_3D entries", "warning");
            return icsArray;
        }

        function getEntityBlock(id) {
            const re = new RegExp(`#${id}=([^;]*);`, "i");
            const m = re.exec(normalized);
            return m ? m[0] : null;
        }

        function getAxisPlacementParts(block) {
            const re = /AXIS2_PLACEMENT_3D\('([^']*)'\s*,\s*(#[0-9]+)\s*,\s*(#[0-9]+)\s*,\s*(#[0-9]+)\s*\)/i;
            const m = re.exec(block);
            if (!m) return null;
            return {
                name: m[1],
                locRef: m[2],
                axisRef: m[3],
                refDirRef: m[4]
            };
        }

        function parseCartesianPoint(ref) {
            const re = new RegExp(`${ref}=CARTESIAN_POINT\\('([^']*)'\\s*,\\s*\\(([^)]*)\\)\\s*\\)`, "i");
            const m = re.exec(normalized);
            if (!m) return null;
            const coords = m[2].split(",").map(n => parseFloat(n));
            if (coords.length < 3) return null;
            return coords.slice(0, 3);
        }

        function parseDirection(ref) {
            const re = new RegExp(`${ref}=DIRECTION\\('([^']*)'\\s*,\\s*\\(([^)]*)\\)\\s*\\)`, "i");
            const m = re.exec(normalized);
            if (!m) return null;
            const coords = m[2].split(",").map(n => parseFloat(n));
            if (coords.length < 3) return null;
            return normalizeVec(coords.slice(0, 3));
        }

        idTokens.forEach((tok, idx) => {
            const numId = tok.replace("#", "");
            const block = getEntityBlock(numId);
            if (!block) {
                log(`No AXIS2_PLACEMENT_3D entity found for ${tok}`, "warning");
                return;
            }
            const parts = getAxisPlacementParts(block);
            if (!parts) {
                log(`Failed to parse AXIS2_PLACEMENT_3D for ${tok}`, "warning");
                return;
            }

            const origin = parseCartesianPoint(parts.locRef);
            const zDir = parseDirection(parts.axisRef);
            const refDir = parseDirection(parts.refDirRef);

            if (!origin || !zDir || !refDir) {
                log(`Incomplete ICS data for ${tok}`, "warning");
                return;
            }

            const z = normalizeVec(zDir);
            const ref = normalizeVec(refDir);
            const dotZR = dotVec(ref, z);
            const xRaw = [
                ref[0] - dotZR * z[0],
                ref[1] - dotZR * z[1],
                ref[2] - dotZR * z[2]
            ];
            const x = normalizeVec(xRaw);
            const y = normalizeVec(crossVec(z, x));

            const m = [
                x[0], y[0], z[0],
                x[1], y[1], z[1],
                x[2], y[2], z[2]
            ];
            const quat = rotationMatrixToQuat(m);

            const labelBase = parts.name && parts.name.trim() ? parts.name.trim() : `Impact ${idx + 1}`;
            const label = `${labelBase} (#${numId})`;

            icsArray.push({
                id: numId,
                label,
                origin,
                x,
                y,
                z,
                quat
            });
        });

        return icsArray;
    }

    function populateImpactList() {
        if (!impactList) return;

        impactList.innerHTML = "";

        if (impactPoses.length === 0) {
            const li = document.createElement("li");
            li.textContent = "(no ICS loaded)";
            li.className = "impact-item";
            li.style.opacity = "0.6";
            li.style.cursor = "default";
            impactList.appendChild(li);
            return;
        }

        impactPoses.forEach(ics => {
            const li = document.createElement("li");
            li.className = "impact-item";
            li.textContent = ics.label;
            li.dataset.id = ics.id;

            li.addEventListener("click", () => {
                impactList
                    .querySelectorAll(".impact-item.selected")
                    .forEach(el => el.classList.remove("selected"));

                li.classList.add("selected");

                ghostBaseQuat = ics.quat;
                updateGhostQuat();
                log(`Ghost set to ICS ${ics.label}`, "info");
            });

            impactList.appendChild(li);
        });
    }

    /* --------------------------
       GHOST OPACITY & ALIGNMENT UI
    --------------------------- */
    ghostOpacityInput.addEventListener("input", () => {
        const val = parseFloat(ghostOpacityInput.value);
        ghostOpacityVal.textContent = val.toFixed(2);
        if (ghostMesh && ghostMesh.material) {
            ghostMesh.material.transparent = true;
            ghostMesh.material.opacity = val;
            ghostMesh.material.needsUpdate = true;
        }
    });

    function updateAlignFromUI() {
        ghostAlignEulerDeg.roll = parseFloat(alignRollInput.value) || 0;
        ghostAlignEulerDeg.pitch = parseFloat(alignPitchInput.value) || 0;
        ghostAlignEulerDeg.yaw = parseFloat(alignYawInput.value) || 0;

        alignRollVal.textContent = ghostAlignEulerDeg.roll.toFixed(1) + "°";
        alignPitchVal.textContent = ghostAlignEulerDeg.pitch.toFixed(1) + "°";
        alignYawVal.textContent = ghostAlignEulerDeg.yaw.toFixed(1) + "°";

        updateGhostQuat();
    }

    alignRollInput.addEventListener("input", updateAlignFromUI);
    alignPitchInput.addEventListener("input", updateAlignFromUI);
    alignYawInput.addEventListener("input", updateAlignFromUI);

    /* --------------------------
       THEME TOGGLE
    --------------------------- */
    function toggleTheme() {
        const body = document.body;
        const isLightMode = body.classList.toggle('light-mode');

        if (themeToggleBtn) {
            const icon = themeToggleBtn.querySelector('.btn-icon');
            const text = themeToggleBtn.querySelector('.btn-text');

            if (isLightMode) {
                icon.textContent = '🌙';
                text.textContent = 'Dark Mode';
            } else {
                icon.textContent = '☀';
                text.textContent = 'Light Mode';
            }
        }

        // Update 3D viewport background gradient
        if (updateSceneBackground) {
            updateSceneBackground();
        }

        // Save preference to localStorage
        localStorage.setItem('theme', isLightMode ? 'light' : 'dark');

        log(isLightMode ? "Switched to light mode" : "Switched to dark mode", "info");
    }

    // Load saved theme on startup
    const savedTheme = localStorage.getItem('theme');
    if (savedTheme === 'light') {
        toggleTheme();
    }

    /* --------------------------
       VISIBILITY TOGGLES
    --------------------------- */
    function updateGridVisibility() {
        if (gridHelper && showGridCheckbox) {
            gridHelper.visible = showGridCheckbox.checked;
        }
    }

    function updateAxesVisibility() {
        if (axesHelper && showAxesCheckbox) {
            axesHelper.visible = showAxesCheckbox.checked;
        }
    }

    function updateLiveVisibility() {
        if (liveMesh && showLiveCheckbox) {
            liveMesh.visible = showLiveCheckbox.checked;
        }
    }

    function updateGhostVisibility() {
        if (ghostMesh && showGhostCheckbox) {
            ghostMesh.visible = showGhostCheckbox.checked;
        }
    }

    /* --------------------------
       BUTTON HANDLERS
    --------------------------- */
    connectBtn.addEventListener("click", connectDot);
    disconnectBtn.addEventListener("click", disconnectDot);
    startBtn.addEventListener("click", startMeasurement);
    stopBtn.addEventListener("click", stopMeasurement);
    setGhostBtn.addEventListener("click", setGhostFromCurrent);
    calibrateBtn.addEventListener("click", calibrateZero);

    if (viewFrontBtn) viewFrontBtn.addEventListener("click", () => setPresetView("front"));
    if (viewSideBtn) viewSideBtn.addEventListener("click", () => setPresetView("side"));
    if (viewTopBtn) viewTopBtn.addEventListener("click", () => setPresetView("top"));
    if (viewIsoBtn) viewIsoBtn.addEventListener("click", () => setPresetView("iso"));

    if (showGridCheckbox) showGridCheckbox.addEventListener("change", updateGridVisibility);
    if (showAxesCheckbox) showAxesCheckbox.addEventListener("change", updateAxesVisibility);
    if (showLiveCheckbox) showLiveCheckbox.addEventListener("change", updateLiveVisibility);
    if (showGhostCheckbox) showGhostCheckbox.addEventListener("change", updateGhostVisibility);

    if (themeToggleBtn) themeToggleBtn.addEventListener("click", toggleTheme);

    /* --------------------------
       RESIZABLE PANELS
    --------------------------- */
    function setupSidebarResizers() {
        // Sidebar width
        if (sidebar && sidebarSplitter) {
            let dragging = false;
            let startX = 0;
            let startWidth = 0;

            sidebarSplitter.addEventListener("mousedown", (e) => {
                e.preventDefault();
                dragging = true;
                startX = e.clientX;
                startWidth = sidebar.getBoundingClientRect().width;
                document.body.classList.add("resizing");
            });

            window.addEventListener("mousemove", (e) => {
                if (!dragging) return;
                const dx = e.clientX - startX;
                let newWidth = startWidth + dx;
                const minW = 200;
                const maxW = 500;
                newWidth = Math.max(minW, Math.min(maxW, newWidth));
                sidebar.style.width = newWidth + "px";
                onWindowResize();
            });

            window.addEventListener("mouseup", () => {
                if (dragging) {
                    dragging = false;
                    document.body.classList.remove("resizing");
                }
            });
        }

        // Tree vs console height (change sidebarBottom height so console grows)
        if (sidebarMain && treeConsoleSplitter && sidebarBottom) {
            let dragging = false;
            let startY = 0;
            let startHeight = 0;

            treeConsoleSplitter.addEventListener("mousedown", (e) => {
                e.preventDefault();
                dragging = true;
                startY = e.clientY;
                startHeight = sidebarBottom.getBoundingClientRect().height;
            });

            window.addEventListener("mousemove", (e) => {
                if (!dragging) return;
                const dy = startY - e.clientY; // dragging up increases bottom height
                const containerRect = sidebarMain.getBoundingClientRect();
                let newHeight = startHeight + dy;

                const minH = 80;
                const maxH = containerRect.height - 80; // leave some room for tree
                newHeight = Math.max(minH, Math.min(maxH, newHeight));

                sidebarBottom.style.flex = "0 0 " + newHeight + "px";
            });

            window.addEventListener("mouseup", () => {
                dragging = false;
            });
        }
    }

    /* --------------------------
       INIT
    --------------------------- */
    window.addEventListener("load", () => {
        updateGhostQuat();
        updateAlignFromUI();
        updateButtons();
        initThree();
        setupSidebarResizers();
        log("Ready to connect", "info");
    });

})();
