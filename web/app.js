const SERVICE_UUID = '0000ffe5-0000-1000-8000-00805f9a34fb';
const NOTIFY_UUID = '0000ffe4-0000-1000-8000-00805f9a34fb';
const WRITE_UUID = '0000ffe9-0000-1000-8000-00805f9a34fb';
const GENERIC_ATTR_UUID = 0x1801;
const FRAME_LEN = 30;
const MAX_LOG_ROWS = 200;
const DEFAULT_INTERVAL_SECONDS = 2;
const MIN_INTERVAL_SECONDS = 0.1;
const HISTORY_LIMIT = 800;
const REP_EVENT_LIMIT = 50;
let REP_NEG_THRESHOLD = -120;
let REP_POS_THRESHOLD = 120;
const MIN_REP_INTERVAL_MS = 500;
const POS_SCALE = 1000; // scale vertical position (m) into mg-equivalent for plotting
const STABILITY_THRESHOLD = 20; // mg
const INTEGRATION_THRESHOLD = 40; // mg
const VELOCITY_EPSILON = 0.0005; // m/s
const POSITION_EPSILON = 0.0001; // m
const ORIENTATION_SIGN = [-1, 1, 1];

const connectBtn = document.getElementById('connect-btn');
const toggleStreamBtn = document.getElementById('toggle-stream-btn');
const intervalInput = document.getElementById('interval-input');
const clearLogBtn = document.getElementById('clear-log-btn');
const statusEl = document.getElementById('connection-status');
const deviceNameEl = document.getElementById('device-name');
const deviceIdEl = document.getElementById('device-id');
const lastFrameEl = document.getElementById('last-frame');
const logEl = document.getElementById('log');
const negThresholdInput = document.getElementById('neg-threshold-input');
const posThresholdInput = document.getElementById('pos-threshold-input');
const chartCanvas = document.getElementById('telemetry-chart');
const chartCtx = chartCanvas?.getContext('2d') ?? null;
const repCountEl = document.getElementById('rep-count');
const repLastEl = document.getElementById('rep-last');

let device;
let server;
let notifyCharacteristic;
let writeCharacteristic;
let isConnecting = false;
let streamEnabled = true;
let lastFrameTimestamp = 0;
let lastLogTime = 0;
let streamTimer = null;
let lastFrameData = null;
let lastLoggedTimestamp = null;
let streamIntervalMs = DEFAULT_INTERVAL_SECONDS * 1000;
let firstTimestamp = null;
let repCount = 0;
let repLastDeviceTs = null;
let repNegativePhase = false;
let repPhaseMin = 0;
let lastRepRealTime = 0;
const history = [];
const repEvents = [];
let gravityVec = null;
let verticalFiltered = 0;
let firstRealTime = null;
let verticalVelocity = 0;
let verticalPosition = 0;
let lastSampleRealTime = null;

function setStatus(text, state = 'idle') {
    statusEl.textContent = text;
    statusEl.dataset.state = state;
}

function ensureSupported() {
    if (!window.isSecureContext) {
        setStatus('Web Bluetooth requires HTTPS (or localhost in Chrome)', 'error');
        connectBtn.disabled = true;
        throw new Error('Insecure context');
    }

    if (!('bluetooth' in navigator)) {
        setStatus('Web Bluetooth is not available in this browser', 'error');
        connectBtn.disabled = true;
        throw new Error('Web Bluetooth not supported');
    }
}

function formatVector(values, scale = 1, digits = 0) {
    return values
        .map((value) => {
            if (typeof value === 'number' && Number.isFinite(value)) {
                return (value * scale).toFixed(digits);
            }
            return String(value);
        })
        .join(', ');
}

function renderLastFrame(frame) {
    lastFrameTimestamp = Date.now();
    if (firstTimestamp === null) {
        firstTimestamp = frame.timestamp;
    }
    lastFrameEl.innerHTML = '';

    const metrics = [
        { title: 'Sequence', value: frame.seq.toString() },
        { title: 'Format', value: frame.format.toString() },
        { title: 'Timestamp', value: frame.timestamp.toString() },
        { title: 'Status', value: frame.status.toString() },
        { title: 'Accel (mg)', value: formatVector(frame.accel) },
        { title: 'Gyro (counts)', value: formatVector(frame.gyro) },
        { title: 'Orientation (deg, zxy)', value: formatVector(frame.orientationCal, 1, 2) },
        { title: 'Orientation raw (deg)', value: formatVector(frame.orientationRaw.map((v) => v * 0.01), 1, 2) },
        { title: 'Gravity (unit)', value: formatVector(frame.gravity, 1, 3) },
        {
            title: 'Vertical Acc (mg)',
            value:
                frame.vertical !== undefined && Number.isFinite(frame.vertical)
                    ? frame.vertical.toFixed(1)
                    : '—',
        },
        {
            title: 'Vertical Vel (m/s)',
            value:
                frame.verticalVel !== undefined && Number.isFinite(frame.verticalVel)
                    ? frame.verticalVel.toFixed(2)
                    : '—',
        },
        {
            title: 'Vertical Pos (m)',
            value:
                frame.verticalPos !== undefined && Number.isFinite(frame.verticalPos)
                    ? frame.verticalPos.toFixed(2)
                    : '—',
        },
    ];

    for (const metric of metrics) {
        const container = document.createElement('div');
        container.className = 'metric';

        const title = document.createElement('h3');
        title.textContent = metric.title;
        container.appendChild(title);

        const value = document.createElement('p');
        value.textContent = metric.value;
        container.appendChild(value);

        lastFrameEl.appendChild(container);
    }
}

function orientationCalibrated(raw) {
    const SCALE = 0.01;
    return raw.map((value, index) => value * SCALE * ORIENTATION_SIGN[index]);
}

function rotationMatrixZXY(anglesDeg) {
    const [azDeg, axDeg, ayDeg] = anglesDeg;
    const az = (azDeg * Math.PI) / 180;
    const ax = (axDeg * Math.PI) / 180;
    const ay = (ayDeg * Math.PI) / 180;

    const [sz, cz] = [Math.sin(az), Math.cos(az)];
    const [sx, cx] = [Math.sin(ax), Math.cos(ax)];
    const [sy, cy] = [Math.sin(ay), Math.cos(ay)];

    const rz = [
        [cz, -sz, 0],
        [sz, cz, 0],
        [0, 0, 1],
    ];
    const rx = [
        [1, 0, 0],
        [0, cx, -sx],
        [0, sx, cx],
    ];
    const ry = [
        [cy, 0, sy],
        [0, 1, 0],
        [-sy, 0, cy],
    ];

    return multiplyMatrices(rz, multiplyMatrices(rx, ry));
}

function multiplyMatrices(a, b) {
    const result = Array.from({ length: 3 }, () => [0, 0, 0]);
    for (let i = 0; i < 3; i += 1) {
        for (let j = 0; j < 3; j += 1) {
            result[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    return result;
}

function applyMatrix(matrix, vector) {
    return [
        matrix[0][0] * vector[0] + matrix[0][1] * vector[1] + matrix[0][2] * vector[2],
        matrix[1][0] * vector[0] + matrix[1][1] * vector[1] + matrix[1][2] * vector[2],
        matrix[2][0] * vector[0] + matrix[2][1] * vector[1] + matrix[2][2] * vector[2],
    ];
}

function appendLog(frame) {
    const row = document.createElement('div');
    row.className = 'log-row';

    const verticalDisplay = Number.isFinite(frame.vertical)
        ? frame.vertical.toFixed(1)
        : '-';
    const positionDisplay = Number.isFinite(frame.verticalPos)
        ? frame.verticalPos.toFixed(2)
        : '-';

    const cells = [
        frame.seq.toString(),
        `${frame.timestamp}`,
        frame.status.toString(),
        formatVector(frame.accel),
        formatVector(frame.gyro),
        formatVector(frame.orientationCal, 1, 2),
        verticalDisplay,
        positionDisplay,
    ];

    for (const value of cells) {
        const span = document.createElement('span');
        span.textContent = value;
        row.appendChild(span);
    }

    logEl.appendChild(row);

    while (logEl.childElementCount > MAX_LOG_ROWS) {
        logEl.removeChild(logEl.firstChild);
    }

    logEl.scrollTop = logEl.scrollHeight;
}

function parseFrames(dataView) {
    const bytes = new Uint8Array(dataView.buffer, dataView.byteOffset, dataView.byteLength);
    const frames = [];

    for (let offset = 0; offset + FRAME_LEN <= bytes.length; offset += FRAME_LEN) {
        if (bytes[offset] !== 0x55 || bytes[offset + 1] !== 0x61) {
            console.warn('Skipping frame due to missing header', bytes.slice(offset, offset + FRAME_LEN));
            continue;
        }

        const view = new DataView(bytes.buffer, bytes.byteOffset + offset, FRAME_LEN);

        const seq = view.getUint16(2, true);
        const format = view.getUint16(4, true);
        const tsHigh = view.getUint16(6, true);
        const tsLow = view.getUint16(8, true);
        const status = view.getInt16(10, true);

        const accel = [
            view.getInt16(12, true),
            view.getInt16(14, true),
            view.getInt16(16, true),
        ];

        const gyro = [
            view.getInt16(18, true),
            view.getInt16(20, true),
            view.getInt16(22, true),
        ];

        const orientationRaw = [
            view.getInt16(24, true),
            view.getInt16(26, true),
            view.getInt16(28, true),
        ];
        const orientationCal = orientationCalibrated(orientationRaw);
        const gravity = applyMatrix(rotationMatrixZXY(orientationCal), [0, 0, -1]);

        frames.push({
            seq,
            format,
            timestamp: (tsHigh << 16) | tsLow,
            status,
            accel,
            gyro,
            orientationRaw,
            orientationCal,
            gravity,
        });
    }

    return frames;
}

function handleNotification(event) {
    const value = event.target.value;
    const frames = parseFrames(value);

    if (!frames.length) {
        console.warn('No frames parsed from notification');
        return;
    }

    lastFrameData = frames[frames.length - 1];
    lastFrameTimestamp = Date.now();
    const sample = addToHistory(lastFrameData);
    updateRepDetector(sample);
    lastFrameData.vertical = sample.vertical;
    lastFrameData.verticalRaw = sample.verticalRaw;
    lastFrameData.verticalVel = sample.verticalVel;
    lastFrameData.verticalPos = sample.verticalPos;

    if (firstRealTime === null) {
        firstRealTime = Date.now();
    }

    if (streamEnabled) {
        renderLastFrame(lastFrameData);
    }
}

async function sendWakeCommand() {
    if (!writeCharacteristic) {
        return;
    }

    const payload = new Uint8Array([0x01, 0x02]);
    try {
        await writeCharacteristic.writeValueWithoutResponse(payload);
    } catch (error) {
        console.warn('Failed to send wake command', error);
    }
}

async function connect() {
    ensureSupported();

    if (isConnecting) {
        return;
    }

    try {
        isConnecting = true;
        setStatus('Requesting device...', 'pending');
        connectBtn.disabled = true;

        device = await navigator.bluetooth.requestDevice({
            filters: [{ namePrefix: 'WTStance', services: [SERVICE_UUID] }],
            optionalServices: [SERVICE_UUID, GENERIC_ATTR_UUID, 0x1800],
        });

        device.addEventListener('gattserverdisconnected', handleDisconnect);
        deviceNameEl.textContent = device.name ?? 'Unknown';
        deviceIdEl.textContent = device.id ?? 'N/A';

        setStatus('Connecting...', 'pending');
        server = await device.gatt.connect();

        let service;
        try {
            service = await server.getPrimaryService(SERVICE_UUID);
        } catch (err) {
            console.warn(`Primary service ${SERVICE_UUID} not found directly`, err);
            const services = await server.getPrimaryServices();
            const uuids = services.map((svc) => svc.uuid);
            console.info('All services exposed:', uuids);
            throw new Error(`Service ${SERVICE_UUID} missing. Found: ${uuids.join(', ')}`);
        }

        const characteristics = await service.getCharacteristics();
        console.info('Service characteristics:', characteristics.map((c) => c.uuid));

        notifyCharacteristic = characteristics.find((c) => c.uuid.toLowerCase() === NOTIFY_UUID.toLowerCase()) ?? null;
        writeCharacteristic = characteristics.find((c) => c.uuid.toLowerCase() === WRITE_UUID.toLowerCase()) ?? null;

        if (!notifyCharacteristic) {
            throw new Error(`Characteristic ${NOTIFY_UUID} not found under service ${SERVICE_UUID}`);
        }
        if (!writeCharacteristic) {
            console.warn(`Characteristic ${WRITE_UUID} not found; wake command disabled`);
        }

        await notifyCharacteristic.startNotifications();
        notifyCharacteristic.addEventListener('characteristicvaluechanged', handleNotification);
        await sendWakeCommand();

        setStatus('Streaming', 'ok');
        connectBtn.textContent = 'Disconnect';
        connectBtn.disabled = false;
        toggleStreamBtn.disabled = false;
        streamEnabled = true;
        toggleStreamBtn.textContent = 'Pause stream';
        clearLogBtn.disabled = false;
        updateRepSummary();
        startStreamTimer();
    } catch (error) {
        console.error(error);
        setStatus(`Connection failed: ${error.message}`, 'error');
        await disconnect({ resetStatus: false });
    } finally {
        isConnecting = false;
        connectBtn.disabled = false;
    }
}

async function disconnect({ resetStatus = true } = {}) {
    if (notifyCharacteristic) {
        try {
            notifyCharacteristic.removeEventListener('characteristicvaluechanged', handleNotification);
            await notifyCharacteristic.stopNotifications();
        } catch (error) {
            console.warn('Failed to stop notifications', error);
        }
        notifyCharacteristic = null;
    }

    if (device && device.gatt.connected) {
        device.gatt.disconnect();
    }

    server = null;
    writeCharacteristic = null;

    connectBtn.textContent = 'Connect';
    connectBtn.disabled = false;
    toggleStreamBtn.disabled = true;
    toggleStreamBtn.textContent = 'Pause stream';
    streamEnabled = true;
    stopStreamTimer();
    lastFrameData = null;
    lastFrameTimestamp = 0;
    lastLoggedTimestamp = null;
    clearLogBtn.disabled = true;
    resetAnalysis();

    if (resetStatus) {
        setStatus('Not connected');
    }
}

async function handleDisconnect() {
    await disconnect({ resetStatus: false });
    setStatus('Device disconnected', 'error');
}

connectBtn.addEventListener('click', async () => {
    if (device && device.gatt.connected) {
        await disconnect();
    } else {
        await connect();
    }
});

toggleStreamBtn.addEventListener('click', () => {
    streamEnabled = !streamEnabled;
    toggleStreamBtn.textContent = streamEnabled ? 'Pause stream' : 'Resume stream';

    if (streamEnabled) {
        startStreamTimer();
        setStatus('Streaming', 'ok');
        if (lastFrameData) {
            renderLastFrame(lastFrameData);
        }
    } else {
        stopStreamTimer();
        setStatus('Stream paused', 'pending');
    }
});

clearLogBtn.addEventListener('click', () => {
    logEl.innerHTML = '';
    resetAnalysis({ resetHistory: true, resetReps: true });
});

intervalInput.addEventListener('change', () => {
    const seconds = Number.parseFloat(intervalInput.value);
    if (!Number.isFinite(seconds)) {
        return;
    }

    const clamped = Math.max(MIN_INTERVAL_SECONDS, seconds);
    intervalInput.value = clamped.toString();
    streamIntervalMs = clamped * 1000;

    if (streamEnabled && device?.gatt?.connected) {
        startStreamTimer();
    }
});

negThresholdInput.addEventListener('change', () => {
    const value = Number.parseFloat(negThresholdInput.value);
    if (!Number.isFinite(value)) {
        return;
    }
    REP_NEG_THRESHOLD = value;
    renderChart();
});

posThresholdInput.addEventListener('change', () => {
    const value = Number.parseFloat(posThresholdInput.value);
    if (!Number.isFinite(value)) {
        return;
    }
    REP_POS_THRESHOLD = value;
    renderChart();
});

function startStreamTimer() {
    stopStreamTimer();
    lastLogTime = 0;
    lastLoggedTimestamp = null;
    streamTimer = window.setInterval(() => {
        if (!streamEnabled || !device || !device.gatt?.connected) {
            return;
        }

        if (
            lastFrameData &&
            Date.now() - lastLogTime >= streamIntervalMs &&
            lastFrameTimestamp &&
            lastFrameData.timestamp !== lastLoggedTimestamp
        ) {
            appendLog(lastFrameData);
            lastLogTime = Date.now();
            lastLoggedTimestamp = lastFrameData.timestamp;
        }
    }, streamIntervalMs);
}

function stopStreamTimer() {
    if (streamTimer) {
        clearInterval(streamTimer);
        streamTimer = null;
    }
}

ensureSupported();

function addToHistory(frame) {
    const [ax, ay, az] = frame.accel;
    if (!gravityVec) {
        gravityVec = { x: ax, y: ay, z: az };
        verticalFiltered = 0;
        verticalVelocity = 0;
        verticalPosition = 0;
        lastSampleRealTime = Date.now();
    }

    const GRAVITY_ALPHA = 0.02;
    gravityVec.x = gravityVec.x * (1 - GRAVITY_ALPHA) + ax * GRAVITY_ALPHA;
    gravityVec.y = gravityVec.y * (1 - GRAVITY_ALPHA) + ay * GRAVITY_ALPHA;
    gravityVec.z = gravityVec.z * (1 - GRAVITY_ALPHA) + az * GRAVITY_ALPHA;

    const gravityMag = Math.sqrt(gravityVec.x ** 2 + gravityVec.y ** 2 + gravityVec.z ** 2) || 1;
    const unitX = gravityVec.x / gravityMag;
    const unitY = gravityVec.y / gravityMag;
    const unitZ = gravityVec.z / gravityMag;

    const projection = ax * unitX + ay * unitY + az * unitZ;
    const verticalRaw = projection - gravityMag;

    const FILTER_ALPHA = 0.3;
    verticalFiltered = verticalFiltered * (1 - FILTER_ALPHA) + verticalRaw * FILTER_ALPHA;

    if (Math.abs(verticalFiltered) < STABILITY_THRESHOLD) {
        verticalFiltered = 0;
    }

    const now = Date.now();
    const dt = lastSampleRealTime ? Math.max((now - lastSampleRealTime) / 1000, 0) : 0;
    lastSampleRealTime = now;

const DAMPING = 0.03;
    const accMs2 = (verticalFiltered / 1000) * 9.80665;

    if (Math.abs(verticalFiltered) > INTEGRATION_THRESHOLD) {
        verticalVelocity += accMs2 * dt;
    }

    verticalVelocity *= 1 - DAMPING * dt;
    if (Math.abs(verticalVelocity) < VELOCITY_EPSILON) {
        verticalVelocity = 0;
    }

    verticalPosition += verticalVelocity * dt;
    verticalPosition *= 1 - DAMPING * dt;
    if (Math.abs(verticalPosition) < POSITION_EPSILON) {
        verticalPosition = 0;
    }

    const sample = {
        timestamp: frame.timestamp,
        vertical: verticalFiltered,
        verticalRaw,
        verticalVel: verticalVelocity,
        verticalPos: verticalPosition,
        positionPlot: verticalPosition * POS_SCALE,
    };

    history.push(sample);
    if (history.length > HISTORY_LIMIT) {
        history.shift();
    }
    renderChart();
    return sample;
}

function renderChart() {
    if (!chartCtx) {
        return;
    }

    const dpr = window.devicePixelRatio || 1;
    const displayWidth = chartCanvas.clientWidth || chartCanvas.width;
    const displayHeight = chartCanvas.clientHeight || chartCanvas.height;
    const width = Math.floor(displayWidth * dpr);
    const height = Math.floor(displayHeight * dpr);
    if (chartCanvas.width !== width || chartCanvas.height !== height) {
        chartCanvas.width = width;
        chartCanvas.height = height;
    }

    chartCtx.setTransform(1, 0, 0, 1, 0, 0);
    chartCtx.scale(dpr, dpr);
    chartCtx.fillStyle = '#0f172a';
    chartCtx.fillRect(0, 0, displayWidth, displayHeight);

    if (!history.length) {
        chartCtx.fillStyle = '#94a3b8';
        chartCtx.font = '14px Inter, system-ui';
        chartCtx.fillText('No telemetry yet', 20, height / 2);
        return;
    }

    const margin = 32;
    const usableWidth = displayWidth - margin * 2;
    const usableHeight = displayHeight - margin * 2;

    const values = history.map((sample) => sample.vertical);
    const posValues = history.map((sample) => sample.positionPlot ?? 0);
    let minVal = Math.min(...values, REP_NEG_THRESHOLD * 1.5, ...posValues);
    let maxVal = Math.max(...values, REP_POS_THRESHOLD * 1.5, ...posValues);
    if (minVal === maxVal) {
        minVal -= 1;
        maxVal += 1;
    }
    const range = maxVal - minVal;

    const scaleX = (index) => {
        if (history.length === 1) {
            return margin;
        }
        return margin + (index / (history.length - 1)) * usableWidth;
    };
    const scaleY = (value) =>
        margin + (1 - (value - minVal) / range) * usableHeight;

    // grid
    chartCtx.strokeStyle = '#1e293b';
    chartCtx.lineWidth = 1;
    chartCtx.beginPath();
    const gridLines = 5;
    for (let i = 0; i <= gridLines; i += 1) {
        const y = margin + (i / gridLines) * usableHeight;
        chartCtx.moveTo(margin, y);
        chartCtx.lineTo(width - margin, y);
    }
    chartCtx.stroke();

    // thresholds
    [0, REP_NEG_THRESHOLD, REP_POS_THRESHOLD].forEach((value) => {
        if (value < minVal || value > maxVal) {
            return;
        }
        const y = scaleY(value);
        chartCtx.strokeStyle = value === 0 ? '#6366f1' : '#f97316';
        chartCtx.setLineDash(value === 0 ? [6, 4] : [4, 6]);
        chartCtx.beginPath();
        chartCtx.moveTo(margin, y);
        chartCtx.lineTo(width - margin, y);
        chartCtx.stroke();
        chartCtx.setLineDash([]);
    });

    // line for accelZ
    chartCtx.strokeStyle = '#38bdf8';
    chartCtx.lineWidth = 2;
    chartCtx.beginPath();
    history.forEach((sample, index) => {
        const x = scaleX(index);
        const y = scaleY(sample.vertical);
        if (index === 0) {
            chartCtx.moveTo(x, y);
        } else {
            chartCtx.lineTo(x, y);
        }
    });
    chartCtx.stroke();

    // vertical position overlay
    chartCtx.strokeStyle = '#4ade80';
    chartCtx.lineWidth = 2;
    chartCtx.beginPath();
    history.forEach((sample, index) => {
        const x = scaleX(index);
        const y = scaleY(sample.positionPlot ?? 0);
        if (index === 0) {
            chartCtx.moveTo(x, y);
        } else {
            chartCtx.lineTo(x, y);
        }
    });
    chartCtx.stroke();

    // rep markers
    const firstTs = history[0].timestamp;
    const lastTs = history[history.length - 1].timestamp;
    const tsRange = Math.max(lastTs - firstTs, 1);
    repEvents
        .filter((event) => event.timestamp >= firstTs)
        .forEach((event) => {
            const x = margin + ((event.timestamp - firstTs) / tsRange) * usableWidth;
            chartCtx.strokeStyle = '#fbbf24';
            chartCtx.lineWidth = 1.5;
            chartCtx.beginPath();
            chartCtx.moveTo(x, margin);
            chartCtx.lineTo(x, displayHeight - margin);
            chartCtx.stroke();
        });

    // labels
    chartCtx.fillStyle = '#cbd5f5';
    chartCtx.font = '12px Inter, system-ui';
    chartCtx.fillText(`${minVal.toFixed(0)} units`, displayWidth - margin - 90, displayHeight - margin + 18);
    chartCtx.fillText(`${maxVal.toFixed(0)} units`, displayWidth - margin - 90, margin - 8);

    chartCtx.setTransform(1, 0, 0, 1, 0, 0);
}

function updateRepDetector(sample) {
    const net = sample.netAcc;
    const now = Date.now();

    if (net <= REP_NEG_THRESHOLD) {
        repNegativePhase = true;
        repPhaseMin = Math.min(repPhaseMin, net);
    }

    const readyToCount = repNegativePhase && net >= REP_POS_THRESHOLD;
    const sufficientInterval = !lastRepRealTime || now - lastRepRealTime > MIN_REP_INTERVAL_MS;

    if (readyToCount && sufficientInterval) {
        repCount += 1;
        repLastRealTime = now;
        repNegativePhase = false;
        repPhaseMin = 0;
        repLastDeviceTs = sample.timestamp;
        repEvents.push({ timestamp: sample.timestamp });
        if (repEvents.length > REP_EVENT_LIMIT) {
            repEvents.shift();
        }
        updateRepSummary();
        renderChart();
    }

    if (!repNegativePhase && net > REP_POS_THRESHOLD) {
        repPhaseMin = 0;
    }
}

function updateRepSummary() {
    repCountEl.textContent = `Reps: ${repCount}`;
    if (repCount > 0 && firstRealTime !== null && lastRepRealTime) {
        const seconds = (lastRepRealTime - firstRealTime) / 1000;
        repLastEl.textContent = `Last rep: ${seconds.toFixed(1)} s`;
    } else {
        repLastEl.innerHTML = 'Last rep: &mdash;';
    }
}

function resetAnalysis({ resetHistory = true, resetReps = true } = {}) {
    if (resetHistory) {
        history.length = 0;
        repEvents.length = 0;
        renderChart();
    }

    if (resetReps) {
        repCount = 0;
        repLastDeviceTs = null;
        lastRepRealTime = 0;
        repNegativePhase = false;
        repPhaseMin = 0;
        updateRepSummary();
    }

    firstTimestamp = null;
    gravityVec = null;
    verticalFiltered = 0;
    verticalVelocity = 0;
    verticalPosition = 0;
    lastSampleRealTime = null;
    firstRealTime = null;
    negThresholdInput.value = REP_NEG_THRESHOLD.toString();
    posThresholdInput.value = REP_POS_THRESHOLD.toString();
}
