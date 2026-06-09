const statusText = document.getElementById("status-text");
const backendText = document.getElementById("backend-text");
const phaseText = document.getElementById("phase-text");
const selectedSlotText = document.getElementById("selected-slot");
const gearValueText = document.getElementById("gear-value");
const parkingCheckText = document.getElementById("parking-check");
const waypointProgressText = document.getElementById("waypoint-progress");
const pathLengthText = document.getElementById("path-length");
const speedValueText = document.getElementById("speed-value");
const steeringValueText = document.getElementById("steering-value");
const startButton = document.getElementById("start-button");
const resetButton = document.getElementById("reset-button");
const parkingType = document.getElementById("parking-type");
const parkingMode = document.getElementById("parking-mode");

let socket = null;
let reconnectTimer = null;
let latestState = createEmptyState();
let renderState = createEmptyState();

function createEmptyState() {
    return {
        vehicle: null,
        slots: [],
        path: [],
        status: "ready",
        telemetry: {},
    };
}

function cloneVehicle(vehicle) {
    return vehicle ? { ...vehicle } : null;
}

function cloneState(state) {
    return {
        vehicle: cloneVehicle(state.vehicle),
        slots: state.slots || [],
        path: state.path || [],
        status: state.status || "ready",
        telemetry: state.telemetry || {},
    };
}

function lerp(start, end, t) {
    return start + (end - start) * t;
}

function lerpAngle(start, end, t) {
    let delta = end - start;
    while (delta > Math.PI) {
        delta -= Math.PI * 2;
    }
    while (delta < -Math.PI) {
        delta += Math.PI * 2;
    }
    return start + delta * t;
}

function formatPhase(phase) {
    if (!phase) {
        return "Idle";
    }
    return phase
        .split("-")
        .map(token => token.charAt(0).toUpperCase() + token.slice(1))
        .join(" ");
}

function describeStatus(status) {
    if (status === "running") {
        return "Parking in progress";
    }
    if (status === "parked") {
        return "Vehicle parked";
    }
    return "Ready";
}

function describeParkingCheck(telemetry) {
    if (!telemetry.selectedSlot) {
        return "Waiting";
    }
    if (telemetry.parked) {
        return "Centered";
    }
    if (telemetry.insideSlot && telemetry.aligned) {
        return "Settling";
    }
    if (telemetry.insideSlot) {
        return "Inside Slot";
    }
    return "Approaching";
}

function updateUi(state) {
    const telemetry = state.telemetry || {};
    const total = telemetry.waypointTotal || 0;
    const current = total > 0 ? Math.min((telemetry.waypointIndex || 0) + 1, total) : 0;
    const speedKmph = state.vehicle ? Math.max(0, Math.round(Math.abs(state.vehicle.v) * 3.6)) : 0;
    const steeringDeg = state.vehicle ? (state.vehicle.steering * 180) / Math.PI : 0;

    statusText.textContent = describeStatus(state.status);
    backendText.textContent = socket?.readyState === WebSocket.OPEN ? "Connected" : "Offline";
    phaseText.textContent = formatPhase(telemetry.phase);
    selectedSlotText.textContent = telemetry.selectedSlot || "None";
    gearValueText.textContent = telemetry.gear || "N";
    parkingCheckText.textContent = describeParkingCheck(telemetry);
    waypointProgressText.textContent = `${current} / ${total}`;
    pathLengthText.textContent = `${state.path?.length || 0}`;
    speedValueText.textContent = `${speedKmph} km/h`;
    steeringValueText.textContent = `${steeringDeg.toFixed(1)} deg`;
}

function applyIncomingState(payload) {
    latestState = cloneState(payload);
    if (!renderState.vehicle && latestState.vehicle) {
        renderState = cloneState(latestState);
    }
    updateUi(latestState);
}

function setConnectionState(message, backend) {
    statusText.textContent = message;
    backendText.textContent = backend;
}

function connectWebSocket() {
    const protocol = window.location.protocol === "https:" ? "wss" : "ws";
    socket = new WebSocket(`${protocol}://${window.location.host}/ws`);

    startButton.disabled = true;
    resetButton.disabled = true;
    setConnectionState("Connecting...", "Pending");

    socket.addEventListener("open", () => {
        startButton.disabled = false;
        resetButton.disabled = false;
        updateUi(latestState);
    });

    socket.addEventListener("message", event => {
        const payload = JSON.parse(event.data);
        if (payload.error) {
            setConnectionState(payload.error, "Connected");
            return;
        }
        applyIncomingState(payload);
    });

    socket.addEventListener("close", () => {
        startButton.disabled = true;
        resetButton.disabled = true;
        setConnectionState("Disconnected", "Offline");
        if (reconnectTimer) {
            window.clearTimeout(reconnectTimer);
        }
        reconnectTimer = window.setTimeout(connectWebSocket, 1200);
    });

    socket.addEventListener("error", () => {
        setConnectionState("Connection issue", "Offline");
    });
}

function sendStart() {
    if (!socket || socket.readyState !== WebSocket.OPEN) {
        setConnectionState("Backend is not connected", "Offline");
        return;
    }

    socket.send(
        JSON.stringify({
            action: "start",
            type: parkingType.value,
            mode: parkingMode.value,
        }),
    );
    setConnectionState("Starting simulation...", "Connected");
}

function sendReset() {
    if (!socket || socket.readyState !== WebSocket.OPEN) {
        setConnectionState("Backend is not connected", "Offline");
        return;
    }

    socket.send(
        JSON.stringify({
            action: "reset",
            type: parkingType.value,
            mode: parkingMode.value,
        }),
    );
    setConnectionState("Resetting scene...", "Connected");
}

function handleParkingConfigChange() {
    sendReset();
}

function animate() {
    renderState.slots = latestState.slots;
    renderState.path = latestState.path;
    renderState.status = latestState.status;
    renderState.telemetry = latestState.telemetry;

    if (latestState.vehicle) {
        if (!renderState.vehicle) {
            renderState.vehicle = cloneVehicle(latestState.vehicle);
        } else {
            renderState.vehicle.x = lerp(renderState.vehicle.x, latestState.vehicle.x, 0.28);
            renderState.vehicle.y = lerp(renderState.vehicle.y, latestState.vehicle.y, 0.28);
            renderState.vehicle.theta = lerpAngle(renderState.vehicle.theta, latestState.vehicle.theta, 0.28);
            renderState.vehicle.steering = lerpAngle(
                renderState.vehicle.steering,
                latestState.vehicle.steering,
                0.34,
            );
            renderState.vehicle.v = lerp(renderState.vehicle.v, latestState.vehicle.v, 0.24);
            renderState.vehicle.length = latestState.vehicle.length;
            renderState.vehicle.width = latestState.vehicle.width;
        }
    }

    drawScene(renderState);
    window.requestAnimationFrame(animate);
}

startButton.addEventListener("click", sendStart);
resetButton.addEventListener("click", sendReset);
parkingType.addEventListener("change", handleParkingConfigChange);
parkingMode.addEventListener("change", handleParkingConfigChange);

window.addEventListener("load", () => {
    updateUi(renderState);
    connectWebSocket();
    window.requestAnimationFrame(animate);
});
