const canvas = document.getElementById("parking-canvas");
const ctx = canvas.getContext("2d");

const SCALE = 18;
const ROAD_CENTER_Y = canvas.height / 2;
const ROAD_HEIGHT = 6 * SCALE;
const ROAD_TOP = ROAD_CENTER_Y - ROAD_HEIGHT / 2;
const ROAD_BOTTOM = ROAD_CENTER_Y + ROAD_HEIGHT / 2;

function toPxX(value) {
    return value * SCALE;
}

function toPxY(value) {
    return value * SCALE;
}

function toPx(value) {
    return value * SCALE;
}

function roundedRectPath(x, y, width, height, radius) {
    const r = Math.min(radius, width / 2, height / 2);
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + width, y, x + width, y + height, r);
    ctx.arcTo(x + width, y + height, x, y + height, r);
    ctx.arcTo(x, y + height, x, y, r);
    ctx.arcTo(x, y, x + width, y, r);
    ctx.closePath();
}

function clearCanvas() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
}

function drawBackground() {
    ctx.fillStyle = "#1f2b3d";
    ctx.fillRect(0, 0, canvas.width, canvas.height);

    ctx.fillStyle = "#202b3c";
    ctx.fillRect(0, 0, canvas.width, 34);
    ctx.fillRect(0, canvas.height - 34, canvas.width, 34);

    ctx.fillStyle = "#33485d";
    ctx.fillRect(0, 34, canvas.width, canvas.height - 68);
}

function drawLaneArrow(centerX) {
    ctx.save();
    ctx.translate(centerX, ROAD_CENTER_Y);
    ctx.fillStyle = "rgba(208, 166, 43, 0.48)";
    ctx.beginPath();
    ctx.moveTo(-15, -5);
    ctx.lineTo(7, -5);
    ctx.lineTo(7, -10);
    ctx.lineTo(21, 0);
    ctx.lineTo(7, 10);
    ctx.lineTo(7, 5);
    ctx.lineTo(-15, 5);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
}

function drawRoad() {
    ctx.fillStyle = "#33485d";
    ctx.fillRect(0, 34, canvas.width, ROAD_TOP - 34);
    ctx.fillRect(0, ROAD_BOTTOM, canvas.width, canvas.height - ROAD_BOTTOM - 34);

    ctx.fillStyle = "#32475b";
    ctx.fillRect(0, ROAD_TOP, canvas.width, ROAD_HEIGHT);

    ctx.strokeStyle = "rgba(255, 255, 255, 0.07)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, ROAD_TOP);
    ctx.lineTo(canvas.width, ROAD_TOP);
    ctx.moveTo(0, ROAD_BOTTOM);
    ctx.lineTo(canvas.width, ROAD_BOTTOM);
    ctx.stroke();

    ctx.strokeStyle = "#f0b92b";
    ctx.lineWidth = 4;
    ctx.setLineDash([16, 12]);
    ctx.beginPath();
    ctx.moveTo(0, ROAD_CENTER_Y);
    ctx.lineTo(canvas.width, ROAD_CENTER_Y);
    ctx.stroke();
    ctx.setLineDash([]);

    for (let x = 90; x < canvas.width - 40; x += 160) {
        drawLaneArrow(x);
    }
}

function drawCarBody(lengthPx, widthPx, color, frontColor) {
    const halfLength = lengthPx / 2;
    const halfWidth = widthPx / 2;

    ctx.fillStyle = "rgba(0, 0, 0, 0.2)";
    roundedRectPath(-halfLength - 2, -halfWidth - 1.5, lengthPx + 4, widthPx + 3, 6);
    ctx.fill();

    ctx.fillStyle = color;
    ctx.strokeStyle = "rgba(230, 237, 246, 0.16)";
    ctx.lineWidth = 1;
    roundedRectPath(-halfLength, -halfWidth, lengthPx, widthPx, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#111927";
    roundedRectPath(-halfLength + 8, -halfWidth + 4, lengthPx - 16, widthPx - 8, 4);
    ctx.fill();

    ctx.fillStyle = frontColor;
    roundedRectPath(halfLength - 7, -halfWidth + 4, 5, widthPx - 8, 2);
    ctx.fill();

    ctx.fillStyle = "rgba(0, 0, 0, 0.42)";
    roundedRectPath(-halfLength + 2.5, -halfWidth - 1, 3.2, 5.6, 1.2);
    ctx.fill();
    roundedRectPath(-halfLength + 2.5, halfWidth - 4.6, 3.2, 5.6, 1.2);
    ctx.fill();
    roundedRectPath(halfLength - 5.7, -halfWidth - 1, 3.2, 5.6, 1.2);
    ctx.fill();
    roundedRectPath(halfLength - 5.7, halfWidth - 4.6, 3.2, 5.6, 1.2);
    ctx.fill();
}

function slotPalette(slot) {
    if (slot.selected) {
        return {
            fill: "rgba(243, 189, 54, 0.16)",
            stroke: "#f3bd36",
            label: "#f7d986",
        };
    }
    if (slot.occupied) {
        return {
            fill: "rgba(217, 97, 97, 0.14)",
            stroke: "#d76161",
            label: "#d7c8c8",
        };
    }
    return {
        fill: "rgba(100, 198, 124, 0.16)",
        stroke: "#64c67c",
        label: "#dbeadf",
    };
}

function drawParkedVehicle(slot) {
    if (!slot.occupant_kind) {
        return;
    }

    ctx.save();
    ctx.translate(toPxX(slot.x), toPxY(slot.y));
    ctx.rotate(((slot.occupant_heading || slot.angle) * Math.PI) / 180);
    drawCarBody(
        toPx(slot.occupant_length || 3.3),
        toPx(slot.occupant_width || 1.8),
        slot.occupant_color || "#66758d",
        "#1c2535",
    );
    ctx.restore();
}

function drawSlot(slot) {
    const palette = slotPalette(slot);
    const widthPx = toPx(slot.width);
    const heightPx = toPx(slot.height);
    const centerX = toPxX(slot.x);
    const centerY = toPxY(slot.y);

    ctx.save();
    ctx.translate(centerX, centerY);
    ctx.rotate((slot.angle * Math.PI) / 180);

    if (slot.selected) {
        ctx.shadowColor = "rgba(243, 189, 54, 0.34)";
        ctx.shadowBlur = 14;
    }

    ctx.fillStyle = palette.fill;
    roundedRectPath(-widthPx / 2, -heightPx / 2, widthPx, heightPx, 5);
    ctx.fill();

    ctx.strokeStyle = "rgba(225, 233, 244, 0.18)";
    ctx.lineWidth = 4;
    roundedRectPath(-widthPx / 2, -heightPx / 2, widthPx, heightPx, 5);
    ctx.stroke();

    ctx.strokeStyle = palette.stroke;
    ctx.lineWidth = slot.selected ? 2.6 : 2;
    roundedRectPath(-widthPx / 2, -heightPx / 2, widthPx, heightPx, 5);
    ctx.stroke();

    ctx.fillStyle = palette.label;
    ctx.font = "700 12px 'Segoe UI', sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    const labelY = heightPx > widthPx ? heightPx * 0.34 : heightPx * 0.12;
    ctx.fillText(slot.id, 0, labelY);
    ctx.restore();

    if (slot.occupied) {
        drawParkedVehicle(slot);
    }
}

function drawSmoothPath(path) {
    if (!path || path.length < 2) {
        return;
    }

    const pxPath = path.map(point => [toPxX(point[0]), toPxY(point[1])]);
    const midpoints = [];
    for (let index = 0; index < pxPath.length - 1; index += 1) {
        midpoints.push([
            (pxPath[index][0] + pxPath[index + 1][0]) / 2,
            (pxPath[index][1] + pxPath[index + 1][1]) / 2,
        ]);
    }

    ctx.save();
    ctx.strokeStyle = "rgba(94, 201, 255, 0.2)";
    ctx.lineWidth = 10;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.beginPath();
    ctx.moveTo(pxPath[0][0], pxPath[0][1]);
    for (let index = 0; index < midpoints.length - 1; index += 1) {
        ctx.quadraticCurveTo(pxPath[index + 1][0], pxPath[index + 1][1], midpoints[index][0], midpoints[index][1]);
    }
    ctx.lineTo(pxPath[pxPath.length - 1][0], pxPath[pxPath.length - 1][1]);
    ctx.stroke();

    ctx.strokeStyle = "#63cbff";
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(pxPath[0][0], pxPath[0][1]);
    for (let index = 0; index < midpoints.length - 1; index += 1) {
        ctx.quadraticCurveTo(pxPath[index + 1][0], pxPath[index + 1][1], midpoints[index][0], midpoints[index][1]);
    }
    ctx.lineTo(pxPath[pxPath.length - 1][0], pxPath[pxPath.length - 1][1]);
    ctx.stroke();
    ctx.restore();
}

function drawTarget(target) {
    if (!target) {
        return;
    }

    const x = toPxX(target.x);
    const y = toPxY(target.y);
    ctx.save();
    ctx.fillStyle = "#ffd463";
    ctx.beginPath();
    ctx.arc(x, y, 4.2, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = "rgba(255, 212, 99, 0.3)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(x, y, 12, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();
}

function drawVehicle(vehicle) {
    if (!vehicle) {
        return;
    }

    ctx.save();
    ctx.translate(toPxX(vehicle.x), toPxY(vehicle.y));
    ctx.rotate(vehicle.theta);
    drawCarBody(toPx(vehicle.length || 4.6), toPx(vehicle.width || 1.9), "#ca5a57", "#f4d572");
    ctx.restore();
}

function drawScene(state) {
    clearCanvas();
    drawBackground();
    drawRoad();

    if (state?.slots?.length) {
        state.slots.forEach(drawSlot);
    }

    if (state?.path?.length) {
        drawSmoothPath(state.path);
    }

    if (state?.telemetry?.target) {
        drawTarget(state.telemetry.target);
    }

    if (state?.vehicle) {
        drawVehicle(state.vehicle);
    }
}
