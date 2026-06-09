import asyncio
import json
import math
import time
from pathlib import Path

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from backend.controller import PathFollower, evaluate_parking
from backend.planner import (
    generate_slots,
    plan_path,
    plan_refinement_path,
    sorted_empty_slots,
)
from backend.vehicle import Vehicle

FRAME_RATE = 30.0
FRAME_DT = 1.0 / FRAME_RATE

ROOT_DIR = Path(__file__).resolve().parent.parent
FRONTEND_DIR = ROOT_DIR / "frontend"

app = FastAPI()
app.mount("/static", StaticFiles(directory=str(FRONTEND_DIR), html=True), name="static")


@app.middleware("http")
async def disable_frontend_cache(request, call_next):
    response = await call_next(request)
    if request.url.path == "/" or request.url.path.startswith("/static/"):
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate"
        response.headers["Pragma"] = "no-cache"
        response.headers["Expires"] = "0"
    return response


@app.get("/")
async def root() -> FileResponse:
    return FileResponse(str(FRONTEND_DIR / "index.html"))


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    await websocket.accept()

    vehicle = Vehicle()
    follower = PathFollower()
    slots: list[dict] = []
    path_points: list[list[float]] = []
    selected_slot: dict | None = None
    parking_type = "parallel"
    parking_mode = "forward"
    sim_status = "ready"
    simulation_running = False
    path_generated = False
    refinement_count = 0
    sim_task: asyncio.Task | None = None
    send_lock = asyncio.Lock()
    controller_status = follower.get_status(vehicle)

    def build_state() -> dict:
        selected_slot_id = next((slot["id"] for slot in slots if slot["selected"]), None)
        parking_eval = evaluate_parking(vehicle, selected_slot, slots)
        telemetry = {
            "parkingType": parking_type,
            "mode": parking_mode,
            "phase": controller_status.get("phase", "idle"),
            "selectedSlot": selected_slot_id,
            "waypointIndex": controller_status.get("waypoint_index", 0),
            "waypointTotal": controller_status.get("waypoint_total", 0),
            "remainingWaypoints": controller_status.get("remaining_waypoints", 0),
            "target": controller_status.get("target"),
            "gear": controller_status.get("gear", parking_eval["gear"]),
            "insideSlot": parking_eval["inside_slot"],
            "aligned": parking_eval["aligned"],
            "stopped": parking_eval["stopped"],
            "parked": parking_eval["parked"],
        }
        return {
            "vehicle": vehicle.get_state(),
            "slots": slots,
            "path": path_points,
            "status": sim_status,
            "telemetry": telemetry,
        }

    async def send_state() -> None:
        payload = json.dumps(build_state())
        async with send_lock:
            await websocket.send_text(payload)

    async def stop_simulation() -> None:
        nonlocal sim_task, simulation_running
        if sim_task is None:
            simulation_running = False
            return
        sim_task.cancel()
        try:
            await sim_task
        except asyncio.CancelledError:
            pass
        sim_task = None
        simulation_running = False

    async def simulation_loop() -> None:
        nonlocal controller_status, path_points, refinement_count, sim_status, simulation_running
        last_tick = time.perf_counter()

        try:
            while sim_status == "running":
                frame_start = time.perf_counter()
                dt = FRAME_DT
                last_tick = frame_start

                controller_status = follower.step(vehicle, dt)
                vehicle.update(dt)
                parking_eval = evaluate_parking(vehicle, selected_slot, slots)

                if parking_eval["parked"]:
                    vehicle.set_control(0.0, 0.0)
                    controller_status = follower.get_status(vehicle)
                    if abs(vehicle.v) < 0.08 and abs(vehicle.steering) < math.radians(1.2):
                        sim_status = "parked"
                        simulation_running = False
                elif follower.finished and selected_slot is not None:
                    if abs(vehicle.v) < 0.22:
                        refinement_path = plan_refinement_path(
                            parking_type,
                            parking_mode,
                            vehicle,
                            selected_slot,
                            slots,
                        )
                        if refinement_path and refinement_count < 6:
                            follower.set_path(refinement_path)
                            controller_status = follower.get_status(vehicle)
                            path_points = [[point["x"], point["y"]] for point in refinement_path]
                            refinement_count += 1
                        else:
                            vehicle.set_control(0.0, 0.0)
                            sim_status = "ready"
                            simulation_running = False

                await send_state()
                if sim_status != "running":
                    break

                elapsed = time.perf_counter() - frame_start
                await asyncio.sleep(max(0.0, FRAME_DT - elapsed))
        except asyncio.CancelledError:
            raise

    def reset_scene(*, new_type: str | None = None, new_mode: str | None = None) -> None:
        nonlocal slots, selected_slot, path_points, refinement_count, controller_status
        nonlocal sim_status, parking_type, parking_mode, simulation_running, path_generated

        if new_type is not None:
            parking_type = new_type
        if new_mode is not None:
            parking_mode = new_mode

        vehicle.reset()
        follower.reset()
        slots = generate_slots(parking_type)
        selected_slot = None
        path_points = []
        refinement_count = 0
        controller_status = follower.get_status(vehicle)
        sim_status = "ready"
        simulation_running = False
        path_generated = False

    try:
        reset_scene(new_type=parking_type, new_mode=parking_mode)
        await send_state()

        while True:
            payload = json.loads(await websocket.receive_text())
            action = payload.get("action")

            if action == "start":
                if sim_status == "running":
                    continue
                await stop_simulation()
                path_generated = False
                parking_type = payload.get("type", parking_type)
                parking_mode = payload.get("mode", parking_mode)
                path_points = []
                refinement_count = 0
                waypoints: list[dict] = []
                selected_slot = None
                for slot in slots:
                    slot["selected"] = False

                if not slots:
                    sim_status = "ready"
                    controller_status = follower.get_status(vehicle)
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        "empty_slots=0 selected_slot=None path_generated=False"
                    )
                    await websocket.send_text(json.dumps({"error": "No available parking"}))
                    await send_state()
                    continue

                empty_slots = sorted_empty_slots(vehicle, slots)
                slot_distances = [
                    (slot["id"], round(math.hypot(slot["x"] - vehicle.x, slot["y"] - vehicle.y), 3))
                    for slot in empty_slots
                ]
                print(
                    f"[start] type={parking_type} mode={parking_mode} "
                    f"empty_slots={len(empty_slots)} "
                    f"candidates={slot_distances}"
                )

                if not empty_slots:
                    sim_status = "ready"
                    controller_status = follower.get_status(vehicle)
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        "selected_slot=None path_generated=False"
                    )
                    await websocket.send_text(json.dumps({"error": "No available parking"}))
                    await send_state()
                    continue

                plan_started_at = time.perf_counter()
                for candidate in empty_slots:
                    candidate_path = plan_path(parking_type, parking_mode, vehicle, candidate, slots)
                    path_generated = bool(candidate_path)
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        f"trying_slot={candidate['id']} "
                        f"path_generated={path_generated} path_len={len(candidate_path)}"
                    )
                    if not candidate_path:
                        continue
                    selected_slot = candidate
                    selected_slot["selected"] = True
                    waypoints = candidate_path
                    path_generated = True
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        f"selected_slot={selected_slot['id']} "
                        f"path_generated=True planning_ms={(time.perf_counter() - plan_started_at) * 1000:.2f}"
                    )
                    break

                if selected_slot is None or not waypoints or not path_generated:
                    sim_status = "ready"
                    controller_status = follower.get_status(vehicle)
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        "selected_slot=None path_generated=False"
                    )
                    await websocket.send_text(
                        json.dumps({"error": "No available parking"})
                    )
                    await send_state()
                    continue

                follower.set_path(waypoints)
                controller_status = follower.get_status(vehicle)
                path_points = [[point["x"], point["y"]] for point in waypoints]
                path_generated = bool(path_points)

                if selected_slot is None or not path_points:
                    sim_status = "ready"
                    simulation_running = False
                    print(
                        f"[start] type={parking_type} mode={parking_mode} "
                        "selected_slot=None path_generated=False"
                    )
                    await websocket.send_text(json.dumps({"error": "No available parking"}))
                    await send_state()
                    continue

                sim_status = "running"
                simulation_running = True
                sim_task = asyncio.create_task(simulation_loop())
                await send_state()

            elif action == "reset":
                await stop_simulation()
                reset_scene(
                    new_type=payload.get("type", parking_type),
                    new_mode=payload.get("mode", parking_mode),
                )
                await send_state()

            else:
                await websocket.send_text(json.dumps({"error": "Unsupported action"}))

    except WebSocketDisconnect:
        await stop_simulation()
    except Exception as exc:
        await stop_simulation()
        print(f"WebSocket error: {exc}")
