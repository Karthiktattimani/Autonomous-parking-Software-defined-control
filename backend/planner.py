import math

from backend.parking import (
    ROAD_CENTER_Y,
    WORLD_HEIGHT,
    WORLD_WIDTH,
    away_from_road_heading,
    generate_slots,
    road_facing_heading,
    slot_axis_headings,
)
from backend.vehicle import integrate_vehicle_state


PARALLEL_REVERSE_SETUP_OFFSET = 4.7
PARALLEL_REVERSE_ARC_1_STEPS = 130
PARALLEL_REVERSE_ARC_2_STEPS = 70
PARALLEL_REVERSE_STRAIGHTEN_STEPS = 8
PARALLEL_REVERSE_STOP_STEPS = 18
PARALLEL_EDGE_FORWARD_SPEED = 2.8
PARALLEL_EDGE_FORWARD_STEPS = 125
PARALLEL_EDGE_STOP_1_STEPS = 22
PARALLEL_EDGE_ARC_1_SPEED = 1.0
PARALLEL_EDGE_ARC_1_STEER_DEG = 26.0
PARALLEL_EDGE_ARC_1_STEPS = 179
PARALLEL_EDGE_ARC_2_SPEED = 1.0
PARALLEL_EDGE_ARC_2_STEER_DEG = 35.0
PARALLEL_EDGE_ARC_2_STEPS = 133
PARALLEL_EDGE_STOP_2_STEPS = 20
ANGLED_FORWARD_PROFILES = {
    0: {"approach": 13, "stop": 13, "steer": 28.0, "align": 330, "park": 15, "park_speed": 0.65},
    1: {"approach": 69, "stop": 32, "steer": 30.0, "align": 300, "park": 41, "park_speed": 0.8},
    2: {"approach": 127, "stop": 32, "steer": 30.0, "align": 330, "park": 13, "park_speed": 0.65},
    3: {"approach": 184, "stop": 32, "steer": 30.0, "align": 300, "park": 41, "park_speed": 0.8},
    4: {"approach": 242, "stop": 32, "steer": 30.0, "align": 330, "park": 13, "park_speed": 0.65},
    5: {"approach": 299, "stop": 32, "steer": 30.0, "align": 300, "park": 41, "park_speed": 0.8},
    6: {"approach": 356, "stop": 32, "steer": 30.0, "align": 300, "park": 51, "park_speed": 0.8},
}
ANGLED_REVERSE_PROFILES = {
    0: {"approach": 119, "stop": 32, "steer": 30.0, "align": 105, "park": 307},
    1: {"approach": 176, "stop": 32, "steer": 30.0, "align": 105, "park": 306},
    2: {"approach": 234, "stop": 32, "steer": 30.0, "align": 105, "park": 307},
    3: {"approach": 291, "stop": 32, "steer": 30.0, "align": 105, "park": 306},
    4: {"approach": 349, "stop": 32, "steer": 30.0, "align": 105, "park": 307},
    5: {"approach": 406, "stop": 32, "steer": 30.0, "align": 105, "park": 306},
    6: {"approach": 464, "stop": 32, "steer": 30.0, "align": 105, "park": 307},
}


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _distance(point_a: tuple[float, float], point_b: tuple[float, float]) -> float:
    return math.hypot(point_b[0] - point_a[0], point_b[1] - point_a[1])


def _vector(angle: float) -> tuple[float, float]:
    return math.cos(angle), math.sin(angle)


def _point(
    x: float,
    y: float,
    *,
    direction: float,
    speed: float,
    phase: str,
    tolerance: float = 0.35,
    desired_heading: float | None = None,
    finish_radius: float | None = None,
    target_steering: float | None = None,
    heading: float | None = None,
    scripted: bool = False,
) -> dict:
    waypoint = {
        "x": round(x, 4),
        "y": round(y, 4),
        "direction": direction,
        "speed": speed,
        "phase": phase,
        "tolerance": tolerance,
    }
    if desired_heading is not None:
        waypoint["desired_heading"] = desired_heading
    if finish_radius is not None:
        waypoint["finish_radius"] = finish_radius
    if target_steering is not None:
        waypoint["target_steering"] = target_steering
    if heading is not None:
        waypoint["heading"] = heading
    if scripted:
        waypoint["scripted"] = True
    return waypoint


def _extend_path(path: list[dict], segment: list[dict]) -> None:
    if not segment:
        return

    start_index = 0
    if path:
        previous = path[-1]
        first = segment[0]
        if (
            abs(previous["x"] - first["x"]) < 1e-5
            and abs(previous["y"] - first["y"]) < 1e-5
            and previous.get("direction") == first.get("direction")
        ):
            start_index = 1
    path.extend(segment[start_index:])


def _line_points(
    start: tuple[float, float],
    end: tuple[float, float],
    *,
    step: float,
    direction: float,
    speed: float,
    phase: str,
    tolerance: float = 0.35,
    target_steering: float | None = 0.0,
) -> list[dict]:
    distance = _distance(start, end)
    samples = max(1, int(distance / max(step, 0.05)))
    points: list[dict] = []
    for index in range(samples + 1):
        ratio = index / samples
        x = start[0] + (end[0] - start[0]) * ratio
        y = start[1] + (end[1] - start[1]) * ratio
        points.append(
            _point(
                x,
                y,
                direction=direction,
                speed=speed,
                phase=phase,
                tolerance=tolerance,
                target_steering=target_steering,
            )
        )
    return points


def _cubic_bezier(
    start: tuple[float, float],
    control_1: tuple[float, float],
    control_2: tuple[float, float],
    end: tuple[float, float],
    *,
    step: float,
    direction: float,
    speed: float,
    phase: str,
    tolerance: float = 0.3,
) -> list[dict]:
    estimate = (
        _distance(start, control_1)
        + _distance(control_1, control_2)
        + _distance(control_2, end)
    )
    samples = max(10, int(estimate / max(step, 0.05)))
    points: list[dict] = []
    for index in range(samples + 1):
        t = index / samples
        omt = 1.0 - t
        x = (
            omt**3 * start[0]
            + 3.0 * omt**2 * t * control_1[0]
            + 3.0 * omt * t**2 * control_2[0]
            + t**3 * end[0]
        )
        y = (
            omt**3 * start[1]
            + 3.0 * omt**2 * t * control_1[1]
            + 3.0 * omt * t**2 * control_2[1]
            + t**3 * end[1]
        )
        points.append(
            _point(
                x,
                y,
                direction=direction,
                speed=speed,
                phase=phase,
                tolerance=tolerance,
            )
        )
    return points


def _annotate_final_section(
    path: list[dict],
    heading: float,
    *,
    finish_radius: float = 0.22,
    slow_speed: float = 0.45,
) -> list[dict]:
    if not path:
        return path

    tail_count = min(8, len(path))
    for index in range(len(path) - tail_count, len(path)):
        path[index]["desired_heading"] = heading
        path[index]["speed"] = min(path[index]["speed"], slow_speed)
        path[index]["tolerance"] = min(path[index]["tolerance"], 0.22)
        if path[index].get("phase") in {"align", "straighten", "refine-align"}:
            path[index]["target_steering"] = 0.0

    path[-1]["desired_heading"] = heading
    path[-1]["finish_radius"] = finish_radius
    path[-1]["speed"] = min(path[-1]["speed"], slow_speed * 0.75)
    path[-1]["tolerance"] = min(path[-1]["tolerance"], 0.18)
    path[-1]["target_steering"] = 0.0
    return path


def _simulate_bicycle_step(
    x: float,
    y: float,
    theta: float,
    speed: float,
    steering: float,
    dt: float,
    wheelbase: float,
) -> tuple[float, float, float]:
    x += speed * math.cos(theta) * dt
    y += speed * math.sin(theta) * dt
    theta = normalize_angle(theta + (speed / wheelbase) * math.tan(steering) * dt)
    return x, y, theta


def _simulated_segment(
    start_pose: tuple[float, float, float],
    vehicle,
    *,
    direction: float,
    speed: float,
    steering: float,
    steps: int,
    phase: str,
    dt: float = 0.18,
    tolerance: float = 0.28,
) -> tuple[list[dict], tuple[float, float, float]]:
    x, y, theta = start_pose
    points: list[dict] = []
    signed_speed = speed * direction
    for _ in range(steps):
        x, y, theta = _simulate_bicycle_step(
            x,
            y,
            theta,
            signed_speed,
            steering,
            dt,
            vehicle.wheelbase,
        )
        points.append(
            _point(
                x,
                y,
                direction=direction,
                speed=speed,
                phase=phase,
                tolerance=tolerance,
                target_steering=steering,
            )
        )
    return points, (x, y, theta)


def _controlled_segment(
    start_state: tuple[float, float, float, float, float],
    vehicle,
    *,
    target_speed: float,
    target_steering: float,
    steps: int,
    phase: str,
    dt: float = 1.0 / 30.0,
    tolerance: float = 0.28,
) -> tuple[list[dict], tuple[float, float, float, float, float]]:
    x, y, theta, speed, steering = start_state
    points: list[dict] = []
    direction = -1.0 if target_speed < 0.0 else 1.0
    for _ in range(steps):
        x, y, theta, speed, steering = integrate_vehicle_state(
            x,
            y,
            theta,
            speed,
            steering,
            target_speed,
            target_steering,
            dt,
            wheelbase=vehicle.wheelbase,
            max_steer=vehicle.max_steer,
            max_speed=vehicle.max_speed,
            max_reverse_speed=vehicle.max_reverse_speed,
            max_accel=vehicle.max_accel,
            max_brake=vehicle.max_brake,
            max_steer_rate=vehicle.max_steer_rate,
        )
        points.append(
            _point(
                x,
                y,
                direction=direction,
                speed=abs(target_speed),
                phase=phase,
                tolerance=tolerance,
                target_steering=target_steering,
                heading=theta,
                scripted=True,
            )
        )
    return points, (x, y, theta, speed, steering)


def _oriented_box_corners(
    center_x: float,
    center_y: float,
    angle: float,
    size_x: float,
    size_y: float,
) -> list[tuple[float, float]]:
    half_x = size_x / 2.0
    half_y = size_y / 2.0
    local_corners = [
        (half_x, half_y),
        (half_x, -half_y),
        (-half_x, -half_y),
        (-half_x, half_y),
    ]

    cos_angle = math.cos(angle)
    sin_angle = math.sin(angle)
    corners: list[tuple[float, float]] = []
    for local_x, local_y in local_corners:
        world_x = center_x + local_x * cos_angle - local_y * sin_angle
        world_y = center_y + local_x * sin_angle + local_y * cos_angle
        corners.append((world_x, world_y))
    return corners


def _polygon_axes(corners: list[tuple[float, float]]) -> list[tuple[float, float]]:
    axes: list[tuple[float, float]] = []
    for index in range(len(corners)):
        next_index = (index + 1) % len(corners)
        edge_x = corners[next_index][0] - corners[index][0]
        edge_y = corners[next_index][1] - corners[index][1]
        axis_x = -edge_y
        axis_y = edge_x
        length = math.hypot(axis_x, axis_y)
        if length > 1e-6:
            axes.append((axis_x / length, axis_y / length))
    return axes


def _project_polygon(
    corners: list[tuple[float, float]],
    axis: tuple[float, float],
) -> tuple[float, float]:
    projections = [corner[0] * axis[0] + corner[1] * axis[1] for corner in corners]
    return min(projections), max(projections)


def _corners_bounds(corners: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [corner[0] for corner in corners]
    ys = [corner[1] for corner in corners]
    return min(xs), max(xs), min(ys), max(ys)


def _boxes_overlap(
    corners_a: list[tuple[float, float]],
    corners_b: list[tuple[float, float]],
) -> bool:
    for axis in _polygon_axes(corners_a) + _polygon_axes(corners_b):
        min_a, max_a = _project_polygon(corners_a, axis)
        min_b, max_b = _project_polygon(corners_b, axis)
        if max_a < min_b or max_b < min_a:
            return False
    return True


def _pose_inside_slot(
    x: float,
    y: float,
    theta: float,
    length: float,
    width: float,
    slot: dict,
    margin: float = 0.08,
) -> bool:
    vehicle_corners = _oriented_box_corners(x, y, theta, length, width)
    rotation = math.radians(slot["angle"])
    cos_rotation = math.cos(-rotation)
    sin_rotation = math.sin(-rotation)
    half_width = slot["width"] / 2.0 - margin
    half_height = slot["height"] / 2.0 - margin

    for corner_x, corner_y in vehicle_corners:
        offset_x = corner_x - slot["x"]
        offset_y = corner_y - slot["y"]
        local_x = offset_x * cos_rotation - offset_y * sin_rotation
        local_y = offset_x * sin_rotation + offset_y * cos_rotation
        if abs(local_x) > half_width or abs(local_y) > half_height:
            return False
    return True


def _point_heading(path: list[dict], index: int) -> float:
    point = path[index]
    if point.get("heading") is not None:
        return point["heading"]
    if point.get("desired_heading") is not None and index >= len(path) - 4:
        return point["desired_heading"]

    current_direction = -1.0 if point.get("direction", 1.0) < 0.0 else 1.0
    previous_point: dict | None = None
    next_point: dict | None = None

    for candidate_index in range(index - 1, -1, -1):
        candidate = path[candidate_index]
        if (-1.0 if candidate.get("direction", 1.0) < 0.0 else 1.0) != current_direction:
            break
        if _distance((point["x"], point["y"]), (candidate["x"], candidate["y"])) > 0.02:
            previous_point = candidate
            break

    for candidate_index in range(index + 1, len(path)):
        candidate = path[candidate_index]
        if (-1.0 if candidate.get("direction", 1.0) < 0.0 else 1.0) != current_direction:
            break
        if _distance((point["x"], point["y"]), (candidate["x"], candidate["y"])) > 0.02:
            next_point = candidate
            break

    if previous_point and next_point:
        dx = next_point["x"] - previous_point["x"]
        dy = next_point["y"] - previous_point["y"]
    elif next_point:
        dx = next_point["x"] - point["x"]
        dy = next_point["y"] - point["y"]
    elif previous_point:
        dx = point["x"] - previous_point["x"]
        dy = point["y"] - previous_point["y"]
    else:
        dx = 1.0
        dy = 0.0

    heading = math.atan2(dy, dx)
    if current_direction < 0.0:
        heading = normalize_angle(heading + math.pi)
    return heading


def _path_is_valid(
    path: list[dict],
    vehicle,
    selected_slot: dict,
    slots: list[dict],
    target_heading: float,
) -> bool:
    if not path:
        return False

    clearance_length = vehicle.length + 0.35
    clearance_width = vehicle.width + 0.25
    obstacles = [slot for slot in slots if slot["occupied"] and slot["id"] != selected_slot["id"]]
    obstacle_shapes = []
    for obstacle in obstacles:
        obstacle_heading = obstacle.get("occupant_heading")
        if obstacle_heading is None:
            obstacle_heading = obstacle["angle"]
        obstacle_angle = math.radians(obstacle_heading)
        obstacle_size_x = obstacle.get("occupant_length") or obstacle["width"]
        obstacle_size_y = obstacle.get("occupant_width") or obstacle["height"]
        corners = _oriented_box_corners(
            obstacle["x"],
            obstacle["y"],
            obstacle_angle,
            obstacle_size_x + 0.18,
            obstacle_size_y + 0.18,
        )
        obstacle_shapes.append((corners, _corners_bounds(corners)))

    sample_stride = 1
    if abs(selected_slot.get("angle", 0.0)) > 1.0 and len(path) > 240:
        sample_stride = 3

    for index, point in enumerate(path):
        if sample_stride > 1 and index < len(path) - 18 and index % sample_stride != 0:
            continue

        x = point["x"]
        y = point["y"]
        if x < 1.0 or x > WORLD_WIDTH - 1.0 or y < 1.0 or y > WORLD_HEIGHT - 1.0:
            return False

        theta = _point_heading(path, index)
        vehicle_corners = _oriented_box_corners(x, y, theta, clearance_length, clearance_width)
        vehicle_bounds = _corners_bounds(vehicle_corners)
        for obstacle_corners, obstacle_bounds in obstacle_shapes:
            if (
                vehicle_bounds[1] < obstacle_bounds[0]
                or obstacle_bounds[1] < vehicle_bounds[0]
                or vehicle_bounds[3] < obstacle_bounds[2]
                or obstacle_bounds[3] < vehicle_bounds[2]
            ):
                continue
            if _boxes_overlap(vehicle_corners, obstacle_corners):
                return False

    final = path[-1]
    final_heading = _point_heading(path, len(path) - 1)
    if not _pose_inside_slot(
        final["x"],
        final["y"],
        final_heading,
        vehicle.length,
        vehicle.width,
        selected_slot,
    ):
        return False

    if abs(normalize_angle(final_heading - target_heading)) > math.radians(10.0):
        return False

    return True


def _path_points_clear(
    points: list[dict],
    vehicle,
    selected_slot: dict,
    slots: list[dict] | None,
) -> bool:
    if not points:
        return False
    if slots is None:
        return True

    clearance_length = vehicle.length + 0.35
    clearance_width = vehicle.width + 0.25
    obstacles = [slot for slot in slots if slot["occupied"] and slot["id"] != selected_slot["id"]]

    for point in points:
        x = point["x"]
        y = point["y"]
        if x < 1.0 or x > WORLD_WIDTH - 1.0 or y < 1.0 or y > WORLD_HEIGHT - 1.0:
            return False

        theta = point.get("heading")
        if theta is None:
            theta = point.get("desired_heading", 0.0)
        vehicle_corners = _oriented_box_corners(
            x,
            y,
            theta,
            clearance_length,
            clearance_width,
        )
        for obstacle in obstacles:
            obstacle_heading = obstacle.get("occupant_heading")
            if obstacle_heading is None:
                obstacle_heading = obstacle["angle"]
            obstacle_angle = math.radians(obstacle_heading)
            obstacle_size_x = obstacle.get("occupant_length") or obstacle["width"]
            obstacle_size_y = obstacle.get("occupant_width") or obstacle["height"]
            slot_corners = _oriented_box_corners(
                obstacle["x"],
                obstacle["y"],
                obstacle_angle,
                obstacle_size_x + 0.18,
                obstacle_size_y + 0.18,
            )
            if _boxes_overlap(vehicle_corners, slot_corners):
                return False

    return True


def _setup_x_for_slot(vehicle, slot: dict, setup_offset: float) -> float:
    return min(WORLD_WIDTH - 1.1, max(vehicle.x + 0.25, slot["x"] + setup_offset))


def _search_state_score(
    parking_type: str,
    slot: dict,
    target_heading: float,
    state: tuple[float, float, float, float, float],
) -> float:
    x, y, theta, speed, steering = state
    x_error = abs(slot["x"] - x)
    y_error = abs(slot["y"] - y)
    heading_error = abs(normalize_angle(theta - target_heading))

    cost = _distance((x, y), (slot["x"], slot["y"]))
    cost += heading_error * 2.8
    cost += abs(speed) * 0.35
    cost += abs(steering) * 0.25
    if parking_type == "parallel":
        cost += y_error * 1.85 + x_error * 0.35
    else:
        cost += y_error * 0.9 + x_error * 0.55
    return cost


def _attempt_script_finish(
    parking_type: str,
    mode: str,
    base_path: list[dict],
    state: tuple[float, float, float, float, float],
    vehicle,
    slot: dict,
    slots: list[dict] | None,
    *,
    target_heading: float,
    finish_speed_candidates: tuple[float, ...],
    finish_radius: float,
) -> list[dict]:
    heading_error = abs(normalize_angle(state[2] - target_heading))
    if heading_error > math.radians(48.0):
        return []

    direction = -1.0 if mode == "reverse" else 1.0
    best_path: list[dict] = []
    best_cost = float("inf")

    for finish_speed in finish_speed_candidates:
        path = list(base_path)
        current_state = state

        if not _pose_inside_slot(
            current_state[0],
            current_state[1],
            current_state[2],
            vehicle.length,
            vehicle.width,
            slot,
            margin=0.1,
        ):
            segment, current_state, ok = _controlled_until(
                current_state,
                vehicle,
                target_speed=finish_speed * direction,
                target_steering=0.0,
                phase="parking-maneuver",
                condition=lambda current, _: _distance((current[0], current[1]), (slot["x"], slot["y"])) <= 0.16
                or _pose_inside_slot(
                    current[0],
                    current[1],
                    target_heading,
                    vehicle.length,
                    vehicle.width,
                    slot,
                    margin=0.08,
                ),
                max_steps=480,
                tolerance=0.12,
                desired_heading=target_heading,
            )
            if not ok or not _path_points_clear(segment, vehicle, slot, slots):
                continue
            _extend_path(path, segment)

        path, current_state, ok = _stop_and_center(path, current_state, vehicle, target_heading)
        if not ok:
            continue
        if not _path_points_clear(path[-min(180, len(path)) :], vehicle, slot, slots):
            continue

        _finish_path(path, target_heading, finish_radius=finish_radius)
        if slots is not None and not _path_is_valid(path, vehicle, slot, slots, target_heading):
            continue

        cost = _search_state_score(parking_type, slot, target_heading, current_state)
        if cost < best_cost:
            best_cost = cost
            best_path = path

    return best_path


def _build_scripted_search_path(
    parking_type: str,
    mode: str,
    vehicle,
    slot: dict,
    slots: list[dict] | None,
    *,
    setup_offsets: tuple[float, ...],
    phases: tuple[dict, ...],
    finish_speed_candidates: tuple[float, ...],
    finish_radius: float = 0.14,
    beam_width: int = 10,
) -> tuple[list[dict], float]:
    target_heading = _parallel_heading() if parking_type == "parallel" else _generic_target_heading(parking_type, mode, slot)
    motion_direction = -1.0 if mode == "reverse" else 1.0
    best_path: list[dict] = []
    best_cost = float("inf")

    for setup_offset in setup_offsets:
        setup_x = _setup_x_for_slot(vehicle, slot, setup_offset)
        root_path: list[dict] = []
        root_state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)

        root_path, root_state, ok = _approach_to_x(root_path, root_state, vehicle, setup_x)
        if not ok or not _path_points_clear(root_path, vehicle, slot, slots):
            continue
        root_path, root_state, ok = _stop_and_center(root_path, root_state, vehicle, target_heading)
        if not ok or not _path_points_clear(root_path[-min(160, len(root_path)) :], vehicle, slot, slots):
            continue

        completed = _attempt_script_finish(
            parking_type,
            mode,
            root_path,
            root_state,
            vehicle,
            slot,
            slots,
            target_heading=target_heading,
            finish_speed_candidates=finish_speed_candidates,
            finish_radius=finish_radius,
        )
        if completed:
            return completed, target_heading

        beam = [
            {
                "path": root_path,
                "state": root_state,
                "score": _search_state_score(parking_type, slot, target_heading, root_state),
            }
        ]

        for phase_index, phase in enumerate(phases):
            next_beam: list[dict] = []
            seen: dict[tuple[float, float, float], float] = {}

            for candidate in beam:
                for speed in phase["speed_candidates"]:
                    target_speed = speed * motion_direction
                    for steer_sign in phase["steer_signs"]:
                        if abs(steer_sign) < 1e-6:
                            steering_options = (0.0,)
                        else:
                            steering_options = phase["steer_candidates"]
                        for steer_deg in steering_options:
                            target_steering = math.radians(slot["side"] * steer_sign * steer_deg)
                            for steps in phase["step_candidates"]:
                                segment, next_state = _controlled_segment(
                                    candidate["state"],
                                    vehicle,
                                    target_speed=target_speed,
                                    target_steering=target_steering,
                                    steps=steps,
                                    phase=phase["phase"],
                                    tolerance=phase.get("tolerance", 0.14),
                                )
                                if not _path_points_clear(segment, vehicle, slot, slots):
                                    continue

                                next_path = list(candidate["path"])
                                _extend_path(next_path, segment)

                                completed = _attempt_script_finish(
                                    parking_type,
                                    mode,
                                    next_path,
                                    next_state,
                                    vehicle,
                                    slot,
                                    slots,
                                    target_heading=target_heading,
                                    finish_speed_candidates=finish_speed_candidates,
                                    finish_radius=finish_radius,
                                )
                                if completed:
                                    finished_cost = _search_state_score(
                                        parking_type,
                                        slot,
                                        target_heading,
                                        next_state,
                                    )
                                    if finished_cost < best_cost:
                                        best_cost = finished_cost
                                        best_path = completed
                                    continue

                                score = _search_state_score(
                                    parking_type,
                                    slot,
                                    target_heading,
                                    next_state,
                                )
                                score += (phase_index + 1) * 0.08
                                score += abs(target_steering) * 0.1
                                score += steps * 0.0015
                                key = (
                                    round(next_state[0], 1),
                                    round(next_state[1], 1),
                                    round(next_state[2], 1),
                                )
                                previous = seen.get(key)
                                if previous is not None and previous <= score:
                                    continue
                                seen[key] = score
                                next_beam.append(
                                    {
                                        "path": next_path,
                                        "state": next_state,
                                        "score": score,
                                    }
                                )

            if not next_beam:
                break
            next_beam.sort(key=lambda item: item["score"])
            beam = next_beam[:beam_width]

    return best_path, target_heading


def _parallel_front_neighbor(slot: dict, slots: list[dict]) -> dict | None:
    target_column = slot["column"] + 1
    for candidate in slots:
        if candidate["rowIndex"] == slot["rowIndex"] and candidate["column"] == target_column:
            return candidate
    return None


def _parallel_edge_slot_available(slot: dict, slots: list[dict]) -> bool:
    if slot["column"] != 0:
        return False
    front_neighbor = _parallel_front_neighbor(slot, slots)
    return front_neighbor is None or not front_neighbor["occupied"]


def sorted_empty_slots(vehicle, slots: list[dict]) -> list[dict]:
    empty_slots = [slot for slot in slots if not slot["occupied"]]
    ordered_slots = sorted(
        empty_slots,
        key=lambda slot: (
            math.hypot(slot["x"] - vehicle.x, slot["y"] - vehicle.y),
            slot["id"],
        ),
    )
    if ordered_slots:
        ordered_distances = [
            (slot["id"], round(math.hypot(slot["x"] - vehicle.x, slot["y"] - vehicle.y), 3))
            for slot in ordered_slots
        ]
        print(f"[planner] empty_slot_order={ordered_distances}")
    else:
        print("[planner] empty_slot_order=[]")
    return ordered_slots


def select_nearest_slot(vehicle, slots: list[dict]) -> dict | None:
    ordered_slots = sorted_empty_slots(vehicle, slots)
    if not ordered_slots:
        return None
    return ordered_slots[0]


def _parallel_heading() -> float:
    return 0.0


def _generic_target_heading(parking_type: str, mode: str, slot: dict) -> float:
    if parking_type == "parallel":
        return _parallel_heading()
    if mode == "reverse":
        return road_facing_heading(slot)
    return away_from_road_heading(slot)


SCRIPT_DT = 1.0 / 30.0
ENTRY_HEADING_TOLERANCE = math.radians(9.0)
SETTLED_SPEED_TOLERANCE = 0.03
SETTLED_STEER_TOLERANCE = math.radians(1.0)


def _state_cost(state: tuple[float, float, float, float, float], slot: dict, target_heading: float) -> float:
    x, y, theta, _, _ = state
    return _distance((x, y), (slot["x"], slot["y"])) + abs(normalize_angle(theta - target_heading)) * 2.4


def _is_settled(state: tuple[float, float, float, float, float], _: int) -> bool:
    return abs(state[3]) <= SETTLED_SPEED_TOLERANCE and abs(state[4]) <= SETTLED_STEER_TOLERANCE


def _controlled_until(
    start_state: tuple[float, float, float, float, float],
    vehicle,
    *,
    target_speed: float,
    target_steering: float,
    phase: str,
    condition,
    max_steps: int,
    tolerance: float,
    desired_heading: float | None = None,
    dt: float = SCRIPT_DT,
) -> tuple[list[dict], tuple[float, float, float, float, float], bool]:
    x, y, theta, speed, steering = start_state
    points: list[dict] = []
    direction = -1.0 if target_speed < -1e-6 else 1.0

    for step_index in range(1, max_steps + 1):
        x, y, theta, speed, steering = integrate_vehicle_state(
            x,
            y,
            theta,
            speed,
            steering,
            target_speed,
            target_steering,
            dt,
            wheelbase=vehicle.wheelbase,
            max_steer=vehicle.max_steer,
            max_speed=vehicle.max_speed,
            max_reverse_speed=vehicle.max_reverse_speed,
            max_accel=vehicle.max_accel,
            max_brake=vehicle.max_brake,
            max_steer_rate=vehicle.max_steer_rate,
        )
        point = _point(
            x,
            y,
            direction=direction,
            speed=abs(target_speed),
            phase=phase,
            tolerance=tolerance,
            target_steering=target_steering,
            heading=theta,
            scripted=True,
        )
        if desired_heading is not None:
            point["desired_heading"] = desired_heading
        points.append(point)
        state = (x, y, theta, speed, steering)
        if condition(state, step_index):
            return points, state, True

    return points, (x, y, theta, speed, steering), False


def _approach_to_x(
    path: list[dict],
    state: tuple[float, float, float, float, float],
    vehicle,
    target_x: float,
    *,
    speed: float = 2.8,
) -> tuple[list[dict], tuple[float, float, float, float, float], bool]:
    if target_x <= state[0] + 0.02:
        return path, state, True
    remaining_distance = max(0.0, target_x - state[0])
    max_steps = max(
        360,
        min(
            720,
            int(remaining_distance / max(speed, 0.4) / SCRIPT_DT) + 180,
        ),
    )
    segment, state, ok = _controlled_until(
        state,
        vehicle,
        target_speed=speed,
        target_steering=0.0,
        phase="approach",
        condition=lambda current, _: current[0] >= target_x,
        max_steps=max_steps,
        tolerance=0.22,
    )
    _extend_path(path, segment)
    return path, state, ok


def _stop_and_center(
    path: list[dict],
    state: tuple[float, float, float, float, float],
    vehicle,
    desired_heading: float,
) -> tuple[list[dict], tuple[float, float, float, float, float], bool]:
    segment, state, ok = _controlled_until(
        state,
        vehicle,
        target_speed=0.0,
        target_steering=0.0,
        phase="transition-stop",
        condition=_is_settled,
        max_steps=120,
        tolerance=0.1,
        desired_heading=desired_heading,
    )
    _extend_path(path, segment)
    return path, state, ok


def _finish_path(
    path: list[dict],
    heading: float,
    *,
    finish_radius: float = 0.14,
) -> list[dict]:
    if not path:
        return path
    tail_count = min(12, len(path))
    for index in range(len(path) - tail_count, len(path)):
        path[index]["desired_heading"] = heading
        if path[index].get("phase") in {"transition-stop", "parking-maneuver"}:
            path[index]["target_steering"] = 0.0
    path[-1]["desired_heading"] = heading
    path[-1]["target_steering"] = 0.0
    path[-1]["finish_radius"] = finish_radius
    path[-1]["tolerance"] = min(path[-1].get("tolerance", 0.12), 0.1)
    return path


def _build_staged_slot_entry_path(
    parking_type: str,
    mode: str,
    vehicle,
    slot: dict,
    slots: list[dict] | None,
    *,
    setup_offsets: tuple[float, ...],
    steer_candidates: tuple[float, ...],
    arc_speed_candidates: tuple[float, ...],
    straight_speed_candidates: tuple[float, ...],
) -> tuple[list[dict], float]:
    final_heading = _generic_target_heading(parking_type, mode, slot)
    direction = -1.0 if mode == "reverse" else 1.0
    best_path: list[dict] = []
    best_cost = float("inf")

    for setup_offset in setup_offsets:
        setup_x = min(WORLD_WIDTH - 1.1, max(vehicle.x + 0.25, slot["x"] + setup_offset))
        for steer_deg in steer_candidates:
            target_steering = math.radians(slot["side"] * steer_deg)
            for arc_speed in arc_speed_candidates:
                for straight_speed in straight_speed_candidates:
                    state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)
                    path: list[dict] = []

                    path, state, ok = _approach_to_x(path, state, vehicle, setup_x)
                    if not ok:
                        continue
                    path, state, ok = _stop_and_center(path, state, vehicle, final_heading)
                    if not ok:
                        continue

                    segment, state, ok = _controlled_until(
                        state,
                        vehicle,
                        target_speed=arc_speed * direction,
                        target_steering=target_steering,
                        phase="alignment",
                        condition=lambda current, _: abs(normalize_angle(current[2] - final_heading))
                        <= ENTRY_HEADING_TOLERANCE,
                        max_steps=700,
                        tolerance=0.16,
                        desired_heading=final_heading,
                    )
                    _extend_path(path, segment)
                    if not ok:
                        continue

                    if _pose_inside_slot(
                        state[0],
                        state[1],
                        state[2],
                        vehicle.length,
                        vehicle.width,
                        slot,
                        margin=0.12,
                    ):
                        continue

                    segment, state, ok = _controlled_until(
                        state,
                        vehicle,
                        target_speed=straight_speed * direction,
                        target_steering=0.0,
                        phase="parking-maneuver",
                        condition=lambda current, _: _distance((current[0], current[1]), (slot["x"], slot["y"]))
                        <= 0.14,
                        max_steps=500,
                        tolerance=0.12,
                        desired_heading=final_heading,
                    )
                    _extend_path(path, segment)
                    if not ok:
                        continue

                    path, state, ok = _stop_and_center(path, state, vehicle, final_heading)
                    if not ok:
                        continue

                    _finish_path(path, final_heading)
                    if slots is not None and not _path_is_valid(path, vehicle, slot, slots, final_heading):
                        continue

                    cost = _state_cost(state, slot, final_heading)
                    cost += abs(setup_offset) * 0.02
                    if cost < best_cost:
                        best_cost = cost
                        best_path = path

    return best_path, final_heading


def _build_parallel_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    final_heading = _parallel_heading()
    best_path: list[dict] = []
    best_cost = float("inf")

    for setup_offset in (5.0, 5.35, 5.7):
        setup_x = min(WORLD_WIDTH - 1.1, max(vehicle.x + 0.35, slot["x"] + setup_offset))
        state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)
        path: list[dict] = []

        path, state, ok = _approach_to_x(path, state, vehicle, setup_x)
        if not ok:
            continue
        path, state, ok = _stop_and_center(path, state, vehicle, final_heading)
        if not ok:
            continue

        segment, state, ok = _controlled_until(
            state,
            vehicle,
            target_speed=-0.75,
            target_steering=math.radians(slot["side"] * 28.0),
            phase="alignment",
            condition=lambda current, _: abs(current[2]) >= math.radians(66.0),
            max_steps=260,
            tolerance=0.16,
            desired_heading=final_heading,
        )
        _extend_path(path, segment)
        if not ok:
            continue

        segment, state, ok = _controlled_until(
            state,
            vehicle,
            target_speed=-0.75,
            target_steering=math.radians(-slot["side"] * 30.0),
            phase="parking-maneuver",
            condition=lambda current, _: abs(current[2]) <= math.radians(5.0)
            and abs(current[1] - slot["y"]) <= 0.2,
            max_steps=260,
            tolerance=0.12,
            desired_heading=final_heading,
        )
        _extend_path(path, segment)
        if not ok:
            continue

        path, state, ok = _stop_and_center(path, state, vehicle, final_heading)
        if not ok:
            continue

        _finish_path(path, final_heading, finish_radius=0.12)
        if slots is not None and not _path_is_valid(path, vehicle, slot, slots, final_heading):
            continue

        cost = _state_cost(state, slot, final_heading)
        if cost < best_cost:
            best_cost = cost
            best_path = path

    return best_path, final_heading


def _build_parallel_forward_arc_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    final_heading = _parallel_heading()
    best_path: list[dict] = []
    best_cost = float("inf")

    def evaluate_candidate(
        setup_offset: float,
        steer_deg: float,
        speed: float,
        arc_1_steps: int,
        arc_2_steps: int,
        post_steps: int,
    ) -> list[dict]:
        path: list[dict] = []
        state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)

        setup_x = _setup_x_for_slot(vehicle, slot, setup_offset)
        path, state, ok = _approach_to_x(path, state, vehicle, setup_x)
        if not ok or not _path_points_clear(path, vehicle, slot, slots):
            return []
        path, state, ok = _stop_and_center(path, state, vehicle, final_heading)
        if not ok or not _path_points_clear(path[-min(180, len(path)) :], vehicle, slot, slots):
            return []

        segment_1, state_after_arc_1 = _controlled_segment(
            state,
            vehicle,
            target_speed=speed,
            target_steering=math.radians(slot["side"] * steer_deg),
            steps=arc_1_steps,
            phase="alignment",
            tolerance=0.16,
        )
        if not _path_points_clear(segment_1, vehicle, slot, slots):
            return []
        _extend_path(path, segment_1)

        segment_2, candidate_state = _controlled_segment(
            state_after_arc_1,
            vehicle,
            target_speed=speed,
            target_steering=math.radians(-slot["side"] * steer_deg),
            steps=arc_2_steps,
            phase="parking-maneuver",
            tolerance=0.12,
        )
        if not _path_points_clear(segment_2, vehicle, slot, slots):
            return []
        _extend_path(path, segment_2)

        if post_steps > 0:
            segment_3, candidate_state = _controlled_segment(
                candidate_state,
                vehicle,
                target_speed=min(speed, 0.45),
                target_steering=0.0,
                steps=post_steps,
                phase="straighten",
                tolerance=0.12,
            )
            if not _path_points_clear(segment_3, vehicle, slot, slots):
                return []
            _extend_path(path, segment_3)

        path, candidate_state, ok = _stop_and_center(path, candidate_state, vehicle, final_heading)
        if not ok:
            return []

        _finish_path(path, final_heading, finish_radius=0.12)
        if slots is not None and not _path_is_valid(path, vehicle, slot, slots, final_heading):
            return []
        return path

    compact_candidates = (
        (-8.0, 28.0, 0.7, 200, 190, 0),
        (-8.0, 28.0, 0.7, 200, 190, 18),
        (-9.0, 28.0, 0.7, 200, 190, 0),
        (-7.0, 28.0, 0.7, 200, 190, 0),
        (-8.0, 28.0, 0.75, 180, 180, 0),
        (1.0, 24.0, 0.65, 120, 120, 0),
        (3.0, 24.0, 0.65, 120, 120, 18),
        (-1.0, 24.0, 0.65, 120, 120, 0),
    )

    for setup_offset, steer_deg, speed, arc_1_steps, arc_2_steps, post_steps in compact_candidates:
        candidate_path = evaluate_candidate(
            setup_offset,
            steer_deg,
            speed,
            arc_1_steps,
            arc_2_steps,
            post_steps,
        )
        if not candidate_path:
            continue

        cost = _state_cost(
            (
                candidate_path[-1]["x"],
                candidate_path[-1]["y"],
                final_heading,
                0.0,
                0.0,
            ),
            slot,
            final_heading,
        )
        cost += abs(setup_offset) * 0.04
        cost += abs(steer_deg - 28.0) * 0.02
        if cost < best_cost:
            best_cost = cost
            best_path = candidate_path

    return best_path, final_heading


def _build_parallel_reverse_path(vehicle, slot: dict, slots: list[dict] | None) -> tuple[list[dict], float]:
    path, target_heading = _build_parallel_path(vehicle, slot, slots)
    if path:
        return path, target_heading
    return _build_scripted_search_path(
        "parallel",
        "reverse",
        vehicle,
        slot,
        slots,
        setup_offsets=(5.0, 5.8, 6.6, 7.4, 8.2),
        phases=(
            {
                "phase": "reverse-arc-1",
                "steer_signs": (1.0,),
                "steer_candidates": (22.0, 26.0, 30.0),
                "speed_candidates": (0.7, 0.85),
                "step_candidates": (45, 60, 75, 90, 105, 120),
                "tolerance": 0.16,
            },
            {
                "phase": "reverse-arc-2",
                "steer_signs": (-1.0,),
                "steer_candidates": (18.0, 22.0, 26.0, 30.0),
                "speed_candidates": (0.65, 0.8, 0.95),
                "step_candidates": (35, 50, 65, 80, 95, 110),
                "tolerance": 0.14,
            },
            {
                "phase": "straighten",
                "steer_signs": (0.0, -1.0),
                "steer_candidates": (0.0, 10.0, 14.0),
                "speed_candidates": (0.5, 0.6),
                "step_candidates": (18, 30, 42, 54),
                "tolerance": 0.12,
            },
        ),
        finish_speed_candidates=(0.45, 0.55, 0.65),
        finish_radius=0.12,
        beam_width=12,
    )


def _build_parallel_forward_path(vehicle, slot: dict, slots: list[dict] | None) -> tuple[list[dict], float]:
    return _build_parallel_forward_arc_path(vehicle, slot, slots)


def _build_perpendicular_forward_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    return _build_staged_slot_entry_path(
        "perpendicular",
        "forward",
        vehicle,
        slot,
        slots,
        setup_offsets=(-6.45, -6.15, -5.85),
        steer_candidates=(26.0, 28.0),
        arc_speed_candidates=(0.95, 1.05),
        straight_speed_candidates=(0.65, 0.75),
    )


def _build_perpendicular_reverse_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    return _build_staged_slot_entry_path(
        "perpendicular",
        "reverse",
        vehicle,
        slot,
        slots,
        setup_offsets=(2.55, 2.85, 3.15),
        steer_candidates=(28.0, 30.0),
        arc_speed_candidates=(0.9, 0.95, 1.0),
        straight_speed_candidates=(0.65, 0.7),
    )


def _build_angled_forward_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    # Angled forward parking uses a compact, column-aware scripted recipe.
    # The counts below match the stable paths that were already validated by
    # the broader search solver, but avoid the expensive search tree entirely.
    profile = ANGLED_FORWARD_PROFILES.get(slot["column"])
    if profile is None:
        return [], _generic_target_heading("angled", "forward", slot)

    target_heading = _generic_target_heading("angled", "forward", slot)
    state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)
    path: list[dict] = []

    segment, state = _controlled_segment(
        state,
        vehicle,
        target_speed=2.8,
        target_steering=0.0,
        steps=profile["approach"],
        phase="approach",
        tolerance=0.22,
    )
    _extend_path(path, segment)

    segment, state = _controlled_segment(
        state,
        vehicle,
        target_speed=0.0,
        target_steering=0.0,
        steps=profile["stop"],
        phase="transition-stop",
        tolerance=0.1,
    )
    _extend_path(path, segment)

    segment, state = _controlled_segment(
        state,
        vehicle,
        target_speed=0.75,
        target_steering=math.radians(slot["side"] * profile["steer"]),
        steps=profile["align"],
        phase="alignment",
        tolerance=0.16,
    )
    _extend_path(path, segment)

    if profile["park_speed"] >= 0.79:
        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=0.8,
            target_steering=0.0,
            steps=profile["park"] - 1,
            phase="parking-maneuver",
            tolerance=0.12,
        )
        _extend_path(path, segment)
        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=0.45,
            target_steering=0.0,
            steps=1,
            phase="parking-maneuver",
            tolerance=0.12,
        )
        _extend_path(path, segment)
    else:
        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=profile["park_speed"],
            target_steering=0.0,
            steps=profile["park"],
            phase="parking-maneuver",
            tolerance=0.12,
        )
        _extend_path(path, segment)

    segment, state = _controlled_segment(
        state,
        vehicle,
        target_speed=0.0,
        target_steering=0.0,
        steps=8,
        phase="transition-stop",
        tolerance=0.1,
    )
    _extend_path(path, segment)

    _finish_path(path, target_heading, finish_radius=0.14)
    if slots is None or _path_is_valid(path, vehicle, slot, slots, target_heading):
        return path, target_heading

    # Fall back to the broader search only if the direct recipe is invalid.
    return _build_scripted_search_path(
        "angled",
        "forward",
        vehicle,
        slot,
        slots,
        setup_offsets=(-4.0,),
        phases=(
            {
                "phase": "alignment",
                "steer_signs": (1.0,),
                "steer_candidates": (28.0, 30.0, 32.0),
                "speed_candidates": (0.75,),
                "step_candidates": (120, 150, 180, 210, 240, 270, 300, 330),
                "tolerance": 0.16,
            },
            {
                "phase": "parking-maneuver",
                "steer_signs": (0.0,),
                "steer_candidates": (0.0, 8.0, 12.0, 16.0, 20.0),
                "speed_candidates": (0.8,),
                "step_candidates": (30, 40, 50, 60, 70, 80),
                "tolerance": 0.12,
            },
        ),
        finish_speed_candidates=(0.45, 0.55, 0.65),
        finish_radius=0.14,
        beam_width=6,
    )


def _build_angled_reverse_path(
    vehicle,
    slot: dict,
    slots: list[dict] | None,
) -> tuple[list[dict], float]:
    profile = ANGLED_REVERSE_PROFILES.get(slot["column"])
    if profile is not None:
        target_heading = _generic_target_heading("angled", "reverse", slot)
        state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)
        path: list[dict] = []

        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=2.8,
            target_steering=0.0,
            steps=profile["approach"],
            phase="approach",
            tolerance=0.22,
        )
        _extend_path(path, segment)

        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=0.0,
            target_steering=0.0,
            steps=profile["stop"],
            phase="transition-stop",
            tolerance=0.1,
        )
        _extend_path(path, segment)

        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=-0.9,
            target_steering=math.radians(slot["side"] * profile["steer"]),
            steps=profile["align"],
            phase="alignment",
            tolerance=0.16,
        )
        _extend_path(path, segment)

        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=-0.7,
            target_steering=0.0,
            steps=profile["park"],
            phase="parking-maneuver",
            tolerance=0.12,
        )
        _extend_path(path, segment)

        segment, state = _controlled_segment(
            state,
            vehicle,
            target_speed=0.0,
            target_steering=0.0,
            steps=8,
            phase="transition-stop",
            tolerance=0.1,
        )
        _extend_path(path, segment)

        _finish_path(path, target_heading)
        if slots is None or _path_is_valid(path, vehicle, slot, slots, target_heading):
            return path, target_heading

    path, target_heading = _build_staged_slot_entry_path(
        "angled",
        "reverse",
        vehicle,
        slot,
        slots,
        setup_offsets=(5.2, 6.0, 6.8, 7.6),
        steer_candidates=(24.0, 26.0, 28.0, 30.0, 32.0),
        arc_speed_candidates=(0.6, 0.7, 0.8, 0.9),
        straight_speed_candidates=(0.5, 0.6, 0.7),
    )
    if path:
        return path, target_heading
    return _build_scripted_search_path(
        "angled",
        "reverse",
        vehicle,
        slot,
        slots,
        setup_offsets=(5.2, 6.0, 6.8, 7.6, 8.4),
        phases=(
            {
                "phase": "alignment",
                "steer_signs": (1.0,),
                "steer_candidates": (22.0, 26.0, 30.0),
                "speed_candidates": (0.55, 0.65, 0.75, 0.85),
                "step_candidates": (55, 75, 95, 115, 135, 155),
                "tolerance": 0.16,
            },
            {
                "phase": "parking-maneuver",
                "steer_signs": (0.0, -1.0),
                "steer_candidates": (0.0, 8.0, 12.0, 16.0),
                "speed_candidates": (0.45, 0.55, 0.65),
                "step_candidates": (18, 32, 46, 60, 74, 88),
                "tolerance": 0.14,
            },
            {
                "phase": "straighten",
                "steer_signs": (0.0,),
                "steer_candidates": (0.0,),
                "speed_candidates": (0.4, 0.5),
                "step_candidates": (18, 30, 42, 54),
                "tolerance": 0.12,
            },
        ),
        finish_speed_candidates=(0.4, 0.5, 0.6),
        finish_radius=0.12,
        beam_width=10,
    )


def plan_path(
    parking_type: str,
    mode: str,
    vehicle,
    slot: dict,
    slots: list[dict] | None = None,
) -> list[dict]:
    if parking_type == "parallel" and mode == "reverse":
        path, target_heading = _build_parallel_reverse_path(vehicle, slot, slots)
    elif parking_type == "parallel":
        path, target_heading = _build_parallel_forward_path(vehicle, slot, slots)
    elif parking_type == "perpendicular" and mode == "reverse":
        path, target_heading = _build_perpendicular_reverse_path(vehicle, slot, slots)
    elif parking_type == "perpendicular":
        path, target_heading = _build_perpendicular_forward_path(vehicle, slot, slots)
    elif parking_type == "angled" and mode == "reverse":
        path, target_heading = _build_angled_reverse_path(vehicle, slot, slots)
    else:
        path, target_heading = _build_angled_forward_path(vehicle, slot, slots)

    if slots is None:
        return path
    if mode == "forward":
        for point in path:
            if point.get("speed", 0.0) <= 1e-4:
                continue
            point_direction = -1.0 if point.get("direction", 1.0) < 0.0 else 1.0
            assert point_direction == 1.0, (
                f"Forward path direction mismatch for slot {slot['id']}: "
                f"point_direction={point_direction}"
            )
    if _path_is_valid(path, vehicle, slot, slots, target_heading):
        return path
    return []


def plan_refinement_path(
    parking_type: str,
    mode: str,
    vehicle,
    slot: dict,
    slots: list[dict] | None = None,
) -> list[dict]:
    desired_heading = (
        _parallel_heading() if parking_type == "parallel" else _generic_target_heading(parking_type, mode, slot)
    )
    distance_to_goal = _distance((vehicle.x, vehicle.y), (slot["x"], slot["y"]))
    heading_error = abs(normalize_angle(vehicle.theta - desired_heading))
    if distance_to_goal < 0.12 and heading_error < math.radians(4.0):
        return []

    axis_x, axis_y = _vector(desired_heading)
    along_slot = (slot["x"] - vehicle.x) * axis_x + (slot["y"] - vehicle.y) * axis_y
    if parking_type == "parallel" and mode == "forward":
        direction = 1.0
    elif parking_type == "parallel" and mode == "reverse":
        direction = -1.0
    else:
        direction = 1.0 if along_slot >= 0.0 else -1.0
    steering_sign = 1.0 if normalize_angle(desired_heading - vehicle.theta) >= 0.0 else -1.0
    if direction < 0.0:
        steering_sign *= -1.0

    state = (vehicle.x, vehicle.y, vehicle.theta, vehicle.v, vehicle.steering)
    path: list[dict] = []
    if heading_error > math.radians(4.5):
        segment, state, ok = _controlled_until(
            state,
            vehicle,
            target_speed=0.4 * direction,
            target_steering=math.radians(steering_sign * 12.0),
            phase="alignment",
            condition=lambda current, _: abs(normalize_angle(current[2] - desired_heading)) <= math.radians(4.5),
            max_steps=100,
            tolerance=0.12,
            desired_heading=desired_heading,
        )
        _extend_path(path, segment)
        if not ok:
            return []

    segment, state, ok = _controlled_until(
        state,
        vehicle,
        target_speed=0.35 * direction,
        target_steering=0.0,
        phase="parking-maneuver",
        condition=lambda current, _: _distance((current[0], current[1]), (slot["x"], slot["y"])) <= 0.08,
        max_steps=140,
        tolerance=0.1,
        desired_heading=desired_heading,
    )
    _extend_path(path, segment)
    if not ok:
        return []

    path, state, ok = _stop_and_center(path, state, vehicle, desired_heading)
    if not ok:
        return []

    _finish_path(path, desired_heading, finish_radius=0.1)
    if slots is None or _path_is_valid(path, vehicle, slot, slots, desired_heading):
        return path
    return []
