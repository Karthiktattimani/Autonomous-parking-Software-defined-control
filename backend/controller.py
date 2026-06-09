import math

from backend.parking import slot_axis_headings


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _sign(value: float) -> float:
    return -1.0 if value < 0.0 else 1.0


def current_gear(vehicle) -> str:
    if vehicle.target_v < -0.05 or vehicle.v < -0.05:
        return "R"
    if vehicle.target_v > 0.05 or vehicle.v > 0.05:
        return "D"
    return "N"


def choose_slot_heading(slot: dict, current_heading: float) -> float:
    heading_a, heading_b = slot_axis_headings(slot)
    if abs(normalize_angle(current_heading - heading_a)) <= abs(
        normalize_angle(current_heading - heading_b)
    ):
        return heading_a
    return heading_b


def vehicle_corners(vehicle) -> list[tuple[float, float]]:
    half_length = vehicle.length / 2.0
    half_width = vehicle.width / 2.0
    local_corners = [
        (half_length, half_width),
        (half_length, -half_width),
        (-half_length, -half_width),
        (-half_length, half_width),
    ]

    corners: list[tuple[float, float]] = []
    cos_theta = math.cos(vehicle.theta)
    sin_theta = math.sin(vehicle.theta)
    for local_x, local_y in local_corners:
        world_x = vehicle.x + local_x * cos_theta - local_y * sin_theta
        world_y = vehicle.y + local_x * sin_theta + local_y * cos_theta
        corners.append((world_x, world_y))
    return corners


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


def evaluate_parking(vehicle, slot: dict | None, slots: list[dict] | None = None) -> dict:
    if slot is None:
        return {
            "inside_slot": False,
            "aligned": False,
            "stopped": abs(vehicle.v) < 0.05,
            "collision_free": True,
            "parked": False,
            "heading_error": None,
            "gear": current_gear(vehicle),
        }

    chosen_heading = choose_slot_heading(slot, vehicle.theta)
    heading_error = abs(normalize_angle(vehicle.theta - chosen_heading))
    aligned = heading_error <= math.radians(8.0)
    stopped = abs(vehicle.v) <= 0.08

    rotation = math.radians(slot["angle"])
    cos_rotation = math.cos(-rotation)
    sin_rotation = math.sin(-rotation)
    half_width = slot["width"] / 2.0 - 0.08
    half_height = slot["height"] / 2.0 - 0.08

    inside_slot = True
    ego_corners = vehicle_corners(vehicle)
    for corner_x, corner_y in ego_corners:
        offset_x = corner_x - slot["x"]
        offset_y = corner_y - slot["y"]
        local_x = offset_x * cos_rotation - offset_y * sin_rotation
        local_y = offset_x * sin_rotation + offset_y * cos_rotation
        if abs(local_x) > half_width or abs(local_y) > half_height:
            inside_slot = False
            break

    collision_free = True
    if slots:
        for obstacle in slots:
            if not obstacle.get("occupied"):
                continue
            if obstacle.get("id") == slot.get("id"):
                continue
            obstacle_angle = math.radians(obstacle.get("occupant_heading", obstacle["angle"]))
            obstacle_size_x = obstacle.get("occupant_length") or obstacle["width"]
            obstacle_size_y = obstacle.get("occupant_width") or obstacle["height"]
            obstacle_corners = _oriented_box_corners(
                obstacle["x"],
                obstacle["y"],
                obstacle_angle,
                obstacle_size_x + 0.08,
                obstacle_size_y + 0.08,
            )
            if _boxes_overlap(ego_corners, obstacle_corners):
                collision_free = False
                break

    return {
        "inside_slot": inside_slot,
        "aligned": aligned,
        "stopped": stopped,
        "collision_free": collision_free,
        "parked": inside_slot and aligned and stopped and collision_free,
        "heading_error": math.degrees(heading_error),
        "gear": current_gear(vehicle),
    }


class PathFollower:
    def __init__(
        self,
        waypoint_radius: float = 0.28,
        final_radius: float = 0.2,
        lookahead_distance: float = 0.75,
        steering_gain: float = 1.45,
        transition_speed: float = 0.12,
    ) -> None:
        self.waypoint_radius = waypoint_radius
        self.final_radius = final_radius
        self.lookahead_distance = lookahead_distance
        self.steering_gain = steering_gain
        self.transition_speed = transition_speed
        self.control_max_steer = math.radians(30.0)
        self.steering_slew_rate = math.radians(90.0)

        self.waypoints: list[dict] = []
        self.index = 0
        self.finished = True
        self.phase = "idle"

    def reset(self) -> None:
        self.waypoints = []
        self.index = 0
        self.finished = True
        self.phase = "idle"

    def set_path(self, waypoints: list[dict]) -> None:
        self.waypoints = [dict(point) for point in waypoints]
        self.index = 0
        self.finished = len(self.waypoints) == 0
        self.phase = self.waypoints[0].get("phase", "idle") if self.waypoints else "idle"

    def _distance_to(self, vehicle, waypoint: dict) -> float:
        return math.hypot(waypoint["x"] - vehicle.x, waypoint["y"] - vehicle.y)

    def _steering_ready(self, vehicle, waypoint: dict) -> bool:
        target_steering = waypoint.get("target_steering")
        if target_steering is None:
            return True
        return abs(target_steering - vehicle.steering) <= math.radians(3.0)

    def _heading_ready(self, vehicle, waypoint: dict) -> bool:
        desired_heading = waypoint.get("desired_heading")
        if desired_heading is None:
            return True
        return abs(normalize_angle(vehicle.theta - desired_heading)) <= math.radians(8.0)

    def _is_hold_waypoint(self, waypoint: dict) -> bool:
        return waypoint.get("phase") == "transition-stop" or waypoint.get("speed", 0.0) <= 1e-4

    def _is_scripted_waypoint(self, waypoint: dict) -> bool:
        return bool(waypoint.get("scripted"))

    def _advance_waypoint(self, vehicle) -> None:
        while not self.finished and self.index < len(self.waypoints):
            current = self.waypoints[self.index]
            distance = self._distance_to(vehicle, current)
            tolerance = current.get("tolerance", self.waypoint_radius)
            if self._is_hold_waypoint(current):
                if (
                    distance <= tolerance
                    and abs(vehicle.v) <= self.transition_speed
                    and self._steering_ready(vehicle, current)
                    and self._heading_ready(vehicle, current)
                ):
                    next_index = self.index + 1
                    if next_index >= len(self.waypoints):
                        self.finished = True
                        self.phase = "parked"
                    else:
                        self.index = next_index
                        self.phase = self.waypoints[self.index].get("phase", self.phase)
                    continue
                return

            next_index = self.index + 1

            if next_index >= len(self.waypoints):
                if distance <= tolerance and self._heading_ready(vehicle, current):
                    self.finished = True
                    self.phase = "parked"
                return

            current_direction = _sign(current.get("direction", 1.0))
            next_direction = _sign(self.waypoints[next_index].get("direction", current_direction))
            closest_index = self.index
            closest_distance = distance
            search_end = min(len(self.waypoints), self.index + 9)
            for candidate_index in range(self.index + 1, search_end):
                candidate = self.waypoints[candidate_index]
                if _sign(candidate.get("direction", current_direction)) != current_direction:
                    break
                candidate_distance = self._distance_to(vehicle, candidate)
                if candidate_distance < closest_distance:
                    closest_index = candidate_index
                    closest_distance = candidate_distance
            if closest_index > self.index and closest_distance <= max(tolerance * 1.4, distance - 0.01):
                self.index = closest_index
                self.phase = self.waypoints[self.index].get("phase", self.phase)
                continue
            next_distance = self._distance_to(vehicle, self.waypoints[next_index])
            if next_direction == current_direction and next_distance + 0.04 < distance:
                self.index = next_index
                self.phase = self.waypoints[self.index].get("phase", self.phase)
                continue
            if current_direction != next_direction:
                if distance <= tolerance and abs(vehicle.v) <= self.transition_speed:
                    self.index = next_index
                    self.phase = self.waypoints[self.index].get("phase", self.phase)
                    continue
                return

            if distance > tolerance:
                return

            self.index = next_index
            self.phase = self.waypoints[self.index].get("phase", self.phase)

    def _pick_target(self, vehicle) -> tuple[int, dict]:
        target_index = self.index
        target = self.waypoints[target_index]
        direction = _sign(target.get("direction", 1.0))
        lookahead = self.lookahead_distance if direction > 0.0 else self.lookahead_distance * 0.82

        while target_index + 1 < len(self.waypoints):
            candidate = self.waypoints[target_index + 1]
            if _sign(candidate.get("direction", direction)) != direction:
                break
            if self._distance_to(vehicle, candidate) > lookahead:
                break
            target_index += 1
            target = candidate
        return target_index, target

    def _step_scripted(self, vehicle) -> dict:
        waypoint = self.waypoints[self.index]
        direction = _sign(waypoint.get("direction", 1.0))
        speed = min(abs(waypoint.get("speed", 0.0)), vehicle.max_speed)
        if direction < 0.0:
            speed = min(speed, vehicle.max_reverse_speed)
        target_steering = clamp(waypoint.get("target_steering", 0.0), -vehicle.max_steer, vehicle.max_steer)
        vehicle.set_control(speed * direction, target_steering)

        if self.index >= len(self.waypoints) - 1:
            if (
                abs(vehicle.v) <= self.transition_speed
                and self._steering_ready(vehicle, waypoint)
                and self._heading_ready(vehicle, waypoint)
            ):
                self.finished = True
                self.phase = "parked"
                vehicle.set_control(0.0, 0.0)
            return self.get_status(vehicle)

        self.index += 1
        self.phase = self.waypoints[self.index].get("phase", self.phase)
        return self.get_status(vehicle)

    def step(self, vehicle, dt: float) -> dict:
        if not self.waypoints:
            self.finished = True
            self.phase = "idle"
            vehicle.set_control(0.0, 0.0)
            return self.get_status(vehicle)

        if self.index < len(self.waypoints) and self._is_scripted_waypoint(self.waypoints[self.index]):
            return self._step_scripted(vehicle)

        self._advance_waypoint(vehicle)
        if self.finished:
            vehicle.set_control(0.0, 0.0)
            return self.get_status(vehicle)

        if self._is_scripted_waypoint(self.waypoints[self.index]):
            return self._step_scripted(vehicle)

        waypoint = self.waypoints[self.index]
        if waypoint.get("phase") == "transition-stop":
            target_index, target = self.index, waypoint
        elif waypoint.get("speed", 0.0) <= 1e-4:
            target_index, target = self.index, waypoint
        else:
            target_index, target = self._pick_target(vehicle)
        direction = _sign(waypoint.get("direction", 1.0))
        distance_to_waypoint = self._distance_to(vehicle, waypoint)
        distance_to_goal = self._distance_to(vehicle, self.waypoints[-1])

        commanded_steering = waypoint.get("target_steering")
        if commanded_steering is not None:
            target_steering = clamp(commanded_steering, -self.control_max_steer, self.control_max_steer)
        else:
            dx = target["x"] - vehicle.x
            dy = target["y"] - vehicle.y
            path_heading = math.atan2(dy, dx)
            motion_heading = vehicle.theta if direction > 0.0 else normalize_angle(vehicle.theta + math.pi)
            desired_heading = target.get("desired_heading")
            if desired_heading is not None:
                heading_to_slot = normalize_angle(desired_heading - motion_heading)
                path_heading = normalize_angle(path_heading + heading_to_slot * 0.45)
            angle_error = normalize_angle(path_heading - motion_heading)
            target_steering = clamp(
                self.steering_gain * angle_error,
                -self.control_max_steer,
                self.control_max_steer,
            )

        max_steering_step = self.steering_slew_rate * max(dt, 0.0)
        steering_delta = target_steering - vehicle.target_steering
        target_steering = clamp(
            vehicle.target_steering + clamp(steering_delta, -max_steering_step, max_steering_step),
            -self.control_max_steer,
            self.control_max_steer,
        )

        speed = min(abs(waypoint.get("speed", 1.0)), vehicle.max_speed)
        if direction < 0.0:
            speed = min(speed, vehicle.max_reverse_speed)

        if waypoint.get("speed", 0.0) <= 1e-4:
            speed = 0.0

        upcoming_direction_change = False
        next_stop_distance = None
        if self.index + 1 < len(self.waypoints):
            next_direction = _sign(self.waypoints[self.index + 1].get("direction", direction))
            upcoming_direction_change = next_direction != direction
            if self.waypoints[self.index + 1].get("speed", 0.0) <= 1e-4:
                next_stop_distance = self._distance_to(vehicle, self.waypoints[self.index + 1])

        if waypoint.get("phase") == "transition-stop":
            speed = 0.0
        elif next_stop_distance is not None:
            braking_speed = math.sqrt(
                max(0.0, 2.0 * vehicle.max_brake * max(next_stop_distance - 0.02, 0.0))
            )
            speed = min(speed, braking_speed)
        elif waypoint.get("speed", 0.0) <= 1e-4 or upcoming_direction_change:
            braking_speed = math.sqrt(max(0.0, 2.0 * vehicle.max_brake * max(distance_to_waypoint - 0.02, 0.0)))
            speed = min(speed if speed > 0.0 else braking_speed, braking_speed)
            if distance_to_waypoint < 0.08:
                speed = 0.0

        if distance_to_waypoint < max(0.15, waypoint.get("tolerance", self.waypoint_radius) * 1.2):
            speed *= max(0.28, distance_to_waypoint / max(0.15, waypoint.get("tolerance", 0.2)))

        if target_index >= len(self.waypoints) - 5:
            speed *= max(0.2, min(1.0, distance_to_goal / 1.2))

        if waypoint.get("phase") in {"reverse-arc-1", "reverse-arc-2", "reverse-arc"}:
            speed = min(speed, 1.25)
        elif waypoint.get("phase") in {"straighten", "align", "refine-align", "transition-stop"}:
            speed = min(speed, 0.65)

        finish_radius = self.waypoints[-1].get("finish_radius", self.final_radius)
        finish_heading = self.waypoints[-1].get("desired_heading")
        heading_ready = (
            finish_heading is None
            or abs(normalize_angle(vehicle.theta - finish_heading)) <= math.radians(8.0)
        )
        if distance_to_goal <= finish_radius and abs(vehicle.v) <= 0.12 and heading_ready:
            self.finished = True
            self.phase = "parked"
            vehicle.set_control(0.0, 0.0)
            return self.get_status(vehicle)

        vehicle.set_control(speed * direction, target_steering)
        return self.get_status(vehicle)

    def get_status(self, vehicle) -> dict:
        target = None
        if self.waypoints and not self.finished and self.index < len(self.waypoints):
            target = {
                "x": self.waypoints[self.index]["x"],
                "y": self.waypoints[self.index]["y"],
            }

        return {
            "phase": self.phase,
            "finished": self.finished,
            "waypoint_index": self.index,
            "waypoint_total": len(self.waypoints),
            "remaining_waypoints": max(0, len(self.waypoints) - self.index),
            "target": target,
            "speed": vehicle.v,
            "gear": current_gear(vehicle),
        }
