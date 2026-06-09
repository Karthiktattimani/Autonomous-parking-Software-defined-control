import math
import random

CANVAS_WIDTH_PX = 900.0
CANVAS_HEIGHT_PX = 560.0
PIXELS_PER_METER = 18.0

WORLD_WIDTH = CANVAS_WIDTH_PX / PIXELS_PER_METER
WORLD_HEIGHT = CANVAS_HEIGHT_PX / PIXELS_PER_METER

SLOT_WIDTH = 2.5
SLOT_LENGTH = 5.0
LANE_WIDTH = 6.0

ROW_COUNT = 7
PARALLEL_ROW_COUNT = 5
PARALLEL_COLUMN_OFFSET = 2
SLOT_GAP = 0.45
ROW_CLEARANCE = 0.8
ANGLE_DEGREES = 35.0

ROAD_CENTER_Y = WORLD_HEIGHT / 2.0
ROAD_HEIGHT = LANE_WIDTH
ROAD_TOP = ROAD_CENTER_Y - ROAD_HEIGHT / 2.0
ROAD_BOTTOM = ROAD_CENTER_Y + ROAD_HEIGHT / 2.0

START_X = 96.0 / PIXELS_PER_METER
START_Y = ROAD_CENTER_Y
START_THETA = 0.0


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def footprint_span(width: float, height: float, angle_deg: float) -> tuple[float, float]:
    angle = math.radians(angle_deg)
    span_x = abs(width * math.cos(angle)) + abs(height * math.sin(angle))
    span_y = abs(width * math.sin(angle)) + abs(height * math.cos(angle))
    return span_x, span_y


def slot_axis_headings(slot: dict) -> tuple[float, float]:
    base = math.radians(slot["angle"])
    if slot["height"] > slot["width"]:
        base = normalize_angle(base + math.pi / 2.0)
    return base, normalize_angle(base + math.pi)


def road_facing_heading(slot: dict) -> float:
    heading_a, heading_b = slot_axis_headings(slot)
    road_direction = -slot["side"]
    score_a = math.sin(heading_a) * road_direction
    score_b = math.sin(heading_b) * road_direction
    return heading_a if score_a >= score_b else heading_b


def away_from_road_heading(slot: dict) -> float:
    return normalize_angle(road_facing_heading(slot) + math.pi)


def _layout_definition(parking_type: str) -> dict:
    if parking_type == "parallel":
        return {
            "width": SLOT_LENGTH,
            "height": SLOT_WIDTH,
            "top_angle": 0.0,
            "bottom_angle": 0.0,
            "row_count": PARALLEL_ROW_COUNT,
            "column_offset": PARALLEL_COLUMN_OFFSET,
        }
    if parking_type == "perpendicular":
        return {
            "width": SLOT_WIDTH,
            "height": SLOT_LENGTH,
            "top_angle": 0.0,
            "bottom_angle": 0.0,
            "row_count": ROW_COUNT,
            "column_offset": 0,
        }
    if parking_type == "angled":
        return {
            "width": SLOT_WIDTH,
            "height": SLOT_LENGTH,
            "top_angle": -ANGLE_DEGREES,
            "bottom_angle": ANGLE_DEGREES,
            "row_count": ROW_COUNT,
            "column_offset": 0,
        }
    raise ValueError(f"Unsupported parking type: {parking_type}")


def _occupant_dimensions(slot: dict) -> tuple[float, float]:
    long_side = max(slot["width"], slot["height"])
    short_side = min(slot["width"], slot["height"])
    return long_side * 0.7, short_side * 0.78


def _occupant_heading_deg(slot: dict) -> float:
    if slot["width"] >= slot["height"]:
        return 0.0
    return math.degrees(road_facing_heading(slot))


def _build_slot(
    slot_id: str,
    x: float,
    y: float,
    width: float,
    height: float,
    angle: float,
    side: int,
    column: int,
) -> dict:
    return {
        "id": slot_id,
        "x": round(x, 3),
        "y": round(y, 3),
        "width": round(width, 3),
        "height": round(height, 3),
        "angle": round(angle, 3),
        "occupied": False,
        "selected": False,
        "row": "top" if side < 0 else "bottom",
        "rowIndex": 0 if side < 0 else 1,
        "column": column,
        "side": side,
        "occupant_kind": None,
        "occupant_color": None,
        "occupant_heading": None,
        "occupant_length": None,
        "occupant_width": None,
    }


def _set_occupied(slot: dict, occupied: bool) -> None:
    slot["occupied"] = occupied
    slot["selected"] = False
    slot["occupant_kind"] = None
    slot["occupant_color"] = None
    slot["occupant_heading"] = None
    slot["occupant_length"] = None
    slot["occupant_width"] = None

    if not occupied:
        return

    occupant_length, occupant_width = _occupant_dimensions(slot)
    slot["occupant_kind"] = "car"
    slot["occupant_color"] = random.choice(
        ["#55647d", "#65748c", "#72819a", "#8190a8", "#8b97ab"]
    )
    slot["occupant_heading"] = round(_occupant_heading_deg(slot), 3)
    slot["occupant_length"] = round(occupant_length, 3)
    slot["occupant_width"] = round(occupant_width, 3)


def _empty_selection(slots: list[dict], empty_count: int) -> set[int]:
    if empty_count <= 0:
        return set()

    indices = list(range(len(slots)))
    random.shuffle(indices)
    return set(indices[: min(empty_count, len(indices))])


def _apply_random_occupancy(slots: list[dict]) -> list[dict]:
    empty_count = random.randint(1, min(3, len(slots)))
    empty_indices = _empty_selection(slots, empty_count)
    for index, slot in enumerate(slots):
        _set_occupied(slot, index not in empty_indices)
    return slots


def generate_slots(parking_type: str) -> list[dict]:
    layout = _layout_definition(parking_type)
    width = layout["width"]
    height = layout["height"]
    top_angle = layout["top_angle"]
    bottom_angle = layout["bottom_angle"]
    row_count = layout["row_count"]
    column_offset = layout["column_offset"]

    top_span_x, top_span_y = footprint_span(width, height, top_angle)
    bottom_span_x, bottom_span_y = footprint_span(width, height, bottom_angle)
    footprint_x = max(top_span_x, bottom_span_x)
    top_row_y = ROAD_TOP - ROW_CLEARANCE - top_span_y / 2.0
    bottom_row_y = ROAD_BOTTOM + ROW_CLEARANCE + bottom_span_y / 2.0

    base_total_width = ROW_COUNT * footprint_x + (ROW_COUNT - 1) * SLOT_GAP
    base_first_center_x = (WORLD_WIDTH - base_total_width) / 2.0 + footprint_x / 2.0

    slots: list[dict] = []
    for local_column in range(row_count):
        physical_column = column_offset + local_column
        center_x = base_first_center_x + physical_column * (footprint_x + SLOT_GAP)
        slots.append(
            _build_slot(
                f"T{local_column + 1}",
                center_x,
                top_row_y,
                width,
                height,
                top_angle,
                -1,
                local_column,
            )
        )

    for local_column in range(row_count):
        physical_column = column_offset + local_column
        center_x = base_first_center_x + physical_column * (footprint_x + SLOT_GAP)
        slots.append(
            _build_slot(
                f"B{local_column + 1}",
                center_x,
                bottom_row_y,
                width,
                height,
                bottom_angle,
                1,
                local_column,
            )
        )

    return _apply_random_occupancy(slots)
