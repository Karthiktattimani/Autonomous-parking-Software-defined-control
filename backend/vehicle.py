import math

from backend.parking import START_THETA, START_X, START_Y


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def integrate_vehicle_state(
    x: float,
    y: float,
    theta: float,
    v: float,
    steering: float,
    target_speed: float,
    target_steering: float,
    dt: float,
    *,
    wheelbase: float,
    max_steer: float,
    max_speed: float,
    max_reverse_speed: float,
    max_accel: float,
    max_brake: float,
    max_steer_rate: float,
) -> tuple[float, float, float, float, float]:
    target_speed = clamp(target_speed, -max_reverse_speed, max_speed)
    target_steering = clamp(target_steering, -max_steer, max_steer)

    steering_error = target_steering - steering
    max_steer_step = max_steer_rate * dt
    steering += clamp(steering_error, -max_steer_step, max_steer_step)
    steering = clamp(steering, -max_steer, max_steer)

    speed_error = target_speed - v
    accel_limit = max_accel if v * target_speed >= 0.0 else max_brake
    max_speed_step = accel_limit * dt
    v += clamp(speed_error, -max_speed_step, max_speed_step)

    if abs(target_speed) < 1e-3 and abs(v) < 0.03:
        v = 0.0

    if abs(steering) < 1e-5:
        turning_rate = 0.0
    else:
        turning_rate = (v / wheelbase) * math.tan(steering)

    x += v * math.cos(theta) * dt
    y += v * math.sin(theta) * dt
    theta = normalize_angle(theta + turning_rate * dt)
    return x, y, theta, v, steering


class Vehicle:
    def __init__(
        self,
        x: float = START_X,
        y: float = START_Y,
        theta: float = START_THETA,
        wheelbase: float = 2.1,
        length: float = 3.55,
        width: float = 1.72,
    ) -> None:
        self.start_x = x
        self.start_y = y
        self.start_theta = theta

        self.wheelbase = wheelbase
        self.length = length
        self.width = width

        self.max_steer = math.radians(30.0)
        self.max_speed = 4.8
        self.max_reverse_speed = 2.0
        self.max_accel = 2.6
        self.max_brake = 3.8
        self.max_steer_rate = math.radians(75.0)

        self.x = x
        self.y = y
        self.theta = theta
        self.v = 0.0
        self.target_v = 0.0
        self.steering = 0.0
        self.target_steering = 0.0

    def reset(self) -> None:
        self.x = self.start_x
        self.y = self.start_y
        self.theta = self.start_theta
        self.v = 0.0
        self.target_v = 0.0
        self.steering = 0.0
        self.target_steering = 0.0

    def set_control(self, target_speed: float, target_steering: float) -> None:
        self.target_v = clamp(target_speed, -self.max_reverse_speed, self.max_speed)
        self.target_steering = clamp(target_steering, -self.max_steer, self.max_steer)

    def update(self, dt: float) -> None:
        if dt <= 0.0:
            return

        self.x, self.y, self.theta, self.v, self.steering = integrate_vehicle_state(
            self.x,
            self.y,
            self.theta,
            self.v,
            self.steering,
            self.target_v,
            self.target_steering,
            dt,
            wheelbase=self.wheelbase,
            max_steer=self.max_steer,
            max_speed=self.max_speed,
            max_reverse_speed=self.max_reverse_speed,
            max_accel=self.max_accel,
            max_brake=self.max_brake,
            max_steer_rate=self.max_steer_rate,
        )

    def get_state(self) -> dict:
        return {
            "x": self.x,
            "y": self.y,
            "theta": self.theta,
            "steering": self.steering,
            "v": self.v,
            "wheelbase": self.wheelbase,
            "length": self.length,
            "width": self.width,
        }
