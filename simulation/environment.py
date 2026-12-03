"""World and collision geometry. All lengths are in metres."""
from dataclasses import dataclass
from math import hypot, isfinite

import numpy as np


@dataclass(frozen=True)
class Environment:
    width: float
    height: float
    start: tuple
    goal: tuple
    obstacles: tuple = ()
    start_yaw: float = 0.0  # degrees at the input boundary
    goal_yaw: float = 0.0

    @classmethod
    def load(cls, data):
        def numbers(values, size):
            if len(values) != size:
                raise ValueError("좌표 형식이 올바르지 않습니다.")
            result = tuple(map(float, values))
            if not all(map(isfinite, result)):
                raise ValueError("유한한 숫자를 입력하세요.")
            return result

        try:
            w, h = numbers([data["width"], data["height"]], 2)
            start, goal = (numbers(data[key], 2) for key in ("start", "goal"))
            sy, gy = numbers([data.get("start_yaw", 0), data.get("goal_yaw", 0)], 2)
            obstacles = tuple(numbers(o, 3) for o in data.get("obstacles", []))
        except (KeyError, TypeError, OverflowError) as error:
            raise ValueError("맵 입력 형식이 올바르지 않습니다.") from error
        if not (10 <= w <= 50 and 10 <= h <= 50):
            raise ValueError("맵의 가로·세로는 각각 10–50 m입니다.")
        if len(obstacles) > 300 or any(
            not (0 <= x <= w and 0 <= y <= h and 0.1 <= r <= 4) for x, y, r in obstacles
        ):
            raise ValueError("맵 안에 반경 0.1–4 m의 장애물을 최대 300개 둘 수 있습니다.")
        if max(abs(sy), abs(gy)) > 180:
            raise ValueError("방향은 −180°에서 180° 사이여야 합니다.")
        return cls(w, h, start, goal, obstacles, sy, gy)


class World:
    def __init__(self, env):
        self.env = env
        self.circles = np.asarray(env.obstacles, dtype=float).reshape(-1, 3)

    def circle_clear(self, point, radius):
        x, y = point
        e = self.env
        return (radius <= x <= e.width - radius and radius <= y <= e.height - radius
                and all(hypot(x - ox, y - oy) > r + radius for ox, oy, r in e.obstacles))

    def edge_clear(self, a, b, radius):
        if not self.circle_clear(a, radius) or not self.circle_clear(b, radius):
            return False
        x, y = a
        dx, dy = b[0] - x, b[1] - y
        lsq = dx * dx + dy * dy
        if lsq == 0:
            return True
        for ox, oy, r in self.env.obstacles:
            t = min(1, max(0, ((ox - x) * dx + (oy - y) * dy) / lsq))
            if hypot(x + dx * t - ox, y + dy * t - oy) <= radius + r:
                return False
        return True

    def validate_endpoints(self, radius, goal_radius=None):
        for point, label, r in ((self.env.start, "시작", radius),
                                (self.env.goal, "목표", radius if goal_radius is None else goal_radius)):
            if not self.circle_clear(point, r):
                raise ValueError(f"{label}점이 장애물 또는 맵 경계와 겹칩니다.")
