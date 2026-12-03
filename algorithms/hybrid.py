"""Hybrid A* with PythonRobotics bicycle integration and Reeds–Shepp paths."""
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import ceil, dist, pi, radians, tan

import numpy as np

from algorithms.sources import car, rs
from simulation.trace import Trace


@dataclass
class State:
    path: list
    directions: list
    steer: float
    cost: float
    parent: "State | None"

    @property
    def pose(self):
        return self.path[-1]

    @property
    def gear(self):
        return self.directions[-1]


def collision_free(world, path):
    poses = np.asarray(path)
    x, y, yaw = poses.T
    c, s = np.cos(yaw), np.sin(yaw)
    ex, ey = world.env.width, world.env.height
    for u, v in zip(car.VRX[:4], car.VRY[:4]):
        px, py = x + u * c - v * s, y + u * s + v * c
        if np.any((px < 0) | (px > ex) | (py < 0) | (py > ey)):
            return False
    if not world.circles.size:
        return True
    ox, oy, r = world.circles.T
    reach = max(car.LF, car.LB) + car.W / 2 + r
    nearby = ((ox >= x.min() - reach) & (ox <= x.max() + reach)
              & (oy >= y.min() - reach) & (oy <= y.max() + reach))
    dx, dy = ox[nearby] - x[:, None], oy[nearby] - y[:, None]
    forward = dx * c[:, None] + dy * s[:, None]
    lateral = -dx * s[:, None] + dy * c[:, None]
    gap_x = np.maximum(np.maximum(forward - car.LF, -car.LB - forward), 0)
    gap_y = np.maximum(np.abs(lateral) - car.W / 2, 0)
    return not np.any(gap_x**2 + gap_y**2 <= r[nearby]**2)


def gear_cost(length, gear, steer, old_gear, old_steer, p):
    return (length * (p["reverse_penalty"] if gear < 0 else 1)
            + p["switch_penalty"] * (gear != old_gear)
            + p["steer_penalty"] * abs(steer)
            + p["steer_change"] * abs(steer - old_steer))


def assemble(state):
    chain = []
    while state is not None:
        chain.append(state)
        state = state.parent
    path = [pose for item in reversed(chain) for pose in item.path]
    directions = [gear for item in reversed(chain) for gear in item.directions]
    if len(directions) > 1:
        directions[0] = directions[1]
    return path, directions


def plan(world, p, budget):
    e = world.env
    start = (*e.start, radians(e.start_yaw))
    goal = (*e.goal, radians(e.goal_yaw))
    for pose, label in ((start, "시작"), (goal, "목표")):
        if not collision_free(world, [pose]):
            raise ValueError(f"{label} 자세에서 차량 차체가 장애물 또는 경계와 겹칩니다.")
    steer_max = radians(p["max_steer"])
    curvature = tan(steer_max) / p["wheelbase"]
    angular_bins = round(360 / p["yaw_resolution"])
    steers = np.linspace(-steer_max, steer_max, 5).tolist()
    gears = (1, -1) if p["reverse"] else (1,)
    primitive_count = ceil(p["primitive"] / p["collision_step"])
    ds = p["primitive"] / primitive_count
    trace = Trace("hybrid", {"pose": start, "goal": goal,
                              "footprint": [car.LF, car.LB, car.W]}, p)

    def key(state):
        x, y, yaw = state.pose
        return (round(x / p["resolution"]), round(y / p["resolution"]),
                round(yaw * angular_bins / (2 * pi)) % angular_bins,
                state.gear, round(state.steer, 6))

    def estimate(state):
        return max(dist(state.pose[:2], goal[:2]),
                   abs(car.pi_2_pi(state.pose[2] - goal[2])) / curvature)

    def analytic(current):
        code = {"L": steer_max, "R": -steer_max, "S": 0.0}
        options = []
        if dist(current.pose[:2], goal[:2]) > 9:
            return options
        # Small connector step avoids upstream short-segment rejection for most goal poses.
        for path in rs.calc_paths(*current.pose, *goal, curvature, step_size=min(.08, p["collision_step"])):
            poses = list(zip(path.x, path.y, path.yaw))
            old_gear, old_steer = current.gear, current.steer
            extra = 0
            for length, kind in zip(path.lengths, path.ctypes):
                if abs(length) < 1e-9:
                    continue
                gear, steer = (1 if length > 0 else -1), code[kind]
                extra += gear_cost(abs(length), gear, steer, old_gear, old_steer, p)
                old_gear, old_steer = gear, steer
            direction = path.directions
            if not p["reverse"] and any(length < -1e-9 for length in path.lengths):
                outcome = "reverse_disabled"
            else:
                outcome = "valid" if collision_free(world, poses) else "blocked"
            candidate = {"path": poses, "result": outcome, "analytic": True,
                         "cost": current.cost + extra, "directions": direction}
            # The upstream connector includes identical poses at segment boundaries.
            # Retain them in the candidate trace, but use only moving samples for gear metrics.
            samples = [(b, d) for a, b, d in zip(poses, poses[1:], direction[1:])
                       if dist(a[:2], b[:2]) > 1e-9]
            if samples:
                moving_poses, moving_gears = map(list, zip(*samples))
                options.append((candidate, State(moving_poses, moving_gears, old_steer,
                                                 current.cost + extra, current)))
        return options

    root = State([start], [1], 0, 0, None)
    serial = count()
    queue = [(estimate(root), next(serial), root)]
    best = {key(root): root}
    expanded = 0
    status, reason = "no_path", "대표 자세의 탐색 후보가 소진되었습니다."
    final = None
    while queue and expanded < p["iterations"]:
        stop = budget.stop()
        if stop:
            status, reason = stop
            break
        priority, _, current = heappop(queue)
        if best[key(current)] is not current:
            continue
        expanded += 1
        h = estimate(current)
        if h < 1e-7:
            trace.add("hybrid_expand", pose=current.pose, g=current.cost, h=h,
                      f=priority, candidates=[], gear=current.gear, steer=current.steer)
            final = current
            break
        connectors = analytic(current)
        valid = [(candidate, state) for candidate, state in connectors if candidate["result"] == "valid"]
        candidates = [candidate for candidate, _ in connectors]
        if valid:
            selected, final = min(valid, key=lambda entry: entry[1].cost)
            selected["result"] = "selected"
        else:
            for steer in steers:
                for gear in gears:
                    pose = current.pose
                    path = [pose]
                    for _ in range(primitive_count):
                        pose = car.move(*pose, ds * gear, steer, p["wheelbase"])
                        path.append(pose)
                    cost = current.cost + gear_cost(p["primitive"], gear, steer, current.gear,
                                                    current.steer, p)
                    outcome = "blocked"
                    if collision_free(world, path):
                        new = State(path[1:], [gear] * primitive_count, steer, cost, current)
                        index = key(new)
                        outcome = "kept"
                        if index not in best or cost < best[index].cost - 1e-9:
                            best[index] = new
                            heappush(queue, (cost + estimate(new), next(serial), new))
                            outcome = "accepted"
                    candidates.append({"path": path, "steer": steer, "gear": gear,
                                       "cost": cost, "result": outcome})
        trace.add("hybrid_expand", pose=current.pose, g=current.cost, h=h, f=priority,
                  candidates=candidates, gear=current.gear, steer=current.steer)
        if final is not None:
            break
    if final is not None:
        path, trace.directions = assemble(final)
        reverse = sum(dist(a[:2], b[:2]) for a, b, d in zip(path, path[1:], trace.directions[1:]) if d < 0)
        changes = sum(a != b for a, b in zip(trace.directions, trace.directions[1:]))
        return trace.finish("success", "목표 자세에 연결했습니다.", path, expanded=expanded,
                            reverse_m=reverse, gear_changes=changes, path_cost=final.cost, collision=False)
    if queue and expanded >= p["iterations"] and status == "no_path":
        status, reason = "budget", "상태 확장 한도 내에 목표 자세를 연결하지 못했습니다."
    return trace.finish(status, reason, expanded=expanded, collision=False)
