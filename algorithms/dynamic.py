"""DWA velocity selection using local PythonRobotics motion and heading cost."""
from math import ceil, dist, radians

import numpy as np

from algorithms.sources import dwa
from simulation.trace import Trace


def configuration(p):
    config = dwa.Config()
    for key in ("max_speed", "min_speed", "max_accel", "v_resolution", "dt",
                "predict_time", "to_goal_cost_gain", "speed_cost_gain", "obstacle_cost_gain"):
        setattr(config, key, p[key])
    for key in ("max_yaw_rate", "max_delta_yaw_rate", "yaw_rate_resolution"):
        setattr(config, key, radians(p[key]))
    config.robot_radius = p["radius"]
    return config


def samples(lo, hi, step):
    # Include reachable bounds and zero; use the configured spacing in between.
    interior = np.arange(lo, hi, step).tolist()
    return sorted(set(interior + [hi] + ([0.0] if lo < 0 < hi else [])))


def predict(x, v, omega, config):
    # Same motion as upstream, with an explicit integer interval count.
    state = x.copy()
    poses = [state.copy()]
    for _ in range(ceil(config.predict_time / config.dt)):
        dwa.motion(state, (v, omega), config.dt)
        poses.append(state.copy())
    return np.asarray(poses)


def clearance(world, xy):
    e = world.env
    x, y = xy.T
    wall = min(x.min(), y.min(), (e.width - x).min(), (e.height - y).min())
    if not world.circles.size:
        return float(wall)
    ox, oy, radius = world.circles.T
    return float(min(wall, (np.hypot(x[:, None] - ox, y[:, None] - oy) - radius).min()))


def plan(world, p, budget):
    e = world.env
    config = configuration(p)
    world.validate_endpoints(config.robot_radius, goal_radius=0)
    # Bound worst case independently of the current state for predictable trace size.
    nv = ceil(min(2 * config.max_accel * config.dt, config.max_speed - config.min_speed)
              / config.v_resolution) + 2
    nw = ceil(min(2 * config.max_delta_yaw_rate * config.dt, 2 * config.max_yaw_rate)
              / config.yaw_rate_resolution) + 2
    if nv * nw > 180 or nv * nw * ceil(config.predict_time / config.dt) * p["steps"] > 1_100_000:
        raise ValueError("DWA 후보 예산을 초과했습니다. 속도 샘플 간격을 늘리거나 예측 시간 또는 스텝 수를 줄이세요.")
    x = np.array([*e.start, radians(e.start_yaw), 0.0, 0.0])
    trace = Trace("dwa", {"pose": x.tolist(), "radius": config.robot_radius}, p)
    actual = [x.tolist()]
    status, reason = "timeout", "시뮬레이션 스텝 한도에 도달했습니다."
    reached = lambda: dist(x[:2], e.goal) <= config.robot_radius
    if reached():
        status, reason = "success", "시작 위치가 목표 허용 반경 안에 있습니다."

    for _ in range(p["steps"] if status != "success" else 0):
        stop = budget.stop()
        if stop:
            status, reason = stop
            break
        window = dwa.calc_dynamic_window(x, config)
        candidates = []
        selected, best = None, float("inf")
        for v in samples(*window[:2], config.v_resolution):
            for omega in samples(*window[2:], config.yaw_rate_resolution):
                prediction = predict(x, v, omega, config)
                xy = prediction[:, :2]
                gap = clearance(world, xy)
                heading = config.to_goal_cost_gain * dwa.calc_to_goal_cost(prediction, e.goal)
                speed = config.speed_cost_gain * (config.max_speed - v)
                collision = gap <= config.robot_radius or any(
                    not world.edge_clear(a, b, config.robot_radius) for a, b in zip(xy, xy[1:]))
                obstacle = None if collision else config.obstacle_cost_gain / gap
                cost = None if collision else heading + speed + obstacle
                if cost is not None and cost <= best:
                    best, selected = cost, len(candidates)
                candidates.append({"v": v, "omega": omega, "heading": heading, "speed": speed,
                                   "obstacle": obstacle, "cost": cost, "clearance": gap,
                                   "path": xy.round(5).tolist(), "collision": collision})
        before = x.tolist()
        if selected is not None:
            chosen = candidates[selected]
            dwa.motion(x, (chosen["v"], chosen["omega"]), config.dt)
            actual.append(x.tolist())
        trace.add("dwa_control", pose=before, after=x.tolist(), window=window, candidates=candidates,
                  selected=selected, distance=dist(x[:2], e.goal), elapsed=(len(actual) - 1) * config.dt)
        if selected is None:
            status, reason = "stuck", "현재 속도 창에서 충돌 없이 적용할 제어가 없습니다."
            break
        if not world.circle_clear(x[:2], config.robot_radius):
            status, reason = "collision", "적용한 입력에서 충돌이 감지되었습니다."
            break
        if reached():
            status, reason = "success", "로봇 중심이 목표 허용 반경에 들어왔습니다."
            break
        lookback = ceil(5 / config.dt)
        if len(actual) > lookback and max(dist(s[:2], actual[-1][:2])
                                          for s in actual[-lookback:]) < .35:
            status, reason = "stuck", "최근 약 5초 동안 로봇 중심의 이동 범위가 0.35 m 미만입니다."
            break

    return trace.finish(status, reason, actual, control_steps=len(trace.steps),
                        applied_steps=len(actual) - 1, final_distance_m=dist(x[:2], e.goal),
                        collision=status == "collision", reached=status == "success",
                        rejected_candidates=sum(c["collision"] for step in trace.steps for c in step["candidates"]))
