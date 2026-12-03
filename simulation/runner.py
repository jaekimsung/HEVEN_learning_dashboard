"""Validate inputs and dispatch algorithm work independently of the UI."""
from math import isfinite
from time import perf_counter

from algorithms import dynamic, grid, hybrid, rrt
from simulation.catalog import P
from simulation.environment import Environment, World
from simulation.trace import Budget


def parameters(name, supplied):
    if name not in P or not isinstance(supplied, dict):
        raise ValueError("지원하는 알고리즘과 파라미터를 선택하세요.")
    result = {}
    for key, spec in P[name].items():
        raw = supplied.get(key, spec["default"])
        if "options" in spec:
            token = str(raw).lower()
            if token not in spec["options"]:
                raise ValueError(f'{spec["label"]} 값을 확인하세요.')
            result[key] = token == "true" if isinstance(spec["default"], bool) else token
            continue
        try:
            value = float(raw)
        except (ValueError, TypeError, OverflowError) as error:
            raise ValueError(f'{spec["label"]}에 숫자를 입력하세요.') from error
        if not isfinite(value) or not spec["min"] <= value <= spec["max"]:
            raise ValueError(f'{spec["label"]}의 범위는 {spec["min"]}–{spec["max"]}입니다.')
        if key in {"iterations", "seed", "steps"}:
            if not value.is_integer():
                raise ValueError(f'{spec["label"]}는 정수여야 합니다.')
            value = int(value)
        result[key] = value
    return result


def run(name, environment, supplied, mode="single", cancelled=None):
    env = Environment.load(environment)
    world = World(env)
    p = parameters(name, supplied)

    def solve(algorithm, config):
        budget = Budget(cancelled=cancelled)
        if algorithm in {"dijkstra", "astar"}:
            trace = grid.plan(algorithm, world, config, budget)
        else:
            trace = {"hybrid": hybrid, "rrt": rrt, "dwa": dynamic}[algorithm].plan(world, config, budget)
        trace.metrics["planning_ms"] = (perf_counter() - budget.start) * 1000
        return trace

    if mode == "grid":
        shared = {key: p[key] for key in P["dijkstra"]}
        astar = parameters("astar", {**shared, **p})
        return [solve("dijkstra", shared), solve("astar", astar)]
    traces = [solve(name, p)]
    if mode == "reference" and name in {"hybrid", "rrt", "dwa"}:
        # A reference graph uses its own explicit constraints.
        try:
            traces.append(solve("astar", parameters("astar", {})))
        except ValueError as error:
            from simulation.trace import Trace
            traces.append(Trace("astar", {}, {}).finish("invalid", str(error)))
    return traces
