"""Instrumented relaxation loop based on PythonRobotics Dijkstra/AStar."""
from functools import cache
from heapq import heappop, heappush
from itertools import count
from math import hypot, sqrt

from algorithms.sources import AStarPlanner, DijkstraPlanner
from simulation.trace import Trace


def plan(name, world, p, budget):
    env = world.env
    resolution = p["resolution"]
    radius = p["radius"] + p["inflation"]
    world.validate_endpoints(radius)
    weight = p.get("weight", 0)
    heuristic = p.get("heuristic", "euclidean")
    planner = AStarPlanner if name == "astar" else DijkstraPlanner
    motion = planner.get_motion_model()[:int(p["connectivity"])]

    def xy(cell):
        return [cell[0] * resolution, cell[1] * resolution]

    def cell(point):
        return tuple(round(value / resolution) for value in point)

    start, goal = cell(env.start), cell(env.goal)

    @cache
    def clear(key):
        return world.circle_clear(xy(key), radius)

    if not clear(start) or not clear(goal):
        raise ValueError("격자에 스냅된 시작점 또는 목표점이 충돌합니다. 위치나 해상도를 조정하세요.")

    @cache
    def estimate(key):
        if name == "dijkstra":
            return 0.0
        dx, dy = abs(key[0] - goal[0]), abs(key[1] - goal[1])
        if heuristic == "manhattan":
            return (dx + dy) * resolution
        if heuristic == "octile":
            return (max(dx, dy) + (sqrt(2) - 1) * min(dx, dy)) * resolution
        return hypot(dx, dy) * resolution

    def node(key, g, parent):
        h = estimate(key)
        return {"xy": xy(key), "g": g, "h": h, "f": g + weight * h,
                "parent": xy(parent) if parent is not None else None}

    initial = node(start, 0, None)
    trace = Trace(name, {"node": initial, "goal": xy(goal)}, p)
    serial = count()
    frontier = [(initial["f"], next(serial), start, 0.0)]
    costs, closed, parents = {start: 0.0}, set(), {}
    lineage = {start: (start, None)}
    expanded = 0
    status, reason = "no_path", "연결된 격자 노드를 모두 검사했습니다."

    while frontier:
        stop = budget.stop()
        if stop:
            status, reason = stop
            break
        _, _, current, g = heappop(frontier)
        if g != costs[current] or current in closed:
            continue
        current_node = node(current, g, parents.get(current))
        if current == goal:
            trace.add("grid_goal", node=current_node)
            path = []
            link = lineage[current]
            while link is not None:
                point, link = link
                path.append(xy(point))
            return trace.finish("success", "우선순위 큐에서 목표 노드를 선택했습니다.",
                                path[::-1], expanded=expanded, discovered=len(costs),
                                path_cost=g, collision=False)

        closed.add(current)
        expanded += 1
        neighbors = []
        for dx, dy, cost in motion:
            key = current[0] + dx, current[1] + dy
            new = g + cost * resolution
            old = costs.get(key)
            candidate = node(key, new, current)
            record = {**candidate, "old": old, "result": "kept"}
            if not clear(key) or not world.edge_clear(xy(current), candidate["xy"], radius):
                record["result"] = "blocked"
            elif old is None or new < old - 1e-10:
                record["result"] = "reopened" if key in closed else "updated"
                closed.discard(key)
                costs[key], parents[key] = new, current
                lineage[key] = (key, lineage[current])
                heappush(frontier, (candidate["f"], next(serial), key, new))
            neighbors.append(record)
        trace.add("grid_expand", node=current_node, neighbors=neighbors,
                  open_count=len(costs) - len(closed), closed_count=len(closed))

    return trace.finish(status, reason, expanded=expanded, discovered=len(costs))
