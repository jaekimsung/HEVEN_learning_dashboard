"""Basic PythonRobotics RRT, instrumented at four operations per iteration."""
from math import dist
from random import Random

from algorithms.sources import RRT
from simulation.trace import Trace


def plan(world, p, budget):
    e = world.env
    radius = p["radius"]
    world.validate_endpoints(radius)
    planner = RRT(e.start, e.goal, e.obstacles, [0, max(e.width, e.height)],
                  expand_dis=p["step"], path_resolution=p["collision_step"],
                  robot_radius=radius)
    planner.node_list = [planner.start]
    rng = Random(p["seed"])
    trace = Trace("rrt", {"xy": e.start}, p)
    accepted = samples = rejected = 0
    xy = lambda n: (n.x, n.y)
    if e.start == e.goal:
        return trace.finish("success", "시작점이 이미 목표점입니다.", [e.start],
                            samples=0, accepted=0, rejected=0, tree=1, collision=False)
    status, reason = "budget", "샘플 횟수 한도 내에 목표를 연결하지 못했습니다."

    def edge(node):
        return list(zip(node.path_x, node.path_y))

    def result(node):
        if dist(xy(node.parent), xy(node)) < 1e-9:
            return "duplicate"
        if (RRT.check_collision(node, e.obstacles, radius)
                and world.edge_clear(xy(node.parent), xy(node), radius)):
            return "accepted"
        return "blocked"

    for i in range(1, p["iterations"] + 1):
        stop = budget.stop()
        if stop:
            status, reason = stop
            break
        biased = rng.random() * 100 < p["goal_bias"]
        sample = planner.end if biased else RRT.Node(
            rng.uniform(radius, e.width - radius), rng.uniform(radius, e.height - radius))
        samples += 1
        data = {"sample": xy(sample), "biased": biased, "iteration": i}
        trace.add("rrt_sample", **data)
        nearest = planner.node_list[RRT.get_nearest_node_index(planner.node_list, sample)]
        data["nearest"] = xy(nearest)
        distance = dist(xy(nearest), xy(sample))
        trace.add("rrt_nearest", **data, distance=distance)
        target = sample
        if distance > p["step"]:
            fraction = p["step"] / distance
            target = RRT.Node(nearest.x + (sample.x - nearest.x) * fraction,
                              nearest.y + (sample.y - nearest.y) * fraction)
        candidate = planner.steer(nearest, target)
        data["edge"] = edge(candidate)
        trace.add("rrt_steer", **data)
        check = result(candidate)
        trace.add("rrt_check", **data, result=check)
        if check != "accepted":
            rejected += 1
            continue
        planner.node_list.append(candidate)
        accepted += 1
        if planner.calc_dist_to_goal(*xy(candidate)) <= p["step"]:
            link = planner.steer(candidate, planner.end, p["step"])
            check = "accepted" if xy(candidate) == e.goal else result(link)
            trace.add("rrt_connect", sample=xy(sample), nearest=xy(candidate),
                      edge=edge(link), result=check, iteration=i)
            if check == "accepted":
                path = list(reversed(planner.generate_final_course(len(planner.node_list) - 1)))
                if len(path) >= 2 and path[-1] == path[-2]:
                    path.pop()
                return trace.finish("success", "충돌 검사에 통과한 간선으로 목표를 연결했습니다.",
                                    path, samples=samples, accepted=accepted, rejected=rejected,
                                    tree=len(planner.node_list), collision=False)
    return trace.finish(status, reason, samples=samples, accepted=accepted, rejected=rejected,
                        tree=len(planner.node_list))
