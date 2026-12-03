import gzip
import json
import unittest
from math import dist, radians, sqrt, tan
from threading import Event
from uuid import uuid4

import numpy as np

from algorithms import dynamic, hybrid
from algorithms.sources import car, dwa
from app import app
from simulation.catalog import PRESETS
from simulation.environment import Environment, World
from simulation.runner import parameters, run


def env(name):
    return PRESETS[name]["environment"]


class GridTests(unittest.TestCase):
    def test_open_distances(self):
        e = env("open")
        for connectivity, expected in (("4", 22), ("8", 8 + 7 * sqrt(2))):
            with self.subTest(model=connectivity):
                t = run("dijkstra", e, {"connectivity": connectivity})[0]
                self.assertEqual(t.status, "success")
                self.assertAlmostEqual(t.metrics["path_cost"], expected)
                self.assertAlmostEqual(t.metrics["length_m"], expected)

    def test_detour_and_admissible_cost_agreement(self):
        e = env("maze")
        world = World(Environment.load(e))
        t, a = run("astar", e, {"heuristic": "octile"}, "grid")
        for trace in (t, a):
            self.assertEqual(trace.status, "success")
            self.assertTrue(all(world.edge_clear(p, q, .5) for p, q in zip(trace.path, trace.path[1:])))
        self.assertAlmostEqual(t.metrics["path_cost"], a.metrics["path_cost"])
        self.assertLess(a.metrics["expanded"], t.metrics["expanded"])

    def test_weight_and_failure(self):
        zero, = run("astar", env("maze"), {"weight": 0})
        weighted, = run("astar", env("maze"), {"weight": 2})
        baseline, = run("dijkstra", env("maze"), {})
        self.assertEqual(zero.path, baseline.path)
        self.assertNotEqual(zero.metrics["expanded"], weighted.metrics["expanded"])
        self.assertAlmostEqual(weighted.metrics["path_cost"], weighted.metrics["length_m"])
        self.assertTrue(all(abs(s["node"]["f"] - s["node"]["g"] - 2*s["node"]["h"]) < 1e-8
                            for s in weighted.steps))
        partition = {**env("open"), "obstacles": [(12, y, .7) for y in range(19)]}
        failed, = run("astar", partition, {})
        self.assertEqual(failed.status, "no_path")
        self.assertFalse(failed.path)

    def test_thin_obstacle_between_grid_points(self):
        e = {**env("open"), "start": (5, 5), "goal": (6, 5), "obstacles": [(5.5, 5, .11)]}
        t, = run("astar", e, {"radius": 0})
        self.assertEqual(t.status, "success")
        self.assertGreater(t.metrics["length_m"], 1)


class RRTTests(unittest.TestCase):
    def test_seed_expansion_and_path(self):
        e = env("avoid")
        a, = run("rrt", e, {})
        b, = run("rrt", e, {})
        self.assertEqual(a.steps, b.steps)
        self.assertEqual(a.path, b.path)
        self.assertEqual(a.status, "success")
        self.assertEqual(tuple(a.path[0]), e["start"])
        self.assertEqual(tuple(a.path[-1]), e["goal"])
        self.assertEqual(a.steps[-1]["kind"], "rrt_connect")
        world = World(Environment.load(e))
        tree_edges = [s["edge"] for s in a.steps if s["kind"] == "rrt_check" and s["result"] == "accepted"]
        self.assertEqual(len(tree_edges), a.metrics["accepted"])
        self.assertTrue(all(dist(edge[0], edge[-1]) <= 2.000000001 for edge in tree_edges))
        self.assertTrue(all(world.edge_clear(edge[0], edge[-1], .5) for edge in tree_edges))
        self.assertTrue(all(world.edge_clear(p, q, .5) for p, q in zip(a.path, a.path[1:])))
        other, = run("rrt", e, {"seed": 23})
        self.assertNotEqual(other.steps[0]["sample"], a.steps[0]["sample"])

    def test_budget(self):
        t, = run("rrt", env("maze"), {"iterations": 1, "goal_bias": 100})
        self.assertEqual(t.status, "budget")
        self.assertEqual(t.metrics["samples"], 1)
        self.assertTrue(t.steps[0]["biased"])
        self.assertEqual([s["kind"] for s in t.steps], ["rrt_sample", "rrt_nearest", "rrt_steer", "rrt_check"])


class HybridTests(unittest.TestCase):
    def test_pose_parking_and_kinematics(self):
        e = env("parking")
        t, = run("hybrid", e, {})
        self.assertEqual(t.status, "success")
        self.assertGreater(t.metrics["reverse_m"], 0)
        self.assertGreater(t.metrics["gear_changes"], 0)
        self.assertTrue(hybrid.collision_free(World(Environment.load(e)), t.path))
        self.assertLess(dist(t.path[-1][:2], e["goal"]), 1e-8)
        self.assertAlmostEqual(car.pi_2_pi(t.path[-1][2] - radians(e["goal_yaw"])), 0)
        curvature = tan(radians(t.configuration["max_steer"])) / t.configuration["wheelbase"]
        for a, b, gear in zip(t.path, t.path[1:], t.directions[1:]):
            length = dist(a[:2], b[:2])
            self.assertLessEqual(abs(car.pi_2_pi(b[2] - a[2])), 1.003 * curvature * length + 1e-7)
            self.assertGreaterEqual(gear * ((b[0] - a[0]) * np.cos(a[2]) + (b[1] - a[1]) * np.sin(a[2])), -1e-8)
        self.assertTrue(any(c["result"] == "blocked" for s in t.steps for c in s["candidates"]))
        forward, = run("hybrid", e, {"reverse": False, "iterations": 100})
        self.assertTrue(all(d > 0 for d in forward.directions))
        self.assertTrue(all(c.get("gear", 1) > 0 for s in forward.steps for c in s["candidates"]))
        self.assertGreater(hybrid.gear_cost(3, -1, 0, 1, 0, t.configuration),
                           hybrid.gear_cost(3, 1, 0, 1, 0, t.configuration))

    def test_footprint_collision(self):
        e = {**env("open"), "obstacles": [(7.4, 5, .2)]}
        with self.assertRaisesRegex(ValueError, "차체"):
            run("hybrid", e, {})


class DynamicWindowTests(unittest.TestCase):
    def test_window_prediction_and_motion(self):
        config = dynamic.configuration(parameters("dwa", {}))
        x = np.array([4., 9., 0., 0., 0.])
        window = dwa.calc_dynamic_window(x, config)
        np.testing.assert_allclose(window, [0, .8*.3, -radians(120)*.3, radians(120)*.3])
        t, = run("dwa", env("narrow"), {})
        self.assertEqual(t.status, "success")
        self.assertEqual(len(t.path), t.metrics["applied_steps"] + 1)
        for step in t.steps:
            v0, v1, a0, a1 = step["window"]
            for c in step["candidates"]:
                self.assertLessEqual(v0 - 1e-12, c["v"])
                self.assertLessEqual(c["v"], v1 + 1e-12)
                self.assertLessEqual(a0 - 1e-12, c["omega"])
                self.assertLessEqual(c["omega"], a1 + 1e-12)
                if c["collision"]:
                    self.assertIsNone(c["cost"])
            picked = step["candidates"][step["selected"]]
            self.assertFalse(picked["collision"])
            self.assertAlmostEqual(picked["cost"], min(c["cost"] for c in step["candidates"] if c["cost"] is not None))
            np.testing.assert_allclose(step["after"], dwa.motion(np.array(step["pose"]),
                                                                [picked["v"], picked["omega"]], config.dt))

    def test_default_cases_and_step_budget(self):
        for name, expected in (("open", "success"), ("avoid", "success"), ("dead", "stuck")):
            with self.subTest(scenario=name):
                t, = run("dwa", env(name), {})
                self.assertEqual(t.status, expected)
                self.assertFalse(t.metrics["collision"])
                if name != "open":
                    self.assertGreater(t.metrics["rejected_candidates"], 0)
        t, = run("dwa", env("open"), {"steps": 15})
        self.assertEqual(t.status, "timeout")


class ApiTests(unittest.TestCase):
    def test_routes_compression_and_invalid_retry(self):
        with app.test_client() as client:
            self.assertEqual(client.get("/").status_code, 200)
            with client.get("/guide") as guide:
                self.assertEqual(guide.status_code, 200)
            self.assertEqual(len(client.get("/api/catalog").json["lessons"]), 5)
            for name, preset in (("dijkstra", "open"), ("astar", "maze"), ("rrt", "avoid"),
                                 ("dwa", "avoid"), ("hybrid", "parking")):
                with self.subTest(algorithm=name):
                    body = {"algorithm": name, "environment": env(preset)}
                    response = client.post(f"/api/run/{uuid4()}", json=body, headers={"Accept-Encoding": "gzip"})
                    self.assertEqual(response.status_code, 200)
                    result = json.loads(gzip.decompress(response.data)) if response.content_encoding == "gzip" else response.json
                    self.assertEqual(result["traces"][0]["status"], "success")
            url = f"/api/run/{uuid4()}"
            invalid = {"algorithm": "astar", "environment": {**env("open"), "start": (-1, 0)}}
            self.assertEqual(client.post(url, json=invalid).status_code, 400)
            self.assertEqual(client.post(url, json={"algorithm": "astar", "environment": env("open")}).status_code, 200)

    def test_cancel(self):
        event = Event()
        event.set()
        t, = run("dijkstra", env("open"), {}, cancelled=event)
        self.assertEqual(t.status, "cancelled")
        self.assertFalse(t.steps)

    def test_reference_role(self):
        hybrid_trace, reference = run("hybrid", env("parking"), {}, "reference")
        self.assertEqual(hybrid_trace.algorithm, "hybrid")
        self.assertEqual(reference.algorithm, "astar")
        self.assertNotEqual(hybrid_trace.path, reference.path)


if __name__ == "__main__":
    unittest.main()
