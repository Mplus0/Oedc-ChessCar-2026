import math
import unittest

from arena import model, layout
from benchmark_routes import traverse
from geometry import World
from planning import plan


class PlanningTests(unittest.TestCase):
    def test_direct_and_blocked(self):
        w = World([(0,0)])
        self.assertEqual(len(plan(w, (-.8,.5,0),(.8,.5,0)).path), 2)
        self.assertFalse(plan(w, (-.8,.5,0),(0,0,0)).path)
        self.assertFalse(plan(w, (0,0,0),(.8,0,0)).path)
        self.assertFalse(plan(w, (-.8,.5,0),(0,-.215,math.pi)).path)

    def test_disconnected(self):
        w = World([(0, i*.15) for i in range(-6,7)])
        self.assertEqual(plan(w,(-.7,0,0),(.7,0,0)).reason, "no route")

    def test_deterministic_graph(self):
        for seed in range(8):
            w = World(layout(seed))
            for yaw in (0., .61, math.pi):
                args = (w, (-.8,0,yaw),(.8,0,yaw))
                route = plan(*args)
                self.assertEqual(route,plan(*args))
                self.assertGreater(len(route.path), 2)
                for a,b in zip(route.path,route.path[1:]):
                    self.assertIsNone(w.sweep(a,b,yaw))

    def test_contacts(self):
        m = model()
        for white in (True, False):
            self.assertGreater(traverse(m,42,white)[3], 0)

    def test_change_destination(self):
        import mujoco as mj
        from arena import Match
        m = model()
        game = Match(m, mj.MjData(m))
        game.go_to(.9,.35)
        for _ in range(250):
            game.step()
        self.assertTrue(game.go_to(-.85,-.5))
        self.assertEqual(game.motion.status, "braking")
        for _ in range(3000):
            game.step()
            if not game.motion.target:
                break
        self.assertEqual(game.motion.status, "arrived")
        self.assertLess(math.dist(game.data.qpos[:2],(-.85,-.5)),.002)
