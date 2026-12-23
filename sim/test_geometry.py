import math
import unittest

from geometry import WALL, World


class GeometryTests(unittest.TestCase):
    def test_open_scoop(self):
        world = World([(.135, 0)], gap=0)
        self.assertIsNone(world.at((0, 0), 0))
        self.assertEqual(world.at((.012, 0), 0), 0)
        self.assertEqual(world.at((0, .11), 0), 0)
        self.assertIsNone(world.sweep((-.5, 0), (0, 0), 0))
        self.assertEqual(world.sweep((0, -.4), (0, .4), 0), 0)

    def test_corner_and_tangent(self):
        world = World([(.22, .176)], gap=0)
        self.assertIsNone(world.at((0, 0), 0))
        self.assertEqual(world.at((.01, .01), 0), 0)
        tangent = World([(0, .1795)], gap=0)
        self.assertEqual(tangent.sweep((-.5, 0), (.5, 0), 0), 0)
        self.assertIsNone(tangent.sweep((-.5, -.001), (.5, -.001), 0))

    def test_rotated_sweep(self):
        w = World([(0,0)])
        for start, end, yaw in [((0,-.4),(0,.4),math.pi/2),
                                 ((.5,.5),(-.5,-.5),-2.4)]:
            self.assertIsNone(w.at(start, yaw))
            self.assertIsNone(w.at(end, yaw))
            self.assertEqual(w.sweep(start,end,yaw), 0)

    def test_mid_arc(self):
        w = World([(.8, .7), (0, .215)])
        self.assertIsNone(w.at((0,0), 0))
        self.assertIsNone(w.at((0,0), math.pi))
        self.assertEqual(w.spin((0,0), 0, math.pi), 1)
        self.assertIsNone(w.spin((0,0), math.radians(179), math.radians(-179)))

    def test_wall(self):
        w = World([])
        self.assertIsNone(w.at((-1.404,-.85),0))
        self.assertEqual(w.spin((-1.404,-.85),0,1.),WALL)
        self.assertEqual(w.sweep((0,0),(1.4,0),0),WALL)
        self.assertIsNone(w.at((1.4,0),math.pi))

    def test_against_mujoco(self):
        import mujoco as mj
        import numpy as np
        from arena import model, reset

        m = model()
        d = mj.MjData(m)
        reset(m, d, 42)
        rng = np.random.default_rng(20)
        car, piece = m.body("car").id, m.body("piece0").id
        for _ in range(200):
            yaw = rng.uniform(-math.pi, math.pi)
            x, y = rng.uniform(-.245, .245, 2)
            d.qpos[:3] = (-.85, 0., yaw)
            d.qpos[3:6] = (-.85+x, y, .0085)
            mj.mj_forward(m, d)
            touching = any(set(m.geom_bodyid[pair]) == {car, piece} for pair in d.contact.geom)
            hit = World([(x, y)], gap=0).at((0,0), yaw)
            self.assertEqual(hit is not None, touching, (x,y,yaw))
