import math
import unittest

import mujoco as mj
import numpy as np

from arena import Match, model
from geometry import World
from local_planner import LocalPlanner
from trajectory import sections


class LocalTests(unittest.TestCase):
    def test_smooth_and_check(self):
        # 直角内侧放棋，让大切角侵入禁区，验证可缩小半径。
        path = [(-.8,0.),(0.,0.),(0.,.8)]
        obstacle = World([(-.155,.21)])
        ref, = sections(path, obstacle, 0.)
        self.assertGreater(len(ref.points), 3)
        self.assertLess(ref.length, 1.6)
        for a,b in zip(ref.points, ref.points[1:]):
            self.assertIsNone(obstacle.sweep(a,b,0.))
        self.assertLess(abs(ref.points[1][0]), .32)
        self.assertEqual(ref.sample(ref.length)[1], 0.)

    def test_reverse_requires_stop(self):
        refs = list(sections([(-.5,0), (0,0), (-.4,0)], World([]), 0))
        self.assertEqual(len(refs), 2)
        self.assertEqual(refs[0].caps[-1], 0.)

    def test_feedback_and_blockage(self):
        local = LocalPlanner([(-.9,0.),(0.,0.),(.7,.5)], World([]), 0.)
        args = ((.3,0.),(.3,0.,0.),0.,.02)
        left = local.command((-.85,-.02),*args)
        right = local.command((-.85,.02),*args)
        self.assertGreater(left[1],0)
        self.assertLess(right[1],0)
        local.world = World([(-.59,0)])
        self.assertIsNone(local.command((-.85,0.),*args))

    def test_continuous_two_bends_with_final_heading(self):
        m = model()
        d = mj.MjData(m)
        game = Match(m,d,seed=3)
        d.qpos[:3] = (-1.,0.,0.)
        self.assertTrue(game.go_to(1.,0.,math.pi/2))
        self.assertGreaterEqual(len(game.motion.route.path), 4)
        minimum = math.inf
        turn = game.motion.local.turn
        self.assertIsNotNone(turn)
        car = m.body("car").id
        for _ in range(5000):
            game.step()
            if abs(d.qpos[0]) < .65:
                minimum = min(minimum, math.hypot(*d.qvel[:2]))
                if game.motion.local.progress < turn.start-.05:
                    self.assertEqual(game.drive.sent[2], 0.)
            self.assertFalse(np.any(m.geom_bodyid[d.contact.geom] == car))
            if not game.motion.target:
                break
        self.assertEqual(game.motion.status, "arrived")
        self.assertGreater(minimum,.2)
        self.assertEqual(game.motion.replans,0)
        self.assertLess(math.dist(d.qpos[:2],(1.,0.)), .002)
        self.assertLess(abs(d.qpos[2]-math.pi/2),math.radians(.5))
