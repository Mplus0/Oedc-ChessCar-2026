import math
import unittest

import mujoco as mj

from arena import Match, model
from motion import wrap


class MotionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def setUp(self):
        self.game = Match(self.m, mj.MjData(self.m))
        self.d = self.game.data

    def finish(self):
        goal = self.game.motion.target
        self.assertIsNotNone(goal)
        for _ in range(6000):
            self.game.step()
            if self.game.motion.target is None:
                break
        self.assertEqual(self.game.motion.status, "arrived")
        for _ in range(100):
            self.game.step()
        self.assertLess(math.dist(self.d.qpos[:2], goal[:2]), .002)
        self.assertLess(abs(wrap(self.d.qpos[2]-goal[2])), math.radians(.5))
        self.assertLess(max(abs(self.d.qvel[:3])), .001)

    def test_mirror(self):
        for sign in (-1, 1):
            self.game = Match(self.m, self.d, white=sign == 1)
            self.game.go_to(.85*sign, .55*sign, -sign*math.pi/2)
            self.finish()
            self.game.go_to(.65*sign, .52*sign)
            self.finish()
            self.assertLess(abs(wrap(self.d.qpos[2] + sign*math.pi/2)), .005)

    def test_turn_short_way(self):
        self.d.qpos[:3] = (-.7, .1, math.radians(179))
        self.game.turn_to(math.radians(-179))
        self.finish()
        self.assertGreater(self.d.qpos[2], math.pi)
        self.assertLess(self.d.time, 1.)

    def test_walls(self):
        self.assertFalse(self.game.turn_to(math.pi/2))
        self.assertFalse(self.game.go_to(1.4, 0))
        self.assertEqual(self.game.motion.status, 'wall limit')
        self.assertTrue(self.game.go_to(-.8, -.55))

    def test_interrupt(self):
        g = self.game
        g.go_to(-.8, -.55)
        g.step()
        g.pause()
        t = self.d.time
        g.step()
        self.assertEqual(t, self.d.time)
        g.resume()
        self.assertIsNotNone(g.motion.target)
        g.step(.1)
        self.assertIsNone(g.motion.target)
        g.go_to(-.8, -.55)
        g.pause(True)
        self.assertIsNone(g.motion.target)
        g.reset(43)
        g.go_to(-.8, -.55)
        g.reset(44)
        self.assertIsNone(g.motion.target)

    def test_timeout_and_end(self):
        g = self.game
        g.go_to(-.8, -.55)
        self.d.time = 15
        g.step()
        self.assertEqual(g.motion.status, 'timeout')
        self.d.time = 119.998
        g.go_to(-.8, -.55)
        g.step()
        self.assertIsNone(g.motion.target)
        self.assertFalse(g.turn_to(0))

    def test_full_speed_stop(self):
        for sign in (1, -1):
            game = Match(self.m, self.d, white=sign < 0)
            self.assertTrue(game.go_to(.9*sign, -.85*sign))
            peak = over = 0.
            for _ in range(3000):
                game.step()
                peak = max(peak, math.hypot(*self.d.qvel[:2]))
                over = max(over, sign*self.d.qpos[0] - .9)
                if not game.motion.target:
                    break
            self.assertEqual(game.motion.status, "arrived")
            self.assertGreater(peak, .89)
            self.assertLess(over, .002)
