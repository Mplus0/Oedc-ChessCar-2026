import math
import unittest

import mujoco as mj
import numpy as np

from arena import Match, model
from geometry import World, wrap
from motion import Motion, STOP
from unittest.mock import patch


class NavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()
        cls.car = cls.m.body("car").id

    def setUp(self):
        self.d = mj.MjData(self.m)
        self.game = Match(self.m, self.d)

    def finish(self, expected="arrived"):
        game = self.game
        goal = game.motion.target
        for _ in range(7000):
            game.step()
            if game.command[2] and not (game.motion.local and game.motion.local.turn):
                self.assertEqual(game.command[:2], (0.,0.))
            self.assertFalse(np.any(self.m.geom_bodyid[self.d.contact.geom] == self.car))
            if game.motion.target is None:
                break
        self.assertEqual(game.motion.status, expected)
        if expected == "arrived":
            self.assertLess(math.dist(self.d.qpos[:2], goal[:2]), .002)
            self.assertLess(abs(wrap(self.d.qpos[2]-goal[2])), math.radians(.5))

    @patch("motion.schedule", return_value=None)
    def test_between_two_walls(self, _schedule):
        for sign in (1,-1):
            self.game = Match(self.m, self.d, white=sign < 0)
            self.assertTrue(self.game.go_to(sign*1.36, -sign*.6, math.pi if sign > 0 else 0.))
            motion = self.game.motion
            self.assertTrue(motion.future)
            self.assertNotEqual(*motion.route.path)
            self.finish()
            self.assertEqual(motion.replans, 0)

    @patch("motion.schedule", return_value=None)
    def test_start_turn(self, _schedule):
        self.d.qpos[:3] = (-.8,-.6,0)
        self.assertTrue(self.game.go_to(1.36,-.6,math.pi))
        self.assertEqual(*self.game.motion.route.path)
        self.finish()

    def block(self, point):
        self.d.qpos[:3] = (-1.,-.6,0.)
        self.assertTrue(self.game.go_to(1.,-.6))
        for _ in range(15*self.game.stride):
            self.game.step()
        self.d.qpos[3:5] = point
        self.d.qvel[3:9] = 0
        mj.mj_forward(self.m,self.d)
        self.game.step()

    def test_new_obstacle(self):
        self.block((0.,-.6))
        self.assertEqual(self.game.motion.status, "replanning")
        self.assertEqual(self.game.drive.sent, STOP)
        self.finish()
        self.assertEqual(self.game.motion.replans, 1)

    def test_distant_change(self):
        self.block((0.,.6))
        self.finish()
        self.assertEqual(self.game.motion.replans, 0)

    def test_goal_occupied(self):
        self.block((1.,-.6))
        self.finish("blocked pose")
        self.assertEqual(self.game.drive.sent, STOP)

    def test_cancel_during_braking(self):
        self.block((0.,-.6))
        self.game.stop()
        for _ in range(300):
            self.game.step()
        self.assertIsNone(self.game.motion.target)
        self.assertEqual(self.game.drive.sent, STOP)

    def test_stall_and_retry_limit(self):
        m = Motion()
        m.start(STOP,0.,1.,0.)
        for i in range(4):
            m.command(STOP, STOP, i, (.3,0.,0.))
            self.assertEqual(m.command(STOP, STOP, i+.55, (.3,0.,0.)), STOP)
            m.command(STOP, STOP, i+.65)
        self.assertEqual(m.status, "replan limit")
        self.assertIsNone(m.target)

    @patch("motion.schedule", return_value=None)
    def test_swept_turn_and_future(self, _schedule):
        for obstacle, reason in [((0.,.215),"turn blocked"), ((.8,0.),"exit blocked")]:
            m = Motion()
            m.start(STOP,0.,1.36,0.,math.pi)
            m.command(STOP,STOP,.02, world=World([obstacle]))
            self.assertEqual(m.reason,reason)

    def test_deviation(self):
        for pose in [(0.,.06,0.), (0.,0.,.1)]:
            m = Motion()
            m.start(STOP,0.,1.,0.)
            self.assertEqual(m.command(pose, STOP,.02), STOP)
            self.assertEqual(m.status, "replanning")
            m.command(pose, STOP,.04)
            self.assertEqual(m.target, (1.,0.,0.))
            self.assertEqual(m.route.path[0], pose[:2])

    def test_obstruction_on_smooth_path(self):
        m = Motion()
        m.start((-.9,0.,0.),0.,.9,0.,world=World([(0.,0.)]))
        ref = m.local.profile
        point = ref.points[len(ref.points)//2]
        m.command((-.9,0.,0.), STOP,.02,world=World([(0.,0.),point]))
        self.assertEqual(m.reason,"route blocked")
