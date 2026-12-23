"""连续航向、锁头退化和动态重规划的 MuJoCo 回归。"""
import math
import unittest

import mujoco as mj
import numpy as np

import config as cfg
from arena import Match, model
from dcar import wheel_load
from geometry import World, wrap
from joint import Turn
from motion import STOP
from trajectory import Profile


class JointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()
        cls.car = cls.m.body("car").id

    def run_goal(self, start, goal, white=False, insert=False):
        d = mj.MjData(self.m)
        game = Match(self.m,d,white=white)
        if start:
            d.qpos[:3] = start
            game.drive.heading = start[2]
        self.assertTrue(game.go_to(*goal))
        motion = game.motion
        local = motion.local
        self.assertIsNotNone(local.turn)
        minimum, error, simultaneous = math.inf, 0., 0
        for i in range(6000):
            if insert and i == game.stride*40:
                self.assertGreater(abs(game.drive.sent[2]),.1)
                d.qpos[3:5] = (.25,-.6)
                d.qvel[3:9] = 0
                mj.mj_forward(self.m,d)
            game.step()
            self.assertFalse(np.any(self.m.geom_bodyid[d.contact.geom] == self.car))
            if insert and i == game.stride*40:
                self.assertEqual(motion.status,"replanning")
                self.assertEqual(game.drive.sent,STOP)
            if not motion.target:
                break
            if i % game.stride:
                continue
            self.assertLessEqual(wheel_load(*game.drive.sent),cfg.DRIVE_BUDGET+1e-9)
            speed = math.hypot(*d.qvel[:2])
            if speed > .08 and abs(d.qvel[2]) > .1:
                simultaneous += 1
            if not insert:
                s = local.progress
                angle = local.turn.sample(s)[0]
                error = max(error,abs(wrap(angle-d.qpos[2])))
                if .1 < s/local.profile.length < .9:
                    minimum = min(minimum,speed)
                if math.dist(d.qpos[:2],goal[:2]) < .02:
                    self.assertLess(abs(wrap(d.qpos[2]-goal[2])),math.radians(.5))
        self.assertEqual(motion.status,"arrived")
        self.assertEqual(motion.replans,int(insert))
        self.assertGreater(simultaneous,5)
        self.assertLess(math.dist(d.qpos[:2],goal[:2]),.002)
        self.assertLess(abs(wrap(d.qpos[2]-goal[2])),math.radians(.5))
        if not insert:
            self.assertLess(error,math.radians(2))
            self.assertGreater(minimum,.1)
        return local.turn

    def test_mirror_wall_to_wall(self):
        for white in (True,False):
            sign = -1 if white else 1
            self.run_goal(None,(1.36*sign,-.6*sign,0 if white else math.pi),white)

    def test_short_arc_across_pi(self):
        turn = self.run_goal((-1.,-.6,math.radians(160)),(1.,-.6,math.radians(-160)))
        self.assertAlmostEqual(turn.delta,math.radians(40))

    def test_interrupt_during_turn(self):
        self.run_goal((-1.,-.6,0.),(1.,-.6,math.pi/2),insert=True)

    def test_rotating_wing(self):
        ref = Profile([(-.5,0.),(.5,0.)],0.)
        world = World([(.144,.215)])
        self.assertIsNone(world.sweep(*ref.points,0.))
        self.assertIsNone(world.sweep(*ref.points,math.pi))
        self.assertFalse(Turn(0.,math.pi,0.,1.).clear(world,ref,0.,ref.points[0],0.))

    def test_short_move_falls_back(self):
        d = mj.MjData(self.m)
        game = Match(self.m,d)
        d.qpos[:3] = (-1.,-.6,0.)
        self.assertTrue(game.go_to(-.9,-.6,math.pi/2))
        self.assertIsNone(game.motion.local)
        for _ in range(3000):
            game.step()
            if game.command[2]:
                self.assertEqual(game.command[:2],(0.,0.))
            if not game.motion.target:
                break
        self.assertEqual(game.motion.status,"arrived")
