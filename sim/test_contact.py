"""P8 分级代价、许可范围、实际接触和计分回归。"""
from dataclasses import replace
import math
import unittest

import mujoco as mj

from arena import Match, model
from benchmark_contact import setup, trial
from contact import Board, gate, speed_limit
from motion import Motion, STOP
from perception import Observation, Piece


def board(*pieces, white=False, golden=False, targets=()):
    obs = Observation(0., "white" if white else "red", 0.,0.,0.,pieces)
    return Board(obs,golden,targets)


RED = Piece(4,"red","车",5,0.,0.,.0085)
WHITE = Piece(23,"white","将",10,0.,0.,.0085)


class Costs(unittest.TestCase):
    def test_gate(self):
        for sign,team in [(-1,"red"),(1,"white")]:
            p = replace(RED,team=team,x=1.2*sign)
            self.assertEqual(gate(p,team),"inside")
            self.assertEqual(gate(replace(p,x=1.1335*sign),team),"edge")
            self.assertNotEqual(gate(replace(p,z=.0255),team),"inside")
            self.assertEqual(board(p,white=sign>0).protected,{4})
            self.assertFalse(board(p,white=sign<0).protected)

    def test_direction_and_value(self):
        for p in (RED,WHITE):
            b = board(p)
            good = b.touch(p.id,(.5,0.),(-.5,0.),math.pi,math.pi)
            bad = b.touch(p.id,(-.5,0.),(.5,0.),0.,0.)
            self.assertEqual(good.part,"front")
            self.assertLess(good.cost-good.reward,bad.cost-bad.reward)
        low = replace(WHITE,value=1)
        for golden in (True,False):
            rewards = [board(p,golden=golden).touch(p.id,(.5,0.),(-.5,0.),math.pi,math.pi).reward
                       for p in (WHITE,low)]
            self.assertEqual(rewards[0]==rewards[1],golden)
        self.assertEqual(board(WHITE,targets=[23]).touch(23,(-.5,0.),(.5,0.),0.,0.).cost,0.)

    def test_permission_and_unexpected_obstacle(self):
        m = Motion()
        pose = (-.9,0.,0.)
        other = replace(WHITE,y=.65)
        self.assertTrue(m.start(pose,0.,.9,0.,world=board(RED,other)))
        self.assertEqual(m.allowed,{RED.id})
        moved = replace(RED,x=.05)
        m.command((-.1,0.,0.),STOP,.02,world=board(moved,other))
        self.assertEqual(m.status,"moving")
        result = m.command((-.1,0.,0.),STOP,.04,world=board(moved,replace(other,x=.6,y=0.)))
        self.assertEqual(result,STOP)
        self.assertEqual(m.status,"replanning")
        self.assertFalse(m.allowed)

    def test_protection_and_pinch(self):
        p = replace(RED,x=-1.23)
        b = board(p)
        self.assertGreater(b.touch(p.id,(-.8,0.),(-1.2,0.),math.pi,math.pi).cost,25.)
        self.assertEqual(b.danger(board(replace(p,x=-1.18)),{4},(-1.,0.,0.),(-1.2,0.)),
                         "score at risk")
        edge = board(replace(WHITE,x=-1.46))
        self.assertEqual(edge.danger(edge,{23},(-1.25,0.,0.),(-1.29,0.)),"wall pinch")
        m = Motion()
        self.assertFalse(m.start(STOP,0.,1.48,0.,world=b))

    def test_released_and_speed(self):
        b = board(RED,WHITE)
        self.assertEqual(b.released(board(replace(RED,x=.6),WHITE),{4},STOP),{4})
        self.assertLess(speed_limit(b,{4,23},STOP),speed_limit(b,{4},STOP))
        self.assertLess(speed_limit(b,{4},STOP),speed_limit(b,{4},(-1.,0.,0.)))


class ContactPhysics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def test_barrier(self):
        self.assertFalse(trial(self.m,0,False,"barrier",False)["ok"])
        for white in (False,True):
            result = trial(self.m,0,white,"barrier",True)
            self.assertTrue(result["ok"])
            self.assertGreaterEqual(result["carried"],1)
            self.assertEqual(result["stops"],0)

    def test_loaded_finish(self):
        for white in (False,True):
            self.assertTrue(trial(self.m,6,white,"scatter",True)["ok"])

    def test_mixed_and_protected(self):
        result = trial(self.m,0,False,"mixed",True)
        self.assertEqual(result["carried"],2)
        for white in (False,True):
            result = trial(self.m,0,white,"gate",True)
            self.assertEqual(result["lost"],0)
            self.assertEqual(result["scored"],1)

    def test_golden_and_capacity(self):
        for white in (False,True):
            self.assertTrue(trial(self.m,0,white,"golden",True)["ok"])
            result = trial(self.m,0,white,"capacity",True)
            self.assertTrue(result["ok"])
            self.assertEqual(result["lost"],0)
            self.assertEqual(result["inside"],24)

    def test_joint_and_cancel(self):
        d = mj.MjData(self.m)
        game = Match(self.m,d,contact=True)
        setup(game,"mixed")
        d.qpos[3:5] = (0.,-.6)
        d.qpos[3+16*7:5+16*7] = (.8,.65)
        self.assertTrue(game.go_to(-1.,-.6,2.4))
        self.assertTrue(game.motion.local.turn)
        self.assertEqual(game.motion.allowed,{0})
        for _ in range(5000):
            game.step()
            if not game.motion.target:
                break
        self.assertEqual(game.motion.status,"arrived")
        self.assertEqual(game.motion.replans,0)
        self.assertLess(d.qpos[3],-.25)
        game.reset(0)
        game.go_to(*setup(game,"mixed"))
        self.assertTrue(game.motion.allowed)
        game.pause(True)
        self.assertFalse(game.motion.allowed)
        self.assertEqual(game.drive.sent,STOP)
