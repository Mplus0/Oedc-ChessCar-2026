"""板端等效响应与主机指令整形回归。"""
import math
import unittest

import mujoco as mj

import config as cfg
from arena import Match, model
from dcar import Drive, limit, ramp, wheel_load
from motion import STOP, wrap


def disturbance(m, white=False):
    game = Match(m, mj.MjData(m), white=white)
    d = game.data
    # 远离围墙，在空场直行中施加 0.12 N·m、持续 0.2 s 的偏航力矩。
    d.qpos[:2] = (.9, .6) if white else (-.9, -.6)
    initial = d.qpos[2]
    peak = 0.
    for i in range(600):
        d.xfrc_applied[m.body("car").id, 5] = .12 if 100 <= i < 200 else 0.
        game.step(.35)
        error = abs(math.degrees(wrap(initial-d.qpos[2])))
        peak = max(peak, error)
        if game.drive.sent[2] != 0:
            raise AssertionError("外环介入了锁头")
    return peak, error


def coast(m, cut):
    game = Match(m, mj.MjData(m))
    for _ in range(400):
        game.step(.55)
    start = game.data.qpos[0]
    if cut:
        game.stop()
    for _ in range(500):
        game.step()
    return game.data.qpos[0] - start


class DriveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def test_limits(self):
        vx, vy, _ = limit(1., 1., 0.)
        self.assertAlmostEqual(vx, vy)
        self.assertAlmostEqual(vx + vy, cfg.DRIVE_BUDGET)
        last = STOP
        for request in [(1., 1., 3.), (-1., -.5, 1.), (0., .8, -2.), STOP]:
            for _ in range(100):
                v = ramp(last, request, .02)
                self.assertLessEqual(wheel_load(*v), cfg.DRIVE_BUDGET + 1e-9)
                self.assertLessEqual(math.dist(v[:2], last[:2]), cfg.BRAKE*.02 + 1e-9)
                self.assertLessEqual(abs(v[2]-last[2]), cfg.TURN_BRAKE*.02 + 1e-9)
                last = v
            self.assertEqual(last, limit(*request))

    def test_asymmetric_reverse(self):
        self.assertAlmostEqual(ramp(STOP, (.5, 0, 0), .02)[0], .026)
        self.assertAlmostEqual(ramp((.5, 0, 0), STOP, .02)[0], .464)
        self.assertEqual(ramp((.01, 0, .02), (-.5, 0, -1), .02), STOP)

    def test_heading_disturbance(self):
        for white in (False, True):
            peak, final = disturbance(self.m, white)
            self.assertGreater(peak, .3)
            self.assertLess(final, .01)

    def test_turn_and_relock(self):
        drive = Drive(0.)
        drive.update((0, 0, 1), .02, 0.)
        self.assertIsNone(drive.heading)
        drive.update(STOP, .02, math.pi-.01)
        self.assertAlmostEqual(drive.servo(-math.pi+.01)[2], -.02*cfg.HOLD_GAIN)
        drive.cut()
        self.assertEqual(drive.servo(1.), STOP)

    def test_manual_stop(self):
        game = Match(self.m, mj.MjData(self.m))
        for _ in range(101):
            game.step(.55)
        held = game.drive.sent
        game.step()
        self.assertEqual(game.drive.sent, held)
        game.stop()
        self.assertEqual(game.drive.sent, STOP)
        self.assertGreater(game.data.qvel[0], 0.)
        self.assertLess(coast(self.m, True), coast(self.m, False))

    def test_mid_period_preemption(self):
        g = Match(self.m, mj.MjData(self.m))
        g.step(.35)
        g.pause(True)
        self.assertEqual(g.drive.sent, STOP)
        g.reset(42, golden=True)
        g.step(.35)
        g.data.qpos[3:6] = [-1.3, 0., .0085]
        g.step(.35)
        self.assertEqual(g.drive.sent, STOP)
        g.reset(42)
        g.step(.35)
        with self.assertRaises(ValueError):
            g.step(math.nan)
        self.assertEqual(g.drive.sent, STOP)
