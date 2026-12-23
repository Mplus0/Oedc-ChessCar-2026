import unittest
from unittest.mock import patch

import mujoco as mj

from arena import Match, model
from motion import STOP


class TimingTests(unittest.TestCase):
    def setUp(self):
        self.m = model()
        self.g = Match(self.m, mj.MjData(self.m))

    def test_sample_hold(self):
        g = self.g
        self.assertEqual(g.stride, 10)
        g.go_to(-1.3, -.8)
        with patch.object(g.motion, "command", wraps=g.motion.command) as command:
            g.step()
            first = g.command
            for _ in range(9):
                g.step()
                self.assertEqual(g.command, first)
            self.assertEqual(command.call_count, 1)
            self.assertAlmostEqual(g.data.time, .02)
            g.step()
            self.assertEqual(command.call_count, 2)
            self.assertNotEqual(g.command, first)

    def test_manual_and_stop(self):
        g = self.g
        g.step(.25)
        g.step(.4)
        self.assertEqual(g.command[0], .25)
        g.step()
        self.assertEqual(g.command, STOP)
        g.reset(42)
        g.go_to(-.8, -.55)
        g.step()
        self.assertNotEqual(g.command, STOP)
        g.stop()
        g.step()
        self.assertEqual(g.command, STOP)

    def test_pause_reset(self):
        g = self.g
        g.step(.2)
        g.pause()
        g.step(.2)
        self.assertEqual(g.tick, 1)
        self.assertEqual(g.command, STOP)
        g.resume()
        g.step()
        self.assertEqual(g.command, STOP)
        g.reset(42)
        self.assertEqual(g.tick, 0)
        g.step(.1)
        self.assertEqual(g.command[0], .1)

    def test_goal_between_control_ticks(self):
        g = self.g
        g.reset(42, golden=True)
        g.step(.2)
        g.data.qpos[3:6] = [-1.3, 0, .0085]
        g.step(.2)
        self.assertEqual(g.ref.result, "red")
        self.assertEqual(g.tick, 2)
        self.assertEqual(g.command, STOP)

    def test_invalid_frequency(self):
        for hz in (0, -1, 60, 1000):
            with self.assertRaises(ValueError):
                Match(self.m, mj.MjData(self.m), control_hz=hz)
