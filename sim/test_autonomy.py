"""P10.6～P10.8 专项回归：五种收集动作、自主选棋（含金球分值盲测）与整场自主循环。"""
from dataclasses import replace
import unittest

import mujoco as mj
import numpy as np

from arena import Match, model
from benchmark_modes import run_one
from decision import select
from motion import STOP
from perception import Observation


class AutonomyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def test_five_modes_physics(self):
        # 逐项验证五种收集动作（含红白镜像、零触墙、零非法退门）
        checks = (
            ("offset", "rear"),
            ("offset", "oblique"),
            ("offset", "strafe"),
            ("scatter", "oblique"),
            ("doorfront", "wing"),
            ("enroute", "pickup"),
        )
        for scenario, mode in checks:
            for white in (False, True):
                r = run_one(self.m, 0, white, scenario, mode)
                self.assertTrue(r["ok"], f"{scenario}/{mode}/white={white}: {r}")
                self.assertFalse(r["wall"])
                self.assertFalse(r["bad_retreat"])
                self.assertEqual(r["lost"], 0)
                if mode == "pickup":
                    self.assertGreaterEqual(r["scored"], 2)
                    self.assertGreater(r["picked"], 0)

    def test_decision_regular_and_golden_value_blindness(self):
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, contact=True)
        obs = g.observe()
        # 常规赛能选出可达目标
        ch = select(obs, golden=False, remaining=120., contact=True)
        self.assertIsNotNone(ch)
        self.assertTrue(ch.targets)
        # 冷却期内不再重复选中同一失败目标
        ch_cool = select(obs, golden=False, remaining=120., contact=True,
                         failed={ch.targets: obs.time + 20.})
        if ch_cool is not None:
            self.assertNotEqual(ch_cool.targets, ch.targets)

        # 金球分值盲测：交换两枚同色异分棋的棋种与分值，确定性决策结果必须完全一致
        g_choice1 = select(obs, golden=True, remaining=60., contact=True)
        self.assertIsNotNone(g_choice1)
        red_high = next(p for p in obs.pieces if p.team == "red" and p.value == 10)
        red_low = next(p for p in obs.pieces if p.team == "red" and p.value == 1)
        swapped = tuple(
            replace(p, kind=red_low.kind, value=red_low.value) if p.id == red_high.id else
            replace(p, kind=red_high.kind, value=red_high.value) if p.id == red_low.id else p
            for p in obs.pieces
        )
        obs2 = Observation(obs.time, obs.team, obs.x, obs.y, obs.yaw, swapped)
        g_choice2 = select(obs2, golden=True, remaining=60., contact=True)
        self.assertEqual(g_choice1, g_choice2)

    def test_agent_full_golden_and_regular_match(self):
        car = self.m.body("car").id
        # 1. 红白金球自主夺胜，零触墙
        for white in (False, True):
            g = Match(self.m, mj.MjData(self.m), seed=42, white=white, golden=True, contact=True, auto=True)
            while not g.ref.result:
                g.step()
                pairs = self.m.geom_bodyid[g.data.contact.geom]
                self.assertFalse(np.any(((pairs[:, 0] == car) & (pairs[:, 1] == 0))
                                        | ((pairs[:, 1] == car) & (pairs[:, 0] == 0))))
            self.assertEqual(g.ref.result, g.team)
            self.assertLess(g.data.time, 20.)

        # 2. 120 s 常规赛自主闭环：零触墙、零非法退门、有效分显著为正
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, contact=True, auto=True)
        while not g.ref.result:
            g.step()
            t = g.trip
            if t and t.active and t.phase == "retreat":
                vx, vy, w = g.drive.sent
                if t.lane.mode == "wing":
                    self.assertEqual(vx, 0.)
                    self.assertEqual(w, 0.)
                    self.assertLessEqual(vy * t.lane.push_side, 0.)
                else:
                    self.assertLessEqual(vx, 0.)
                    self.assertEqual(vy, 0.)
                    self.assertEqual(w, 0.)
            pairs = self.m.geom_bodyid[g.data.contact.geom]
            self.assertFalse(np.any(((pairs[:, 0] == car) & (pairs[:, 1] == 0))
                                    | ((pairs[:, 1] == car) & (pairs[:, 0] == 0))))
        self.assertEqual(g.ref.result, "red")
        self.assertGreaterEqual(g.ref.score.red, 25)
        self.assertGreaterEqual(len(g.agent.trips), 2)

    def test_agent_pause_reposition_and_manual_takeover(self):
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, contact=True, auto=True)
        for _ in range(400):
            g.step()
        self.assertTrue(g.trip and g.trip.active)
        # 暂停复位并恢复后能继续自主开跑
        g.pause(reposition=True)
        self.assertFalse(g.trip.active)
        self.assertEqual(g.drive.sent, STOP)
        g.resume()
        for _ in range(100):
            g.step()
        self.assertTrue(g.trip and g.trip.active)
        # 人工接管应自动关闭 auto 并取消任务
        for _ in range(20):
            g.step(.25, 0., 0.)
        self.assertFalse(g.auto)
        self.assertFalse(g.trip.active)


if __name__ == "__main__":
    unittest.main()
