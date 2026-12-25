"""Phase 1 regression tests for R92 tactics: isolation, deep push, compaction, and guardrails."""
from dataclasses import replace
import math
import unittest

import mujoco as mj
import numpy as np

from arena import Match, model, new_policy
from perception import Observation, Piece
from referee import valid_ids


def _wall_hit(m, d):
    car = m.body("car").id
    body = m.geom_bodyid
    iswall = (body == 0) & (m.geom_pos[:, 2] > .1)
    pairs = d.contact.geom
    if not len(pairs):
        return False
    a, b = pairs.T
    return bool(np.any(((body[a] == car) & iswall[b]) | ((body[b] == car) & iswall[a])))


class TacticsPhase1Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def test_planar_height_isolation(self):
        # Changing true piece height z must produce identical control commands and routes.
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, golden=False)
        obs = g.observe()
        a, b = new_policy(False), new_policy(False)
        for k in range(25):
            f1 = replace(obs, time=k * .02)
            f2 = Observation(
                f1.time, f1.team, f1.x, f1.y, f1.yaw,
                tuple(replace(p, z=.0255) for p in f1.pieces),
            )
            self.assertEqual(a.update(f1, 120. - k * .02), b.update(f2, 120. - k * .02))
            self.assertEqual(a.route, b.route)
            self.assertEqual(a.phase, b.phase)

    def test_golden_value_blindness(self):
        # Swapping values/kinds among same-team pieces in golden mode must not change decisions.
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, golden=True)
        obs = g.observe()
        red_hi = next(p for p in obs.pieces if p.team == "red" and p.value == 10)
        red_lo = next(p for p in obs.pieces if p.team == "red" and p.value == 1)
        swapped = tuple(
            replace(p, kind=red_lo.kind, value=red_lo.value) if p.id == red_hi.id else
            replace(p, kind=red_hi.kind, value=red_hi.value) if p.id == red_lo.id else p
            for p in obs.pieces
        )
        a, b = new_policy(True), new_policy(True)
        for k in range(25):
            f1 = replace(obs, time=k * .02)
            f2 = Observation(f1.time, f1.team, f1.x, f1.y, f1.yaw, swapped)
            self.assertEqual(a.update(f1, 60. - k * .02), b.update(f2, 60. - k * .02))
            self.assertEqual(a.route, b.route)

    def test_deep_push_to_back_wall(self):
        # Single piece pushed into empty goal in regular play should anchor deep (>= 1.36 m) with 0 wall hits.
        for white in (False, True):
            g = Match(self.m, mj.MjData(self.m), seed=42, white=white, golden=False)
            home = 1 if white else -1
            xy = g.data.qpos[3:].reshape(32, 7)[:, :2]
            # Place unrelated pieces along the far enemy wall corner so only the target piece is open.
            obs0 = g.observe()
            tid = next(p.id for p in obs0.pieces if p.team == g.team and p.value == 10)
            for i in range(32):
                xy[i] = (-home * (1.44 - .07 * (i % 2)), -.94 + .075 * (i // 2))
            xy[tid] = (0., 0.)
            mj.mj_forward(self.m, g.data)
            # Run until target piece is scored and car completes retreat back to search.
            scored_trip_done = False
            while g.data.time < 22.:
                g.step()
                self.assertFalse(_wall_hit(self.m, g.data), f"wall contact white={white}")
                if g.race.guarded:
                    self.assertEqual(g.command[2], 0., "must not turn while guarded inside goal")
                if tid in valid_ids(g.data) and g.race.phase == "search" and g.race.count >= 1:
                    scored_trip_done = True
                    break
            self.assertTrue(scored_trip_done, f"single piece did not complete trip white={white}")
            depth = home * float(g.data.qpos[3 + tid * 7])
            self.assertGreaterEqual(depth, 1.36, f"white={white} depth={depth:.3f}m expected >= 1.36m")

    def test_forward_compaction_in_goal(self):
        # Shallow pieces already in goal (1.18 m) should be compacted deeper when pushing a new piece in.
        g = Match(self.m, mj.MjData(self.m), seed=42, white=False, golden=False)
        obs0 = g.observe()
        tid = next(p.id for p in obs0.pieces if p.team == "red" and p.value == 10)
        other_red = [p.id for p in obs0.pieces if p.team == "red" and p.id != tid]
        mouth_ids = other_red[:3]
        xy = g.data.qpos[3:].reshape(32, 7)[:, :2]
        for i in range(32):
            xy[i] = (1.44 - .07 * (i % 2), -.94 + .075 * (i // 2))
        xy[mouth_ids[0]] = (-1.18, -.16)
        xy[mouth_ids[1]] = (-1.18, .0)
        xy[mouth_ids[2]] = (-1.18, .16)
        xy[tid] = (-.30, .0)
        mj.mj_forward(self.m, g.data)
        before = {i for i in valid_ids(g.data) if i < 16}
        self.assertEqual(before, set(mouth_ids))
        done = False
        while g.data.time < 22.:
            g.step()
            self.assertFalse(_wall_hit(self.m, g.data))
            if tid in valid_ids(g.data) and g.race.phase == "search" and g.race.count >= 1:
                done = True
                break
        self.assertTrue(done)
        after = {i for i in valid_ids(g.data) if i < 16}
        self.assertTrue(({tid} | set(mouth_ids)) <= after, f"lost scored piece: after={after}")
        poses = g.data.qpos[3:].reshape(32, 7)
        avg_depth = sum(-float(poses[i, 0]) for i in mouth_ids) / 3
        self.assertGreater(avg_depth, 1.24, f"shallow goal pieces were not compacted: avg={avg_depth:.3f}m")

    def test_solo_and_golden_smoke(self):
        # End-to-end smoke check: golden wins quickly with 0 wall hits; regular scores >= 40 with 0 wall hits.
        g_gold = Match(self.m, mj.MjData(self.m), seed=704928855, white=False, golden=True)
        while not g_gold.ref.result:
            g_gold.step()
            self.assertFalse(_wall_hit(self.m, g_gold.data))
        self.assertEqual(g_gold.ref.result, "red")
        self.assertLess(g_gold.data.time, 12.)

        g_reg = Match(self.m, mj.MjData(self.m), seed=704928855, white=False, golden=False)
        while not g_reg.ref.result:
            g_reg.step()
            self.assertFalse(_wall_hit(self.m, g_reg.data))
            if g_reg.race.guarded:
                self.assertEqual(g_reg.command[2], 0.)
        self.assertGreaterEqual(g_reg.ref.score.red, 40)


if __name__ == "__main__":
    unittest.main()
