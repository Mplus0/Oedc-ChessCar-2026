import unittest
import numpy as np
import mujoco as mj
from arena import Match, model
from referee import valid_ids


class MatchTests(unittest.TestCase):
    def setUp(self):
        m = model()
        self.game = Match(m, mj.MjData(m))
        self.d = self.game.data
        self.p = self.d.qpos[3:].reshape(32, 7)

    def test_snapshot(self):
        obs = self.game.observe()
        self.assertEqual(len(obs.pieces), 32)
        for team in ('red', 'white'):
            side = [p for p in obs.pieces if p.team == team]
            self.assertEqual(len(side), 16)
            self.assertEqual(sum(p.value for p in side), 45)
        self.game.step(.3)
        self.assertNotEqual(obs.x, self.game.observe().x)
        self.game.reset(42)
        self.assertEqual(obs, self.game.observe())
        self.game.reset(43)
        self.assertNotEqual(obs.pieces, self.game.observe().pieces)

    def test_boundaries_and_stack(self):
        self.p[:6,:3] = [[-1.1335,0,.0085],[-1.2,.2665,.0085],
                         [-1.4,-.2665,.0085],[-1.4665,0,.0085],
                         [-1.3,0,.0085],[-1.3,0,.0255]]
        self.p[16,:3] = [-1.25,-.15,.0085]
        self.p[17,:3] = [1.2,.26,.0085]
        self.assertEqual(valid_ids(self.d), (4,17))
        self.p[0,0] -= .0001
        self.assertEqual(valid_ids(self.d), (0,4,17))

    def test_multi_and_loss(self):
        self.p[:4,:3] = [[-1.2,.04,.0085],[-1.2,-.04,.0085],
                         [-1.28,0,.0085],[-1.36,0,.0085]]
        self.game.step()
        self.assertEqual(self.game.ref.score.red, sum(p.value for p in self.game.observe().pieces[:4]))
        self.p[:4,0] += .5
        self.game.step()
        self.assertEqual(self.game.ref.score.red, 0)

    def test_pause_and_timeout(self):
        self.game.step(.3)
        self.game.pause(True)
        before = self.game.observe()
        self.game.step(1)
        self.assertEqual(before,self.game.observe())
        self.game.resume()
        self.d.time = 119.998
        self.game.step()
        self.assertTrue(self.game.ref.settling)
        for _ in range(1600):
            self.game.step(1)
        self.assertEqual(self.game.ref.result,'golden_required')
        self.assertLess(self.d.time,121)

    def test_golden(self):
        for ids, result in [([0],'red'),([16],'white'),([0,16],'weigh'),([], 'weigh')]:
            self.game.reset(45, True)
            for i in ids:
                self.p[i,:3] = [1.3 if i else -1.3,0,.0085]
            if not ids:
                self.d.time = 59.998
            self.game.step()
            self.assertEqual(self.game.ref.result, result)
            t = self.d.time
            self.game.step(.2)
            self.assertEqual(self.d.time,t)

    def test_weight_and_white(self):
        from referee import resolve_weight
        self.assertEqual(resolve_weight(1800, 1820), 'red')
        self.assertEqual(resolve_weight(1800, 1800), 'golden_required')
        game = Match(self.game.model, self.d, white=True)
        self.assertEqual(game.observe().team, 'white')
        self.assertGreater(game.observe().x, 0)
        self.p[16, :3] = [1.3, 0, .0085]
        self.d.time = 119.998
        for _ in range(200):
            game.step()
        self.assertEqual(game.ref.result, 'white')
