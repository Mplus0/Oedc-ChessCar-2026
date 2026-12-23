import unittest
import arena as a
import numpy as np


class ArenaTest(unittest.TestCase):
    def test_layout(self):
        for seed in range(50):
            points = a.layout(seed)
            self.assertEqual(points.shape, (32, 2))
            self.assertTrue((abs(points) + .0335 < .3).all())
            distances = np.linalg.norm(points[:, None] - points, axis=2)
            self.assertGreater(np.min(distances + np.eye(32)), .067)

    def test_push(self):
        m = a.model()
        d = a.mj.MjData(m)
        for white in (False, True):
            a.reset(m, d, 42, white)
            initial = d.qpos.copy()
            direction = -1 if white else 1
            d.qpos[3:5] = d.qpos[0]+direction*.25, d.qpos[1]
            x = d.qpos[3]
            for _ in range(600):
                a.step(m, d, .3, 0, 0)
            self.assertGreater((d.qpos[3]-x)*direction, .15)
            self.assertTrue(np.isfinite(d.qpos).all())
            self.assertTrue((d.qpos[5::7] > .007).all())
            a.reset(m, d, 42, white)
            np.testing.assert_array_equal(initial, d.qpos)


if __name__ == "__main__":
    unittest.main()
