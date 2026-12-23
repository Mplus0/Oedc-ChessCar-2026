"""从两侧发车，穿越中央棋区。逐物理步检查车身接触，不用规划器自证。"""
import argparse
import math
import time

import mujoco as mj
import numpy as np

from arena import Match, model
from geometry import wrap


def traverse(m, seed, white, joint=False):
    d = mj.MjData(m)
    game = Match(m, d, seed, white)
    goal = (-.9, -.35) if white else (.9, .35)
    yaw = d.qpos[2] + (math.pi/2, math.pi, -math.pi/2)[seed%3] if joint else None
    before = time.perf_counter()
    game.go_to(*goal, yaw)
    ms = (time.perf_counter()-before)*1000
    car = m.body("car").id
    route = game.motion.route
    minimum = math.inf
    simultaneous = False
    while game.motion.target and d.time < 20:
        game.step()
        if joint and abs(d.qvel[2]) > .1 and math.hypot(*d.qvel[:2]) > .1:
            simultaneous = True
        # 去掉起步及最终刹停区间，检测途中是否失速。
        if abs(d.qpos[0]) < .60:
            minimum = min(minimum, math.hypot(*d.qvel[:2]))
        if np.any(m.geom_bodyid[d.contact.geom] == car):
            raise AssertionError((seed, white, "contact", d.time, route.path))
    error = math.dist(d.qpos[:2], goal)*1000
    if game.motion.status != "arrived" or error > 5:
        raise AssertionError((seed, white, game.motion.status, error))
    row = ms, error, d.time, len(route.path)-2, minimum
    if joint:
        degrees = abs(math.degrees(wrap(d.qpos[2]-yaw)))
        if degrees > .5 or error > 2:
            raise AssertionError((seed,white,error,degrees))
        return (*row, degrees, simultaneous, game.motion.replans)
    return row


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--joint", action="store_true", help="按种子循环指定相对航向 +90°、180°、−90°")
    args = parser.parse_args()
    m = model()
    rows = [traverse(m, seed, white, args.joint) for seed in range(args.seeds) for white in (False, True)]
    ms, mm, seconds, bends, minimum = np.array(rows).T[:5]
    if args.joint:
        degrees, simultaneous, replans = np.array(rows).T[5:]
        print(f"joint={int(sum(simultaneous))}/{len(rows)}, max yaw error={degrees.max():.3f} deg, "
              f"replans={int(sum(replans))}")
    print(f"{len(rows)} arrived, contacts=0, detours={sum(bends>0)}, max error={mm.max():.3f} mm, "
          f"min mid-speed={minimum.min():.3f} m/s, mean time={seconds.mean():.3f} s, planning p50/p95/max ms={np.percentile(ms,[50,95,100])}")
