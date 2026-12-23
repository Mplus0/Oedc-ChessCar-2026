"""固定空载场景，比对控制频率。所有时间均为仿真时间。"""
import argparse
import csv
import math
import sys

import mujoco as mj

from arena import Match, model
from config import CONTROL_HZ, PHYSICS_HZ
from motion import wrap


def run(m, hz, white, seed):
    game = Match(m, mj.MjData(m), seed, white, control_hz=hz)
    sign = 1 if white else -1
    for name, x, y, yaw in (
        ("exit", .85*sign, .55*sign, None),
        ("rotate", .85*sign, .55*sign, -sign*math.pi/2),
        ("translate", .65*sign, .52*sign, None),
    ):
        start = game.tick
        game.go_to(x, y, yaw)
        target = game.motion.target
        while game.motion.target is not None and game.data.time < 30:
            game.step()
        q = game.data.qpos
        status = game.motion.status
        yield (seed, hz, game.team, name, status,
               round((game.tick-start)*m.opt.timestep, 4),
               round(math.dist(q[:2], (x, y))*1000, 4),
               round(abs(math.degrees(wrap(q[2]-target[2]))), 4) if target else None)
        if status != "arrived":
            break


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    out = csv.writer(sys.stdout, lineterminator="\n")
    out.writerow(("seed", "hz", "team", "stage", "status", "seconds", "mm", "deg"))
    m = model()
    failed = False
    for rate in (PHYSICS_HZ, CONTROL_HZ):
        for white in (False, True):
            for row in run(m, rate, white, args.seed):
                out.writerow(row)
                failed |= row[4] != "arrived"
    sys.exit(int(failed))
