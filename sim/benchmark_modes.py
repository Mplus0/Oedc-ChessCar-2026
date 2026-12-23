"""P10.6 五种收集与推运方式同盘对照（对应 docs/06 §3.3 对照场景）。"""
import argparse
import math

import mujoco as mj
import numpy as np

from arena import Match, model
from push import front_depth

SCENARIOS = {
    "dense": ("rear", "oblique"),
    "offset": ("rear", "oblique", "strafe"),
    "scatter": ("rear", "oblique", "strafe"),
    "doorfront": ("wing", "rear", "strafe"),
    "enroute": ("rear", "pickup"),
}


def setup_scenario(game, name):
    d = game.data
    xy = d.qpos[3:].reshape(32, 7)[:, :2]
    if name != "dense":
        xy[:] = [(.1 + .08 * (i % 8), .52 + .08 * (i // 8)) for i in range(32)]
    ids = [0]
    if name == "dense":
        pass
    elif name == "offset":
        # 车已退至门前朝向己门，目标在斜后偏置位，对比绕背、斜切与锁头横移对准。
        d.qpos[:3] = (-.78, -.15, math.pi)
        xy[0] = (-.22, .12)
    elif name == "scatter":
        ids = [0, 1]
        xy[0] = (.0, -.05)
        xy[1] = (-.08, .05)
    elif name == "doorfront":
        # 门前压线/近门棋 + 门内另一通道已有 3 枚得分棋。
        d.qpos[:3] = (-.70, -.55, math.pi / 2)
        xy[0] = (-1.02, -.12)
        xy[1:4] = [(-1.26, .10), (-1.34, .10), (-1.26, .20)]
    elif name == "enroute":
        # 目标 0 在中央偏下，沿途在直推铲宽外侧放己方棋 1、2 检验顺路补兜额外收益。
        xy[0] = (.15, -.04)
        xy[1] = (-.40, .125)
        xy[2] = (-.72, .125)
    else:
        raise ValueError(name)
    if game.white:
        xy[:] = -np.roll(xy, 16, axis=0)
        ids = [(i + 16) % 32 for i in ids]
        if name in ("offset", "doorfront"):
            d.qpos[0] = -d.qpos[0]
            d.qpos[1] = -d.qpos[1]
            d.qpos[2] = math.atan2(math.sin(d.qpos[2] + math.pi), math.cos(d.qpos[2] + math.pi))
    mj.mj_forward(game.model, d)
    return ids


def run_one(m, seed, white, name, mode):
    g = Match(m, mj.MjData(m), seed=seed, white=white, contact=True)
    ids = setup_scenario(g, name)
    g.collect(ids, mode=mode)
    t = g.trip
    d = g.data
    car = m.body("car").id
    wall_hit = False
    bad_retreat = False
    while t.active and d.time < 45.:
        g.step()
        if t.phase == "retreat":
            vx, vy, w = g.drive.sent
            if t.lane.mode == "wing":
                if vx != 0. or w != 0. or vy * t.lane.push_side > 0.:
                    bad_retreat = True
            else:
                if vx > 0. or vy != 0. or w != 0.:
                    bad_retreat = True
        pairs = m.geom_bodyid[d.contact.geom]
        if np.any(((pairs[:, 0] == car) & (pairs[:, 1] == 0))
                  | ((pairs[:, 1] == car) & (pairs[:, 0] == 0))):
            wall_hit = True
    exited = True
    if t.lane and t.phase in ("success", "partial", "missed"):
        exited = front_depth(g.observe(), t.lane.home) < 1.1
    return {
        "ok": t.phase == "success" and not wall_hit and not bad_retreat and exited,
        "phase": t.phase,
        "time": d.time,
        "delta": t.delta,
        "scored": len(t.scored),
        "lost": len(t.lost),
        "slipped": len(t.slipped),
        "picked": len(t.picked_up),
        "wall": wall_hit,
        "bad_retreat": bad_retreat,
        "reason": t.reason,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=2)
    parser.add_argument("--scenarios", nargs="+", choices=tuple(SCENARIOS), default=tuple(SCENARIOS))
    args = parser.parse_args()
    m = model()
    print(f"{'scenario':10s} {'mode':8s} {'ok':5s} {'mean_t':7s} {'mean_d':7s} {'scored':7s} {'lost':5s} {'slip':5s} {'wall':5s}")
    for name in args.scenarios:
        for mode in SCENARIOS[name]:
            rows = [run_one(m, seed, white, name, mode)
                    for seed in range(args.seeds) for white in (False, True)]
            oks = [r for r in rows if r["ok"]]
            mean_t = sum(r["time"] for r in oks) / len(oks) if oks else 0.
            mean_d = sum(r["delta"] for r in rows) / len(rows)
            tot_scored = sum(r["scored"] for r in rows)
            tot_lost = sum(r["lost"] for r in rows)
            tot_slip = sum(r["slipped"] for r in rows)
            tot_wall = sum(r["wall"] for r in rows)
            print(f"{name:10s} {mode:8s} {len(oks):2d}/{len(rows):<2d} {mean_t:6.2f}s {mean_d:+6.1f}  "
                  f"{tot_scored:5d}   {tot_lost:4d}  {tot_slip:4d}  {tot_wall:4d}", flush=True)
            for idx, r in enumerate(rows):
                if not r["ok"]:
                    print(f"   FAIL run#{idx}: {r}", flush=True)


if __name__ == "__main__":
    main()
