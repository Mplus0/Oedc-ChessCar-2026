"""P8 同盘对照，计分和实际接触仅在评测端读取。"""
import argparse
import math
from collections import defaultdict

import mujoco as mj
import numpy as np

from arena import Match, model
from geometry import rotate
from referee import valid_ids, inside_ids

CASES = ("dense","scatter","barrier","mixed","edge","gate","golden","capacity")


def setup(game, case):
    """先布红方视角，再交换两队棋位并中心镜像。"""
    m,d = game.model, game.data
    xy = d.qpos[3:].reshape(32,7)[:,:2]
    start, target = (.95,0.),(-.95,0.)
    if case == "scatter":
        rng = np.random.default_rng(game.seed)
        for i in range(32):
            for _ in range(1000):
                p = rng.uniform((-1.12,-.76),(1.12,.76))
                if math.dist(p,start)>.31 and (game.seed%2==0 or math.dist(p,target)>.31) and all(math.dist(p,q)>.075 for q in xy[:i]):
                    xy[i] = p
                    break
            else:
                raise RuntimeError("散棋布置失败")
    elif case == "barrier":
        xy[:12] = [(-.61,y) for y in np.linspace(-.93,.93,12)]
        start,target = (-.34,-.6),(-1.08,-.6)
    elif case == "mixed":
        start,target = (.9,-.6),(-.9,-.6)
        xy[[0,16]] = [(-.20,-.65),(-.20,-.55)]
    elif case in ("edge","golden"):
        start,target = (-.62,0.),(-1.15,0.)
        xy[0] = (-1.11,0.)
    elif case == "gate":
        start,target = (-.62,-.24),(-1.12,-.24)
        xy[:8] = [(-1.23-.09*i,-.02+.08*j) for i in range(2) for j in range(4)]
        xy[8] = (-1.03,-.21)
    elif case == "capacity":
        # 门内预置 23 枚，补推第 24 枚后直退，验证狭窄空间而非自动装满。
        start,target = (-.62,-.21),(-1.04,-.21)
        cells = [(-1.43+.08*i,-.21+.084*j) for i in range(4) for j in range(6)]
        xy[:23] = cells[:-6]+cells[-5:]
        xy[23] = (-1.05,-.21)
    elif case != "dense":
        raise ValueError(case)
    if game.white:
        xy[:] = -np.roll(xy,16,axis=0)
        start,target = tuple(-v for v in start),tuple(-v for v in target)
    yaw = 0. if game.white else math.pi
    d.qpos[:3] = (*start,yaw)
    game.drive.heading = yaw
    mj.mj_forward(m,d)
    return target


def trial(m, seed, white, case, contact):
    game = Match(m,mj.MjData(m),seed,white,case=="golden",contact=contact)
    d = game.data
    goal = setup(game,case)
    own = set(range(16,32) if white else range(16))
    initial = set(valid_ids(d)) & own
    before = d.qpos[3:].reshape(32,7)[:,:2].copy()
    car = m.body("car").id
    bodies = {m.body(f"piece{i}").id:i for i in range(32)}
    reached, seen, carried = False,set(),set()
    game.go_to(*goal)
    stalls = stops = 0
    rolling = False
    previous = ""
    while game.motion.target and d.time<20:
        game.step()
        if game.motion.status == "replanning" and previous!="replanning":
            stalls += game.motion.reason=="stalled"
        previous = game.motion.status
        for pair in m.geom_bodyid[d.contact.geom]:
            if pair[0]==car or pair[1]==car:
                other = pair[1] if pair[0]==car else pair[0]
                if other in bodies:
                    seen.add(bodies[other])
        if game.tick%game.stride==0:
            speed = math.hypot(*d.qvel[:2])
            if speed>.1:
                rolling = True
            elif rolling and speed<.02 and math.dist(d.qpos[:2],goal)>.03:
                stops += 1
                rolling = False
            for i in seen:
                p = d.qpos[3+7*i:5+7*i]
                x,y = rotate(p-d.qpos[:2],-d.qpos[2])
                if .09<x<.19 and abs(y)<.142 and math.dist(p,before[i])>.05:
                    carried.add(i)
    reached = game.motion.status=="arrived" or game.ref.result==game.team
    elapsed = d.time
    if case=="capacity" and reached:
        for _ in range(750):
            game.step(-.32)
        game.stop()
    game.stop()
    for _ in range(150):
        game.step()
    xy = d.qpos[3:].reshape(32,7)[:,:2]
    valid = set(valid_ids(d))
    obs = game.observe()
    lost = sum(obs.pieces[i].value for i in initial-valid)
    return dict(ok=int(reached),seconds=elapsed if reached else 0.,stops=stops,stalls=stalls,
                touched=len(seen),carried=len(carried),lost=lost,
                moved=int((np.linalg.norm(xy-before,axis=1)>.02).sum()),
                scored=len((valid & own)-initial),
                inside=len(inside_ids(d,white=white)))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds",type=int,default=1)
    parser.add_argument("--cases",nargs="+",choices=CASES,default=CASES)
    args = parser.parse_args()
    m = model()
    for case in args.cases:
        for contact in (False,True):
            total = defaultdict(float)
            for seed in range(args.seeds):
                for white in (False,True):
                    for k,v in trial(m,seed,white,case,contact).items():
                        total[k]+=v
            ok = int(total.pop("ok"))
            seconds = total.pop("seconds")
            print(case,"P8" if contact else "strict",f"{ok}/{args.seeds*2}",
                  f"mean={seconds/ok:.2f}s" if ok else "mean=--",
                  *(f"{k}={int(v)}" for k,v in total.items()),flush=True)
