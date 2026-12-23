"""指定 ID 的单趟评测。普通场景统计退门后的实际裁判结果，金球在首次判胜时结束。"""
import argparse

import mujoco as mj
import numpy as np

from arena import Match, model
from push import front_depth

CASES = ("single","four","rows","mixed","edge","occupied","dense","golden")


def scene(game, case):
    d = game.data
    xy = d.qpos[3:].reshape(32,7)[:,:2]
    # 固定样例将无关棋放在侧边，dense 保留实际开局中央密堆。
    if case!="dense":
        xy[:] = [(.1+.08*(i%8),.49+.08*(i//8)) for i in range(32)]
    ids = [0]
    if case=="four":
        ids = list(range(4))
        xy[:4] = [(0.,.068*(i-1.5)) for i in ids]
    elif case=="rows":
        ids = list(range(5))
        xy[:5] = [(0.,-.07),(0.,0.),(0.,.07),(-.061,-.035),(-.061,.035)]
    elif case=="mixed":
        ids = [0,1,16]
        xy[ids] = [(0.,-.07),(0.,.07),(0.,0.)]
    elif case=="edge":
        xy[0] = (-1.11,0.)
    elif case=="occupied":
        xy[0] = (-.50,-.13)
        xy[1:7] = [(-1.22-.08*i,.07+.08*j) for i in range(2) for j in range(3)]
    elif case=="dense":
        pass
    elif case in ("single","golden"):
        xy[0] = (0.,0.)
    else:
        raise ValueError(case)
    if game.white:
        xy[:] = -np.roll(xy,16,axis=0)
        ids = [(i+16)%32 for i in ids]
    mj.mj_forward(game.model,d)
    return ids


def run(m, seed, white, case):
    game = Match(m,mj.MjData(m),seed,white,case=="golden",contact=True)
    ids = scene(game,case)
    game.collect(ids)
    trip = game.trip
    d = game.data
    car = m.body("car").id
    while trip.active and d.time<45:
        game.step()
        if trip.phase=="retreat":
            vx,vy,w = game.drive.sent
            if vx>0 or vy or w:
                raise AssertionError(("退门指令异常",game.drive.sent))
        pairs = m.geom_bodyid[d.contact.geom]
        if np.any((pairs[:,0]==car)&(pairs[:,1]==0) | (pairs[:,1]==car)&(pairs[:,0]==0)):
            raise AssertionError(("车身触墙",case,seed,white))
    if trip.active:
        game.stop()
        raise AssertionError("单趟超时")
    if not game.ref.golden and trip.phase in ("success","partial","missed"):
        if front_depth(game.observe(),trip.lane.home)>=1.1:
            raise AssertionError("铲翼未退出")
    return game


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds",type=int,default=1)
    parser.add_argument("--cases",nargs="+",choices=CASES,default=CASES)
    args = parser.parse_args()
    m = model()
    total = passed = 0
    for case in args.cases:
        for seed in range(args.seeds):
            for white in (False,True):
                g = run(m,seed,white,case)
                t = g.trip
                total += 1
                passed += t.phase=="success"
                print(case,seed,g.team,f"targets={sorted(t.targets)}",t.phase,
                      f"{g.data.time:.2f}s",f"scored={sorted(t.delivered)}",
                      f"delta={t.delta:+d}",f"lost={sorted(t.lost)}",
                      f"slipped={len(t.slipped)}",t.reason,flush=True)
    print(f"summary {passed}/{total}",flush=True)
