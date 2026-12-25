"""Record a real full single/dual simulation with match metrics and optional rendering."""
import argparse
import hashlib
import itertools
import json
import math
import time
from pathlib import Path
import mujoco as mj
import numpy as np
from arena import Match,model
from dual_arena import Duel

def run(seed=42,*,white=False,golden=False,dual=False,mirror=False,out=None,limit=None):
    if dual:g=Duel(seed,golden);pilots=g.pilots
    else:
        m=model();g=Match(m,mj.MjData(m),seed,white,golden);pilots=(g,)
    d=g.data;m=g.model
    if mirror:
        from perception import deal
        pos=d.qpos[3:227].reshape(32,7);original=pos.copy();kinds=deal(seed)
        for a,b in zip('帅车马炮相仕兵','将车马炮象士卒'):
            for i,j in zip([i for i in range(16) if kinds[i]==a],[j for j in range(16,32) if kinds[j]==b],strict=True):
                pos[i,:2],pos[j,:2]=-original[j,:2],-original[i,:2]
        mj.mj_forward(m,d)
    rows=[];poses=[];control_ms=[[] for _ in pilots]
    slow=[[] for _ in pilots];start=time.perf_counter()
    car_ids=[m.body(n).id for n in ('car','rival')[:len(pilots)]]
    body=m.geom_bodyid;iswall=(body==0)&(m.geom_pos[:,2]>.1)
    walls=[(body==ci)[:,None]&iswall[None,:] for ci in car_ids]
    walls=[w|w.T for w in walls]; wall_counts=[0 for _ in pilots]
    collisions=((body==car_ids[0])[:,None]&(body==car_ids[-1])[None,:]) if dual else None
    if dual:collisions|=collisions.T
    contact_run=longest_contact=0
    def snap():
        a=pilots[0].race;r=a.route
        row=dict(t=round(d.time,4),trip=a.count,mode=r.kind if r else '',phase='end' if g.ref.result else 'settling' if g.ref.settling else a.phase,targets=len(r.ids) if r else 0,held=len(a.cargo),red=g.ref.score.red,white=g.ref.score.white,line=None)
        if dual:
            b=pilots[1].race
            row.update(white_mode=b.route.kind if b.route else '',white_phase=b.phase,white_loaded=len(b.cargo))
        rows.append(row);poses.append(d.qpos.copy())
    for i,p in enumerate(pilots):
        def instrument(p,i):
            original=p.control_step
            def control(*args):
                if p.tick%p.stride or p.ref.settling:return original(*args)
                vx,vy,w=p.data.qvel[:3]
                points=g.ref.score.red if p.team=='red' else g.ref.score.white
                slow[i].append((golden or points<45) and math.hypot(vx,vy)<.02 and abs(w)<.06)
                t=time.perf_counter_ns()
                result=original(*args);control_ms[i].append((time.perf_counter_ns()-t)/1e6)
                return result
            p.control_step=control
        instrument(p,i)
    hashes=hashlib.sha256()
    first_full=[None for p in pilots]
    while not g.ref.result and (not limit or d.time<limit-1e-9):
        if out is not None and g.tick%20==0:snap()
        g.step()
        for i,p in enumerate(pilots):
            points=g.ref.score.red if p.team=='red' else g.ref.score.white
            if first_full[i] is None and points==45 and not golden:first_full[i]=round(d.time,4)
        a,b=d.contact.geom.T
        for i,w in enumerate(walls):wall_counts[i]+=int(w[a,b].any())
        if dual:
            contact_run=contact_run+1 if collisions[a,b].any() else 0
            longest_contact=max(longest_contact,contact_run)
        if g.tick%20==0:hashes.update(d.qpos.tobytes())
        if d.time>123.2:raise RuntimeError('no verdict')
    def _goal_depth(side_white):
        poses_end = d.qpos[3:227].reshape(32, 7)
        home = 1 if side_white else -1
        ids = [i for i in g.ref.score.valid_ids if (i >= 16) == side_white]
        if not ids:
            return dict(count=0, avg=0., min=0., max=0.)
        ds = [home * float(poses_end[i, 0]) for i in ids]
        return dict(count=len(ds), avg=round(float(np.mean(ds)), 4),
                    min=round(float(min(ds)), 4), max=round(float(max(ds)), 4))

    goal_depth = [_goal_depth(p.white) for p in pilots]
    report=dict(seed=seed,dual_car=dual,mirror=mirror,team=pilots[0].team,speed=1,fps=25,
                title='正式候选 / 中央随机布棋',guide='完美平面感知 · 原速',
                result=g.ref.result or 'partial',final_time=round(d.time,4),red=g.ref.score.red,white=g.ref.score.white,
                valid_ids=list(g.ref.score.valid_ids),first_full=first_full,goal_depth=goal_depth,
                wall_contact_steps=wall_counts,
                longest_contact_s=longest_contact*m.opt.timestep,
                ms=[np.percentile(v,[50,95,99,100]).round(4).tolist() for v in control_ms],
                max_unfinished_slow_s=[max((len(list(k)) for z,k in itertools.groupby(v) if z),default=0)*p.stride*m.opt.timestep for v,p in zip(slow,pilots)],
                hash=hashes.hexdigest(),compute_wall_seconds=round(time.perf_counter()-start,2),
                race_events=[p.race.events for p in pilots])
    if out is not None:
        out.mkdir(parents=True,exist_ok=True)
        snap()
        np.savez_compressed(out/'poses.npz',qpos=poses)
        (out/'hud.json').write_text(json.dumps(rows,ensure_ascii=False))
        (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    return report

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--seed',type=int,default=42);a.add_argument('--white',action='store_true');a.add_argument('--golden',action='store_true');a.add_argument('--dual',action='store_true');a.add_argument('--mirror',action='store_true');a.add_argument('--out',type=Path);a.add_argument('--movie',type=Path);args=a.parse_args()
    if args.movie and not args.out:a.error('--movie requires --out')
    r=run(args.seed,white=args.white,golden=args.golden,dual=args.dual,mirror=args.mirror,out=args.out)
    print(json.dumps({k:v for k,v in r.items() if k!='race_events'},ensure_ascii=False))
    if args.movie:
        from render_match import render
        render(args.out,movie=args.movie)
