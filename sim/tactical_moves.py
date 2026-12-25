"""Finite optional scoring primitives; no vehicle-opponent inputs or physics handles."""
import math
from contact import gate
from geometry import RADIUS, World, fits, wrap
from race import Route, point, route_to, clamp


def wing_routes(o,p,remaining,golden,score):
    """Move the 100 mm exterior scoop wing across the goal line, then reverse it."""
    h=-1 if o.team=='red' else 1
    if not (.90<h*p.x<1.165 and abs(p.y)<.235):
        return
    others=tuple(q for q in o.pieces if q.id!=p.id)
    world=World(map(point,others),gap=.004)
    depths=(1.195,) if golden else (1.27,1.23,1.195)
    for yaw in (math.pi/2,-math.pi/2):
        cy=p.y-.14*math.sin(yaw)
        entry=(p.x-h*(.146+RADIUS+.052),cy)
        exit=(h*min(.9,h*entry[0]),cy)
        for depth in depths:
            end=(h*(depth-.146-RADIUS),cy)
            if h*(end[0]-entry[0])<.052 or not all(fits(*q,yaw,.018) for q in (entry,end,exit)):
                continue
            # Limited short contact: refuse another disk in the wing/retreat sweep.
            if world.sweep(entry,end,yaw) is not None or world.sweep(end,exit,yaw) is not None:
                continue
            via,dist=route_to(o,entry,yaw,[p],protect=True)
            eta=.75+dist/.6+math.dist(entry,end)/.32+.37*abs(wrap(yaw-o.yaw))
            rate=score(golden,remaining,eta,1 if golden else 1.3*p.value,0,0,0,0,0)
            if rate:
                yield Route(p.id,point(p),(p.id,),entry,yaw,end,via,.32,rate,True,False,'wing')
                break


def raid_routes(o,remaining,cooldown):
    """Rules 5.3: remove scored opposing disks through a side of their goal.

    Only current disk positions and team are used. No vehicle targeting.
    A short forward stroke releases on resistance, and never pursues a vehicle.
    """
    if not 8<=remaining<=40:
        return
    enemy='white' if o.team=='red' else 'red'
    group=[p for p in o.pieces if p.team==enemy and gate(p,enemy)=='inside']
    for p in sorted(group,key=lambda p:-p.value)[:4]:
        old=cooldown.get(p.id)
        if old and old[0]>o.time and math.dist(old[1],point(p))<.11:
            continue
        for sign in (-1,1):
            yaw=sign*math.pi/2
            x=clamp(p.x,1.32)
            if abs(x-p.x)>.104:
                continue
            entry=(x,p.y-sign*.24)
            end=(x,sign*(.365-.1235))
            distance=sign*(end[1]-entry[1])
            if not .09<distance<.66 or not all(fits(*q,yaw,.018) for q in (entry,end)):
                continue
            # Clear a short, finite disk band; count only scored enemy pieces.
            targets=[q for q in group if abs(q.x-x)<.104 and -.02<sign*(q.y-p.y)<distance]
            if p not in targets:
                continue
            other=World(point(q) for q in o.pieces if q not in targets)
            if other.at(entry,yaw) is not None:
                continue
            via,dist=route_to(o,entry,yaw,targets,protect=True)
            eta=1.1+dist/.57+distance/.28+.37*abs(wrap(yaw-o.yaw))
            if eta+.8>remaining:
                continue
            rate=.65*sum(q.value for q in targets)/(eta+.2*len(targets))
            yield Route(p.id,point(p),tuple(q.id for q in targets),entry,yaw,end,via,.28,rate,True,False,'raid')


def post_routes(o,p,remaining,golden,score,*,boundary=.30):
    """Return disks pushed out sideways from our goal, without circling behind the end wall."""
    h=-1 if o.team=='red' else 1
    if not (1.11<h*p.x<1.44 and boundary<abs(p.y)<.77):
        return
    s=-math.copysign(1.,p.y)
    yaw=s*math.pi/2
    local=[q for q in o.pieces if q.team==o.team and gate(q,o.team)!='inside'
           and abs(q.x-p.x)<.18 and boundary<abs(q.y) and abs(q.y-p.y)<.18]
    x=clamp(.5*(min(q.x for q in local)+max(q.x for q in local)),1.32)
    ys=[q.y for q in local if abs(q.x-x)<.104]
    if not ys: return
    # Approach behind the outermost row, not through it, and centre the wing span.
    entry=(x,s*(min(s*y for y in ys)-.235))
    end=(x,-s*(.20+.1235))
    if abs(p.x-x)>.104 or not all(fits(*q,yaw,.013) for q in (entry,end)):
        return
    span=s*(end[1]-entry[1])
    if not .10<span<.75:
        return
    group=[q for q in o.pieces if q.team==o.team and gate(q,o.team)!='inside'
           and abs(q.x-x)<.104 and .11<s*(q.y-entry[1])<span+.13]
    if p not in group:
        return
    # Approach on the outer post side; keep already-scored disks in the estimate.
    via,dist=route_to(o,entry,yaw,group,protect=True)
    eta=.85+dist/.6+span/.27+.37*abs(wrap(yaw-o.yaw))
    load=sum(.2 for q in o.pieces if gate(q,o.team)=='inside' and abs(q.x-x)<.16 and s*(q.y-end[1])<.24)
    gain=1 if golden else sum(q.value*(1 if i<4 else .35) for i,q in enumerate(sorted(group,key=lambda q:s*q.y)))
    rate=score(golden,remaining,eta,gain,len(group),load,0,0,0)
    if rate:
        yield Route(p.id,point(p),tuple(q.id for q in group),entry,yaw,end,via,.27,rate,True,False,'post')
