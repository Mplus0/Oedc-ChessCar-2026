"""Opt-in camera-only competition rules. No physics or referee handles."""
import math
from dataclasses import replace
from geometry import RADIUS, World, fits, rotate, wrap
from contact import gate
from perception import Observation, Piece
from race import Race, Route, STOP, point, plans, route_to, clamp


def score_candidate(golden, remaining, eta, gain, crowd, load, blocked, enemy, off):
    if eta+.4 > remaining:
        return 0.
    if golden:
        return 1/(eta+.35*crowd+.8*abs(off)+1.5*blocked)
    return max(.05,gain-.45*enemy)/(eta+.19*crowd+2*load+6*blocked)


def depth_bounds(o, loaded):
    """Depth measured normal to goal line. Project each disk, not the path length."""
    h = -1 if o.team=='red' else 1
    delta = [h*(p.x-o.x) for p in o.pieces if p.id in loaded]
    c = h*math.cos(o.yaw)
    tip = .19*c+.146*abs(math.sin(o.yaw))
    # Also reserve space for a last row against the blade at the widest offset.
    near = (.09+RADIUS)*c-.1085*abs(math.sin(o.yaw))
    lo = 1.115+RADIUS-min(delta,default=near)
    # Keep 28 mm back-wall clearance to avoid soft-contact wall penetration or stacking.
    hi = 1.472-max(tip,max(delta,default=near)+RADIUS)
    return lo,hi


def deep_push_depth(o, r, loaded):
    """Compute a deep-push stopping depth in regular play without clipping goal posts or crushing wall disks."""
    h = -1 if o.team == 'red' else 1
    c = h * math.cos(r.yaw)
    s = math.sin(r.yaw)
    lo, hi = depth_bounds(o, loaded)
    min_depth = max(1.018, lo) + .012 * c
    if hi <= min_depth or abs(s) > .45:
        return min(hi, min_depth)
    # 1. Lateral goal-post clearance: prevent oblique deep push from sliding loaded pieces past |y|=0.242.
    hi_side = hi
    if abs(s) > .015:
        ys = [p.y for p in o.pieces if p.id in loaded]
        if ys:
            if s > 0:
                ds = max(0., (.242 - max(ys)) / s)
            else:
                ds = max(0., (min(ys) + .242) / (-s))
            hi_side = min(hi_side, h * o.x + ds * c)
    # 2. Forward compaction guard: allow pushing shallow goal pieces toward back wall,
    #    but stop before crushing pieces already resting against the back wall (>1.448 m).
    hi_occ = hi
    cur_end_y = r.entry[1] + ((min(hi, hi_side) - h * r.entry[0]) / c) * s
    front_delta = max((h * (p.x - o.x) for p in o.pieces if p.id in loaded), default=.1235)
    occ = [p for p in o.pieces if p.id not in loaded and gate(p, o.team) == 'inside'
           and abs(p.y - cur_end_y) < .165 and h * p.x > h * o.x + .09]
    if occ:
        deepest_occ = max(h * p.x for p in occ)
        if deepest_occ > 1.448:
            # Already anchored to back wall: leave space for existing rows so wall disks are not crushed.
            rows = max(1, math.ceil(len(occ) / 3))
            hi_occ = 1.466 - front_delta - RADIUS - rows * (2 * RADIUS + .004)
        else:
            # Shallow pieces ahead: push them gently together toward the back wall (~1.44 m).
            rows = max(1, math.ceil(len(occ) / 3))
            hi_occ = 1.455 - front_delta - RADIUS - (rows - 1) * (2 * RADIUS + .004)
    target = min(hi, hi_side, hi_occ)
    # 3. Verify car body fits with safe wall margin at the deepened endpoint.
    while target > min_depth:
        along = (target - h * r.entry[0]) / c
        ex, ey = h * target, r.entry[1] + along * s
        if fits(ex, ey, r.yaw, .024) and abs(ey) < .235:
            break
        target -= .025
    return max(min(hi, min_depth), min(hi, target))


def assess_path(o,path,eta,rate,remaining,golden):
    """Only shortlisted routes. Extra travel consumes time; avoid helping an opponent."""
    h=1 if o.team=='red' else -1
    a=point(o)
    length=penalty=0.
    for b in path:
        dx,dy=b[0]-a[0],b[1]-a[1]
        length+=math.hypot(dx,dy)
        if not golden and h*dx>.08 and h*b[0]>.6:
            for p in o.pieces:
                if p.team==o.team or h*p.x<.6 or gate(p,p.team)=='inside':
                    continue
                x,y=p.x-a[0],p.y-a[1]
                k=(x*dx+y*dy)/(dx*dx+dy*dy)
                if 0<k<1 and math.hypot(x-k*dx,y-k*dy)<.16 and abs(b[1])<.42:
                    penalty+=p.value
        a=b
    if eta+(length-math.dist(point(o),path[-1]))/.61+.4>remaining:
        return 0.
    return rate/(1+.25*penalty)


def generate_candidates(o, remaining, golden, cooldown, blocked, net=False, extra=False, reentry=False, edge_post=False, raid_allowed=True, golden_entry=False):
    best = yield from plans(o,remaining,golden,cooldown,blocked,score_candidate,assess_path if golden or net else None,3 if golden and golden_entry else 1)
    h = -1 if o.team=='red' else 1
    for p in o.pieces:
        if p.team!=o.team or gate(p,o.team)=='inside':
            continue
        old=cooldown.get(p.id)
        if old and old[0]>o.time and math.dist(old[1],point(p))<.11:
            continue
        post_candidate=False
        if reentry and not golden and 1.11<h*p.x<1.44 and .30<abs(p.y)<.77:
            from tactical_moves import post_routes
            for candidate in post_routes(o,p,remaining,golden,score_candidate):
                if len(candidate.ids)<2 and best is not None:
                    continue
                post_candidate=True
                if not best or candidate.rate>best.rate:
                    best=candidate
        if not (.92<h*p.x<1.36 and abs(p.y)<.43):
            # Preserve exact normal search cadence unless a useful post action exists.
            if post_candidate: yield None
            continue
        if extra:
            from tactical_moves import wing_routes
            for candidate in wing_routes(o,p,remaining,golden,score_candidate):
                if not best or candidate.rate>best.rate:
                    best=candidate
        # Aim deeper inside the goal in regular play; keep shallow fast line in golden goal.
        goal_x = 1.185 if golden else 1.275
        dx = h*max(.028,goal_x-h*p.x)
        dy = clamp(p.y,.193)-p.y
        yaw = math.atan2(dy,dx)
        c,s = math.cos(yaw),math.sin(yaw)
        entry = p.x-.230*c,p.y-.230*s
        end = p.x+dx-.106*c,p.y+dy-.106*s
        if not (fits(*entry,yaw,.018) and fits(*end,yaw,.022)):
            # Fallback to shallow goal entry if deep push hits wall/post margin.
            dx = h*max(.028,1.185-h*p.x)
            yaw = math.atan2(dy,dx)
            c,s = math.cos(yaw),math.sin(yaw)
            entry = p.x-.230*c,p.y-.230*s
            end = p.x+dx-.106*c,p.y+dy-.106*s
            if not (fits(*entry,yaw,.018) and fits(*end,yaw,.018)):
                yield None
                continue
        via,dist = route_to(o,entry,yaw,[p],protect=True)
        eta = .65+dist/.6+math.dist(entry,end)/.22+.37*abs(wrap(yaw-o.yaw))
        load=sum(.2 for q in o.pieces if gate(q,o.team)=='inside' and math.dist(point(q),end)<.24)
        rate = score_candidate(golden,remaining,eta,1 if golden else 1.3*p.value,0,load,0,0,0)
        if rate and (not best or rate>best.rate):
            best=Route(p.id,point(p),(p.id,),entry,yaw,end,via,.22,rate)
        yield None
    if edge_post and not golden and best is None:
        # Last-resort shallow sideways re-entry for an actual line-straddling disk.
        # Ordinary routes keep their original search and execution cadence.
        from tactical_moves import post_routes
        for p in o.pieces:
            if p.team!=o.team or gate(p,o.team)!='edge' or not .2665<abs(p.y)<=.30:
                continue
            old=cooldown.get(p.id)
            if old and old[0]>o.time and math.dist(old[1],point(p))<.11:
                continue
            for candidate in post_routes(o,p,remaining,golden,score_candidate,boundary=.2665):
                if not best or candidate.rate>best.rate:
                    best=candidate
                yield None
    if extra and not golden and raid_allowed:
        from tactical_moves import raid_routes
        for candidate in raid_routes(o,remaining,cooldown):
            if not best or candidate.rate>best.rate:
                best=candidate
            yield None
    return best


class Tactics(Race):
    guarded=False
    # Keep R81 immediate resistance release separate from slow progress checks.
    resistance_limit=.14
    def __init__(self,golden=False,*,rescue=True,staged=False,net=False,extra=False,reentry=False,relocate=False,edge_post=False,balanced_recover=False,golden_entry=False,wall_guard=False):
        super().__init__(golden,rescue=rescue)
        self.staged,self.net,self.extra,self.reentry=staged,net,extra,reentry
        self.relocate=relocate
        self.edge_post=edge_post
        self.balanced_recover=balanced_recover
        self.golden_entry=golden_entry
        self.wall_margin=.024 if wall_guard else .008
        self.blocked_motion=None
        self.tried_axes=[]
        self.raid_pause_until=0.
        self.release_failure=None
        self.unwedge_attempts=0
        self.unwedge_origin=None
        if staged:
            self.probe_after,self.release_after=.28,.48

    def planar(self,o):
        # One pass. Golden play never needs the original kind or value.
        return Observation(o.time,o.team,o.x,o.y,o.yaw,tuple(
            Piece(p.id,p.team,'' if self.golden else p.kind,1 if self.golden else p.value,
                  p.x,p.y,.0085) for p in o.pieces))

    def escape(self,o,reason):
        if self.phase=='unwedge':
            self.release_failure=None
            self.retry=o.time+.25
            self.enter(o,'search')
            return
        if self.balanced_recover:
            self.blocked_motion=rotate(self.command[:2],o.yaw)
            if self.route and self.route.kind=='raid':
                self.raid_pause_until=o.time+7.
        repeat=any(until>o.time and math.dist(point(o),q)<.24 for until,q in self.blocked)
        super().escape(o,reason)
        if self.reentry and self.route and self.route.kind=='raid':
            self.cooldown[self.route.target]=(o.time+10,self.route.anchor)
        if self.staged and repeat:
            self.blocked[-1]=(o.time+9,point(o))
            if self.route:
                self.cooldown[self.route.target]=(o.time+9,self.route.anchor)


    def target_ready(self,o,route,p):
        if route.kind=='raid':
            return (p is not None and p.team!=o.team and gate(p,p.team)=='inside')
        return super().target_ready(o,route,p)

    def make_rescue(self):
        from wall_peel import FourWalls
        return FourWalls()

    def goto(self,o,q,speed,yaw):
        if (self.phase=='approach' and abs(wrap(yaw-o.yaw))>.20 and
                (abs(o.x)>1.24 or abs(o.y)>.74)):
            return super().goto(o,(clamp(o.x,1.17),clamp(o.y,.67)),.29,o.yaw)
        return super().goto(o,q,speed,yaw)

    def choose_unwedge(self,o):
        # Only short translations after a failed retreat; no opponent location or force input.
        failed=self.release_failure
        if not failed:
            return None
        self.release_failure=None
        if self.unwedge_origin is None or math.dist(point(o),self.unwedge_origin)>.16:
            self.unwedge_origin=point(o)
            self.unwedge_attempts=0
            self.tried_axes.clear()
        if self.unwedge_attempts>=3:
            return None
        self.unwedge_attempts+=1
        dx,dy=failed
        a=math.atan2(dy,dx)
        others=World((point(p) for p in o.pieces),gap=.004)
        current=set(others.hits(point(o),point(o),o.yaw))
        offsets=(math.pi,math.pi/2,-math.pi/2,3*math.pi/4,-3*math.pi/4)
        if self.unwedge_attempts%2==0:
            offsets=tuple(-q for q in offsets[1:])+offsets[:1]
        distance=.12
        if self.balanced_recover and self.blocked_motion is not None:
            # Do not reverse a failed reversal back into the original obstruction.
            # Choose transverse/oblique escape axes, varying them after each attempt.
            b=math.atan2(self.blocked_motion[1],self.blocked_motion[0])
            options=[b+k*math.pi/4 for k in (2,-2,3,-3,4)]
            def rank(axis):
                against=[a,b,*self.tried_axes]
                return min(abs(wrap(axis-u)) for u in against)
            options.sort(key=rank,reverse=True)
            offsets=tuple(wrap(u-a) for u in options)
            distance=.18
        for length in ((distance,.12) if distance>.12 else (distance,)):
            for offset in offsets:
                vx,vy=rotate((length,0),a+offset)
                q=(o.x+vx,o.y+vy)
                if fits(*q,o.yaw,.012) and set(others.hits(point(o),q,o.yaw))<=current:
                    if self.balanced_recover:self.tried_axes.append(a+offset)
                    return q
        return None

    def update(self,o,remaining,sent=STOP):
        prev=self.phase
        prior=self.command
        guarded=self.guarded
        cmd=super().update(o,remaining,sent)
        if (self.relocate and not self.golden and o is not None and self.last is not None
                and prev in ('release','shift') and self.phase=='search'
                and .24<=self.retry-o.time<=.251 and not guarded and not self.cargo):
            self.release_failure=rotate(prior[:2],o.yaw)
        if self.last is None:
            self.guarded=False
            return STOP
        # Last word after release, resistance and wall correction. Never turn inside.
        h=-1 if o.team=='red' else 1
        c=h*math.cos(o.yaw)
        tip=h*o.x+.19*c+.146*abs(math.sin(o.yaw))
        wing=bool(self.route and self.route.kind=='wing')
        post=bool(self.route and self.route.kind=='post')
        if post or self.guarded and getattr(self,'guard_post',False):
            direction=math.copysign(1.,math.sin(self.route.yaw)) if post else self.guard_sign
            tip=direction*o.y+.19*direction*math.sin(o.yaw)+.146*abs(math.cos(o.yaw))
            near=tip>-.33 and h*o.x>.99
        else:
            near=(c>.08 or wing) and tip>1.05 and abs(o.y)<.50
        if self.phase in ('release','shift','retreat') and near:
            if not self.guarded:
                self.guarded=True
                self.guard_since=o.time
                self.guard_tip=tip
                self.guard_wing=wing
                self.guard_post=post
                if post: self.guard_sign=direction

        if self.guarded:
            self.search=None
            clear = (tip<=-.33 or h*o.x<.99) if self.guard_post else (tip<=1.05 or abs(o.y)>.53)
            if clear:
                self.guarded=False
                self.route=None
                self.enter(o,'search')
                self.command=STOP
            else:
                if (self.staged or self.guard_post) and tip < self.guard_tip-.012:
                    self.guard_since,self.guard_tip=o.time,tip
                age=o.time-self.guard_since
                # Blockage: intermittent axial probes, never continuous drive into obstruction.
                v=.29 if age<.28 else (.115 if .48<=age<2.8 and (age-.48)%.75<.24 else 0.)
                if age>=2.8:
                    # Space may open later. Only one low-speed axial check per 2 seconds.
                    v=.085 if (age-2.8)%2.<.19 else 0.
                if not self.staged:
                    v=.29 if age<.55 else (.115 if (age-.55)%.75<.27 else 0.)
                vx,vy=rotate((-h*v,0),-o.yaw) if self.guard_wing else (-v,0.)
                x,y=rotate((vx*.18,vy*.18),o.yaw)
                self.command=(vx,vy,0.) if v and fits(o.x+x,o.y+y,o.yaw,.006) else STOP
            return self.command
        if self.wall_margin>.008 and self.phase=='search' and cmd==STOP and not fits(o.x,o.y,o.yaw,.015):
            # Move a small distance away from a wall only when the actual pose is dangerously close.
            x,y=rotate((clamp(-o.x,.12),clamp(-o.y,.12)),-o.yaw)
            self.command=(x,y,0.)
            return self.command
        return cmd

    def _tick(self,o,remaining):
        if self.guarded:
            return STOP
        if self.phase=='unwedge':
            d=math.dist(point(o),self.unwedge_target)
            if d<.022 or o.time-self.since>(1.1 if self.balanced_recover else .85):
                self.enter(o,'search')
                return STOP
            return self.goto(o,self.unwedge_target,.23 if self.balanced_recover else .20,o.yaw)
        if self.relocate and self.phase=='search' and o.time>=self.retry and self.release_failure:
            q=self.choose_unwedge(o)
            if q is not None:
                self.search=None
                self.route=None
                self.unwedge_target=q
                self.enter(o,'unwedge')
                return STOP
        if self.phase=='rake':
            a=self.rescuer.angle
            depth=rotate(point(o),-a)[0]+self.rescuer.offset
            if depth<.82 or o.time-self.since>2.5:
                x,y=rotate((-.24,0.),o.yaw)
                self.exit=clamp(o.x+x,1.245),clamp(o.y+y,.745)
                self.enter(o,'retreat')
                return STOP
            vx,vy=rotate((-.27,0.),a-o.yaw)
            return vx+.035,vy,clamp(wrap(self.route.yaw-o.yaw)*3,.32)
        if self.phase=='search' and o.time>=self.retry and not self.search:
            self.search=generate_candidates(o,remaining,self.golden,self.cooldown,self.blocked,self.net,self.extra,self.reentry,self.edge_post,o.time>=self.raid_pause_until,self.golden_entry)
        if self.phase=='push' and self.route.kind=='wing':
            r=self.route
            h=-1 if o.team=='red' else 1
            d=h*(r.end[0]-o.x)
            if d<.008 or o.time-self.since>2.5:
                self.exit=(h*min(.89,h*r.entry[0]),o.y)
                self.enter(o,'retreat')
                return STOP
            if d<self.best-.012:
                self.best,self.progress=d,o.time
            if o.time-self.progress>.48:
                self.escape(o,'wing stalled')
                return STOP
            v=min(r.speed,max(.055,4*d))
            vx,vy=rotate((h*v,0),-o.yaw)
            return vx,vy,0.
        if self.phase=='push' and self.route.kind=='raid':
            r=self.route
            if o.time-self.since>3.5 or not any(p.id in r.ids and gate(p,p.team)!='field' for p in o.pieces):
                x,y=rotate((-.24,0),o.yaw)
                self.exit=(o.x+x,o.y+y)
                self.enter(o,'retreat')
                return STOP
        if self.phase=='push' and not self.route.lateral:
            r=self.route
            h=-1 if o.team=='red' else 1
            c=h*math.cos(r.yaw)
            if r.speed>.22 and h*o.x>.70 and self.scoop.loaded and c>.35:
                if self.golden:
                    lo,hi=depth_bounds(o,self.scoop.loaded)
                    # Race stops 12 mm before endpoint. Wall safety wins an empty interval.
                    depth=min(hi,max(1.018,lo)+.012*c)
                else:
                    depth=deep_push_depth(o,r,self.scoop.loaded)
                along=(depth-h*r.entry[0])/c
                self.route=replace(r,end=(h*depth,r.entry[1]+along*math.sin(r.yaw)))
            dist_end=math.dist(point(o),self.route.end)
            close=dist_end<.20
            cmd=super()._tick(o,remaining)
            if close and self.phase=='push':
                cap=.18 if (not self.golden and dist_end<.10) else .22
                return min(cap,cmd[0]),cmd[1],cmd[2]
            return cmd
        return super()._tick(o,remaining)
