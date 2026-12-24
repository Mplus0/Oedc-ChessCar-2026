"""中央开局比赛控制。只接收定时的相机快照和赛时，不持有仿真器。"""
from dataclasses import dataclass, replace
import math

from contact import gate
from geometry import fits, rotate, wrap
from scoop import inspect_scoop

STOP = (0., 0., 0.)


def clamp(x, limit):
    return min(limit, max(-limit, x))


def point(o):
    return o.x, o.y


def inside(x, y):
    return clamp(x, 1.245), clamp(y, .745)


@dataclass(frozen=True)
class Route:
    target: int
    anchor: tuple
    ids: tuple
    entry: tuple
    yaw: float
    end: tuple
    via: tuple
    speed: float
    rate: float
    lateral: bool = False
    rescue: bool = False
    kind: str = "band"


def route_to(o, entry, yaw, group, protect=False):
    """用一到两个折点绕过拟收的棋。非目标散棋允许拨开。"""
    start = point(o)
    def risk(a, b):
        dx, dy = b[0]-a[0], b[1]-a[1]
        norm = max(.00001, dx*dx+dy*dy)
        cost = 0.
        if protect:
            home = -1 if o.team=='red' else 1
            # Expanded mouth, test the interval of the segment that reaches it.
            da,db=home*a[0],home*b[0]
            if max(da,db)>.90:
                k=max(0.,min(1.,(.90-da)/(db-da))) if da!=db else 0.
                y=a[1]+k*dy
                lo,hi=sorted((a[1] if da>.90 else y,b[1] if db>.90 else y))
                if lo<.49 and hi>-.49:
                    cost += 1.8
        for p in group:
            x, y = p.x-a[0], p.y-a[1]
            k = max(0., min(1., (dx*x+dy*y)/norm))
            cost += max(0., .235-math.hypot(x-k*dx, y-k*dy))*6
        return cost
    direct = math.dist(start, entry)
    cost = risk(start, entry)
    if cost == 0:
        return (), direct
    best = direct + cost
    path = ()
    for sign in (-1, 1):
        x, y = rotate((.02, .49*sign), yaw)
        corner = inside(entry[0]+x, entry[1]+y)
        x, y = rotate((.60, .49*sign), yaw)
        mid = inside(entry[0]+x, entry[1]+y)
        for option in ((corner,), (mid, corner)):
            prev, length = start, 0.
            for q in (*option, entry):
                length += math.dist(prev,q) + risk(prev,q)
                prev = q
            if length < best:
                path, best = option, length
    return path, best


def plans(o, remaining, golden, cooldown, blocked, score=None, assess=None, entry_weight=1):
    """每片最多一个起点的九条带；最终为前六条带逐条估计空载路径。"""
    home = -1 if o.team == 'red' else 1
    def value(p):
        return 1 if golden else p.value
    def ready(p):
        old = cooldown.get(p.id)
        return not old or old[0] <= o.time or math.dist(old[1], point(p)) > .11
    own = [p for p in o.pieces if p.team == o.team and p.z < .016]
    field = [p for p in own if gate(p,o.team) != 'inside']
    available = {q.id for q in field if ready(q)}
    goals = [p for p in o.pieces if gate(p,o.team) == 'inside']
    order = sorted((p for p in field if ready(p)), key=lambda p: -value(p))
    options = []
    for p in order:
        best = None
        for door in (0., -.135, .135):
            yaw = math.atan2(door-p.y, 1.265*home-p.x)
            c, s = math.cos(yaw), math.sin(yaw)
            if home*c < .38:
                continue
            for off in (0., -.068, .068):
                ex, ey = p.x-.27*c-off*s, p.y-.27*s+off*c
                if not fits(ex, ey, yaw, .023):
                    continue
                length = (home*1.055-ex)/c
                if length < .08:
                    continue
                end = ex+length*c, ey+length*s
                if not fits(*end,yaw,.035) or abs(end[1]+.13*s)>.208:
                    continue
                # 棋心可用半宽 108.5 mm；边缘、远排及高密度估值打折。
                hit, crowd, enemy, approach = [], 0, 0, 0
                for q in o.pieces:
                    if q.z >= .016:
                        continue
                    dx, dy = q.x-ex, q.y-ey
                    u, b = dx*c+dy*s, abs(dy*c-dx*s)
                    if score and golden and -.12<u<.21 and b<.17:
                        approach+=1
                    if not (.105 < u < length+.125 and b < .18):
                        continue
                    crowd += 1
                    if score and b<.104 and q.team!=o.team:
                        enemy+=1
                    if b < .104 and q.id in available:
                        hit.append((u, q, value(q)*(1-b*2.6)/(1+.25*u)))
                hit.sort(key=lambda h:h[0])
                if not hit:
                    continue
                gain = sum(v*(1 if i<4 else .35) for i,(_,q,v) in enumerate(hit))
                load = sum(max(0.,.22-abs(q.y-door)) for q in goals)
                speed = .47 if crowd>5 else .57
                eta = 1.1+math.dist(point(o),(ex,ey))/.61+length/speed+.37*abs(wrap(yaw-o.yaw))
                penalty = 0
                for until,xy in blocked:
                    if until <= o.time:
                        continue
                    along,across = rotate((xy[0]-ex,xy[1]-ey),-yaw)
                    if -.22 < along < length+.12 and abs(across)<.24:
                        penalty += 2
                rate = gain/(eta+.19*crowd+load*2+penalty*6)*min(1.,remaining/eta)
                if score:
                    rate=score(golden,remaining,eta,gain,crowd+entry_weight*approach,load,penalty,enemy,off)
                    if rate<=0:
                        continue
                if best is None or rate>best[0]:
                    best = rate, p, (ex,ey), yaw, end, [q for _,q,_ in hit], speed, eta
        if best:
            options.append(best)
        yield None
    winner = None
    for rate,p,entry,yaw,end,group,speed,eta in sorted(options,key=lambda a:-a[0])[:6]:
        protect=group
        if golden and assess:
            # Protect nearby disks that can transfer approach contact to the target.
            neighbors=[q for q in o.pieces if q not in group
                       and (q.x-p.x)**2+(q.y-p.y)**2 < .17**2]
            protect=[*group,*sorted(neighbors,key=lambda q:math.dist(point(q),entry))[:5]]
        via, cost = route_to(o,entry,yaw,protect,protect=bool(score))
        rate *= eta/(eta+(cost-math.dist(point(o),entry))/.62)
        if assess:
            rate=assess(o,(*via,entry),eta,rate,remaining,golden)
            if not rate:
                yield None
                continue
        if winner is None or rate>winner.rate:
            winner = Route(p.id,point(p),tuple(q.id for q in group),entry,yaw,end,via,speed,rate)
        yield None
    return winner


def free_strip(o, attempts, golden):
    """剩棋太靠端墙而无法绕背时，从侧面拨散一次，退开重看。"""
    home = -1 if o.team=='red' else 1
    group = [p for p in o.pieces if p.team==o.team and p.z<.016
             and -home*p.x>1.16 and abs(p.y)<.32]
    if not group or attempts >= 2:
        return None
    p = max(group,key=lambda p: 1 if golden else p.value)
    sign = (1 if o.y<=0 else -1) * (1 if attempts==0 else -1)
    x = -1.30*home
    return Route(p.id,point(p),tuple(q.id for q in group),(x,-.59*sign),
                 sign*math.pi/2,(x,.39*sign),((-1.03*home,-.59*sign),),.31,0.,True)


class Race:
    resistance_limit=.14
    probe_after=.32
    release_after=.52

    def planar(self,o):
        return replace(o, pieces=tuple(replace(p, z=.0085) for p in o.pieces))

    def __init__(self, golden=False, *, rescue=True):
        self.allow_rescue = rescue
        self.rescuer = self.empty_since = None
        self.golden = golden
        self.phase = 'search'
        self.route = self.search = self.last = None
        self.cooldown = {}
        self.blocked = []
        self.events = []
        self.retry = 0.
        self.side = 1
        self.saved = frozenset()
        self.count = self.sweeps = 0
        self.next_sweep = 0.
        self.resistance = 0.
        self.cargo = frozenset()
        self.command = STOP

    def target_ready(self, o, route, p):
        return p is not None and p.team == o.team and gate(p,o.team) != "inside"

    def make_rescue(self):
        from rescue import Rescue
        return Rescue()

    def enter(self, o, phase):
        self.phase, self.since = phase, o.time
        self.best, self.progress = math.inf, o.time
        self.events.append((round(o.time,3),phase,sorted(self.cargo)))

    def goto(self,o,q,speed,yaw):
        dx, dy = q[0]-o.x, q[1]-o.y
        dist = math.hypot(dx,dy)
        scale = min(4.5, speed/max(.001,dist), math.sqrt(1.85/max(.001,dist)))
        vx,vy = rotate((dx*scale,dy*scale),-o.yaw)
        turn = clamp(4*wrap(yaw-o.yaw),1.45)
        if abs(o.x)>1.25 or abs(o.y)>.75:
            turn = 0.
        return vx,vy,turn

    def escape(self,o,reason):
        self.events.append((round(o.time,3),reason,sorted(self.cargo)))
        if self.route:
            self.cooldown[self.route.target] = o.time+6, self.route.anchor
        self.blocked = [(t,p) for t,p in self.blocked if t>o.time]+[(o.time+7,point(o))]
        self.side *= -1
        self.saved = self.cargo if self.phase=='push' and not self.route.lateral else frozenset()
        # 反向卸力，再向有空间的一侧平移，绝不朝受阻方向连续重试。
        vx,vy,_ = self.command
        k = (-.075 if self.saved else -.16)/max(.035,math.hypot(vx,vy))
        dx,dy = rotate((k*vx,k*vy),o.yaw)
        self.back = inside(o.x+dx,o.y+dy)
        options = []
        # 横移以受阻方向为基准；横向接近受阻时，车体侧移反而可能再次顶住。
        angle = math.atan2(dy,dx) if math.hypot(dx,dy)>.04 else o.yaw+math.pi
        for direction in (self.side,-self.side):
            x,y = rotate((.025,.23*direction),angle)
            q = inside(self.back[0]+x,self.back[1]+y)
            options.append((math.dist(self.back,q)-.08*math.hypot(*q),q))
        self.shift = max(options,key=lambda a:a[0])[1]
        self.enter(o,'release')

    def update(self,o,remaining,sent=STOP):
        # 一帧一调，位置差分仅用于估计实际速度。失帧后丢弃过期任务。
        if (o is None or remaining<=0
                or not all(math.isfinite(x) for x in (o.x,o.y,o.yaw,o.time,remaining))
                or any(not (math.isfinite(p.x) and math.isfinite(p.y))
                       for p in o.pieces)):
            self.last = self.search = self.route = None
            self.phase = 'search'
            self.cargo = frozenset()
            self.resistance = 0.
            self.command = STOP
            return STOP
        # 单目平面识别不提供真实棋心高度。使用名义平面高度；裁判仍独立判断叠压。
        o = self.planar(o)
        if self.last:
            dt = o.time-self.last.time
            if not 0 < dt <= .12:
                return self.update(None,remaining)
        self.speed = math.dist(point(o),point(self.last))/dt if self.last else 0.
        # 以相邻图像的姿态变化检查异常负载，包括仍能缓慢前行的偏转。
        if self.last and self.phase != 'search':
            vx,vy = rotate(((o.x-self.last.x)/dt,(o.y-self.last.y)/dt),-self.last.yaw)
            wz = wrap(o.yaw-self.last.yaw)/dt
            resisted = (math.hypot(vx-sent[0],vy-sent[1])>.12 or abs(wz-sent[2])>.52)
            self.resistance = max(0., self.resistance+(dt if resisted else -2*dt))
        else:
            self.resistance = 0.
        self.last = o
        scoop = inspect_scoop(o)
        self.scoop = scoop
        self.cargo = scoop.own
        if self.resistance >= self.resistance_limit:
            self.resistance = 0.
            if self.phase in ('shift','release'):
                self.route = None
                self.retry = o.time+.25
                self.enter(o,'search')
            else:
                self.escape(o,'resistance')
            self.command = STOP
            return STOP
        cmd = self._tick(o,remaining)
        # 预留制动距离。墙前只保留沿墙或脱离方向的速度。
        x,y,w = cmd
        dx,dy = rotate((x,y),o.yaw)
        margin=getattr(self,'wall_margin',.008)
        horizon = (.11 if margin>.008 else .085)+max(math.hypot(x,y),self.speed)/(2.6 if margin>.008 else 3.2)
        if cmd!=STOP and not fits(o.x+dx*horizon,o.y+dy*horizon,o.yaw+w*horizon,margin):
            if not fits(o.x+dx*horizon,o.y+dy*horizon,o.yaw,margin):
                x,y = rotate((clamp(-o.x,.16),clamp(-o.y,.16)),-o.yaw)
            w = 0.
        self.command = x,y,w
        return self.command

    def _tick(self,o,remaining):
        t = o.time
        if self.phase=='search':
            if t < self.retry:
                return STOP
            if not self.search:
                self.search = plans(o,remaining,self.golden,self.cooldown,self.blocked)
            # 固定工作量，等待时停车，最后用最新快照复核。
            for _ in range(2):
                try:
                    next(self.search)
                except StopIteration as done:
                    self.search = None
                    route = done.value
                    if not route and remaining>7 and t>=self.next_sweep:
                        route = free_strip(o,self.sweeps,self.golden)
                        if route:
                            self.sweeps += 1
                            self.next_sweep = t+9
                    if not route and self.allow_rescue and remaining>4:
                        if self.empty_since is None:
                            self.empty_since = t
                        elif t-self.empty_since>=1.2 and any(
                                q.team==o.team and gate(q,o.team)!='inside' for q in o.pieces):
                            if self.rescuer is None:
                                self.rescuer = self.make_rescue()
                                self.events.append((round(t,3),'rescue loaded',[]))
                            route = self.rescuer.choose(o,remaining,self.golden)
                    if not route:
                        self.retry = t+.32
                        return STOP
                    byid = {p.id:p for p in o.pieces}
                    p = byid.get(route.target)
                    if (not self.target_ready(o,route,p) or p.z>=.016 or
                            math.dist(point(p),route.anchor)>.055):
                        return STOP
                    self.empty_since = None
                    self.route = route
                    self.count += 1
                    self.events.append((round(t,3),route.kind if route.kind != 'band' else 'rescue' if route.rescue else 'clear' if route.lateral else 'plan',list(route.ids),route.target))
                    self.waypoints = [*route.via,route.entry]
                    self.enter(o,'approach')
                    break
            return STOP
        age = t-self.since
        if self.phase in ('release','shift','retreat'):
            q = {'release':'back','shift':'shift','retreat':'exit'}[self.phase]
            goal = getattr(self,q)
            if math.dist(point(o),goal)<.028 or age > (1.45 if self.phase=='retreat' else .78):
                if self.phase=='release':
                    # 已卸力且仍有原货，优先横向分离；不立即重推原方向。
                    if self.saved & self.cargo:
                        self.events.append((round(t,3),'kept after release',sorted(self.cargo)))
                    self.enter(o,'shift')
                else:
                    self.route = None
                    self.enter(o,'search')
                return STOP
            speed = .23 if self.phase=='shift' and self.saved & self.cargo else .39
            return self.goto(o,goal,speed,o.yaw)
        r = self.route
        err = wrap(r.yaw-o.yaw)
        if self.phase=='rake':
            if abs(o.x)<.82 or age>2.5:
                x,y = rotate((-.24,0.),o.yaw)
                self.exit = inside(o.x+x,o.y+y)
                self.enter(o,'retreat')
                return STOP
            # 前推分量维持推面接触，横移由侧翼拨离端墙。
            vx,vy = rotate((-math.copysign(.27,o.x),0.),-o.yaw)
            return vx+.035,vy,clamp(err*3,.32)
        if self.phase=='approach':
            q = self.waypoints[0]
            d = math.dist(point(o),q)
            if len(self.waypoints)>1 and d<.075 and (not r.lateral or abs(err)<.05):
                self.waypoints.pop(0)
                self.enter(o,'approach')
                return STOP if r.rescue else self.goto(o,self.waypoints[0],.68,r.yaw)
            if d<.028 and abs(err)<.06:
                self.enter(o,'push')
                self.seen = t
                return STOP
            metric = d+.12*abs(err)
            cmd = self.goto(o,q,.36 if r.rescue else .73,r.yaw)
        else:
            dx,dy = rotate((r.end[0]-o.x,r.end[1]-o.y),-r.yaw)
            if self.cargo:
                self.seen = t
            if r.rescue and (dx<.012 or (self.cargo and dx<.09)):
                self.enter(o,'rake')
                return STOP
            if dx<.012:
                x,y = rotate((-.38,0.),o.yaw)
                self.exit = o.x+x,o.y+y
                self.enter(o,'retreat')
                return STOP
            if not r.lateral and t-self.seen>.46:
                ahead = any(p.id in r.ids and p.z<.016 and gate(p,o.team)!='inside'
                            and .08<ax<dx+.17 and abs(ay)<.134 for p in o.pieces
                            for ax,ay in (rotate((p.x-o.x,p.y-o.y),-r.yaw),))
                if not ahead:
                    self.escape(o,'lost')
                    return STOP
            metric = dx
            cmd = (min(r.speed, max(.08,3*dx),.28 if dx<.19 else .65),
                   clamp(3*dy,.095),clamp(3*err,.48))
        if metric < self.best-.012:
            self.best, self.progress = metric,t
        if t-self.progress>self.release_after or age>6.8:
            self.escape(o,'stalled')
            return STOP
        if t-self.progress>self.probe_after:
            return clamp(cmd[0],.08), self.side*.055, 0.
        return cmd
