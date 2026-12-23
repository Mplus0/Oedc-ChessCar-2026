"""P8。仅使用观测估算接触后果，代价以等效秒计，保留棋子局内 ID。"""
from dataclasses import dataclass
import math

import config as cfg
from geometry import RADIUS, REACH, World, rotate, wrap
from planning import _travel
from trajectory import sections


def gate(piece, team):
    """己门附近的平放圆盘估计。压线、悬空与叠放不作为有效得分。"""
    depth = piece.x if team == "white" else -piece.x
    edge = min(depth-1.1, 1.5-depth, .3-abs(piece.y))
    if edge > RADIUS+1e-9 and piece.z <= .00855:
        return "inside"
    if edge >= -RADIUS:
        return "edge"
    return "field"


@dataclass(frozen=True)
class Touch:
    id: int
    part: str
    cost: float
    reward: float


class Board(World):
    def __init__(self, obs, golden=False, targets=()):
        self.team = obs.team
        self.home = 1 if obs.team == "white" else -1
        self.golden = golden
        self.targets = frozenset(targets)
        self.pieces = {p.id:p for p in obs.pieces}
        self.ids = tuple(self.pieces)
        self.positions = {i:(p.x,p.y) for i,p in self.pieces.items()}
        self.protected = frozenset(p.id for p in obs.pieces
                                   if p.team == self.team and gate(p,self.team) == "inside")
        super().__init__(self.positions.values())

    def without(self, ids):
        if not ids:
            return self
        retained = tuple(i for i in self.ids if i not in ids)
        obstacles = World(self.positions[i] for i in retained)
        obstacles.ids = retained
        return obstacles

    def released(self, now, allowed, pose):
        # 落在车后或被弹开的棋恢复正常避障，由 P7 检查是否还影响剩余路径。
        return frozenset(i for i in allowed
                         if math.dist(self.positions[i],now.positions[i])>.04
                         and math.hypot(now.pieces[i].x-pose[0],now.pieces[i].y-pose[1])>.39)

    def danger(self, now, allowed, pose, goal):
        # 计划内棋子不能无限期放行。已得分棋受扰、滑出计划或挤向墙角时撤销。
        for i in self.protected:
            a,b = self.pieces[i],now.pieces[i]
            if i not in now.protected or math.hypot(a.x-b.x,a.y-b.y)>.012:
                return "score at risk"
        for i in sorted(allowed):
            b = now.pieces[i]
            distance = math.hypot(b.x-pose[0],b.y-pose[1])
            if distance < .31:
                if ((abs(b.x)>1.45 and b.x*(goal[0]-pose[0])>.01) or
                        (abs(b.y)>.95 and b.y*(goal[1]-pose[1])>.01)):
                    return "wall pinch"
                if i in now.protected and self.home*(goal[0]-pose[0]) < -.01:
                    return "score at risk"
        return None

    def candidates(self, pose, goal):
        # 严格绕行、顺路接触、穿越普通散棋、必要时承担门内高代价。
        yield frozenset()
        if math.dist(pose[:2],goal[:2]) < .003:
            return
        free = set(self.ids)-self.protected
        preferred = {i for i in free if i in self.targets or
                     (self.pieces[i].team == self.team and gate(self.pieces[i],self.team)=="field")}
        seen = {frozenset()}
        # 目标处有散棋时，另试只推开终点占位棋、绕过沿途密堆的候选。
        end = {self.ids[j] for j in self.hits(goal[:2],goal[:2],goal[2]) if j>=0}
        minimal = (end | self.targets) & free
        for subset in (minimal, preferred | minimal, free, self.ids):
            ids = frozenset(subset)
            if ids not in seen:
                seen.add(ids)
                yield ids

    def touch(self, i, a, b, yaw, angle):
        piece = self.pieces[i]
        dx,dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx,dy)
        vx,vy = rotate((dx,dy),-yaw)
        x,y = rotate((piece.x-a[0],piece.y-a[1]),-yaw)
        home = dx*self.home/max(length,1e-9)
        # 估算棋心通过铲口时的横向偏移，区分侧翼和正面兜入。
        if length < 1e-8:
            part = "spin"
        elif vx > .55*length:
            offset = abs(y-vy*max(0.,x-.19)/vx)
            part = "front" if offset < .142-RADIUS else "wing"
        elif vx < -.55*length:
            part = "rear"
        else:
            part = "wing" if x > .086 and y*vy > 0 else "side"
        cost = dict(front=0.,wing=.15,side=.32,rear=.5,spin=1.4)[part]
        if abs(angle-yaw) > 1e-6 and part != "spin":
            cost += .35
        own = piece.team == self.team
        value = 1 if self.golden else piece.value
        reward = 0.
        if i in self.protected:
            cost += 30 + value + 10*max(0.,-home)
        elif i in self.targets:
            reward = .6
        elif own:
            cost += .1 + .2*max(0.,-home)
            if home > .25 and part in ("front","wing"):
                reward = .1 + .04*value
        else:
            cost += .28 + .09*value*max(0.,-home)
            if not self.golden and home > .25 and part in ("front","wing"):
                reward = .035*value
        if own and gate(piece,self.team) == "edge":
            cost += 2*max(0.,-home)
        if ((abs(piece.x)>1.36 and piece.x*dx>0) or
                (abs(piece.y)>.86 and piece.y*dy>0)):
            cost += 2.
        return Touch(i,part,cost,reward)


def segments(legs, local, world):
    """按真正执行的平滑轨迹、连续航向及停稳旋转逐段评价。"""
    for n,leg in enumerate(legs):
        path = leg.route.path
        if n == 0 and local:
            turn = local.turn
            for ref in local.parts:
                cuts = set(ref.s)
                if turn:
                    count = math.ceil(abs(turn.delta)*1.5/math.radians(3))
                    cuts.update(turn.start+(turn.end-turn.start)*j/count for j in range(count+1))
                a, yaw = ref.points[0],leg.heading
                for s in sorted(cuts)[1:]:
                    b = ref.sample(s)[0]
                    angle = turn.sample(s)[0] if turn else yaw
                    yield a,b,yaw,angle
                    a,yaw = b,angle
            if turn:
                continue
        elif len(path)>2:
            for ref in sections(path,world,leg.heading):
                for a,b in zip(ref.points,ref.points[1:]):
                    yield a,b,leg.heading,leg.heading
        elif path[0] != path[-1]:
            yield *path,leg.heading,leg.heading
        delta = wrap(leg.final-leg.heading)
        count = math.ceil(abs(delta)/math.radians(3))
        for j in range(count):
            yield path[-1],path[-1],leg.heading+delta*j/count,leg.heading+delta*(j+1)/count


def evaluate(board, legs, local, world, allowed):
    touches = {}
    if allowed:
        for a,b,yaw,angle in segments(legs,local,world):
            extra = 2*REACH*math.sin(abs(angle-yaw)/4)
            for index in board.hits(a,b,(yaw+angle)/2,extra):
                if index < 0:
                    continue  # 墙体由 P5/P9 独立校验
                i = board.ids[index]
                if i in allowed and i not in touches:
                    touches[i] = board.touch(i,a,b,yaw,angle)
    # 每枚只计一次，额外惩罚可能同时受力的密集棋群。
    cluster = sum(math.dist((p.x,p.y),(q.x,q.y)) < .16
                  for i,p in board.pieces.items() if i in touches
                  for j,q in board.pieces.items() if j in touches and j<i)
    cost = sum(_travel(leg) for leg in legs)
    if not (local and local.turn):
        cost += sum(abs(wrap(l.final-l.heading))/cfg.MAX_TURN for l in legs)
    cost += .55*cluster + sum(t.cost-t.reward for t in touches.values())
    return cost, tuple(touches.values())


def speed_limit(board, ids, pose):
    distances = [math.hypot(board.pieces[i].x-pose[0],board.pieces[i].y-pose[1]) for i in ids]
    if not distances:
        return cfg.MAX_SPEED
    near = sum(d < .35 for d in distances)
    cap = .24 if near >= 3 else .36 if near >= 2 else .46
    if board.protected.intersection(ids):
        cap = .16
    return min(cfg.MAX_SPEED, math.sqrt(cap**2+2*.85*cfg.BRAKE*max(0.,min(distances)-.32)))
