"""固定航向可视图和带一次停稳转向的位姿规划。"""
from dataclasses import dataclass
import heapq
import math
import config as cfg
from geometry import ENVELOPE, WALL, corners, rotate


@dataclass(frozen=True)
class Plan:
    path: tuple
    nodes: tuple = ()
    blocker: int | None = None
    reason: str = ""


def obstacle_box(point, yaw, radius):
    """底板中心的保守禁区四角，按反射后的偏心车体膨胀。"""
    x, y = point
    l, r, b, t = ENVELOPE
    return tuple((x+u, y+v) for u, v in
                 (rotate(p, yaw) for p in corners((-r-radius, -l+radius, -t-radius, -b+radius))))


def _cost(a, b, yaw):
    d = math.dist(a, b)
    if not d:
        return 0.
    x, y = rotate((b[0]-a[0], b[1]-a[1]), -yaw)
    vmax = min(cfg.MAX_SPEED, cfg.DRIVE_BUDGET*d/(abs(x)+abs(y)))
    # 各节点停稳，按非对称梯形估时，短段自动退化为三角速度。
    inv = 1/cfg.ACCEL + 1/cfg.BRAKE
    peak = min(vmax, math.sqrt(2*d/inv))
    return d/peak + peak*inv/2 + .1


def plan(world, pose, goal):
    x, y, yaw = map(float, pose)
    gx, gy, final = map(float, goal)
    if not all(map(math.isfinite, (x, y, yaw, gx, gy, final))):
        raise ValueError("位姿必须为有限值")
    start, end = (x, y), (gx, gy)
    hit = world.at(start, yaw)
    if hit is None:
        hit = world.spin(end, yaw, final)
    if hit is not None:
        return Plan((), blocker=hit, reason="wall limit" if hit == WALL else "blocked pose")
    direct = world.sweep(start, end, yaw)
    if direct is None:
        return Plan((start, end))

    # 从膨胀后的各单棋外框提取候选点。只保留不被其余棋子挡住的点。
    nodes = [start, end]
    for p in world.centers:
        for q in obstacle_box(p, yaw, world.radius+.012):
            if world.at(q, yaw) is None and q not in nodes:
                nodes.append(q)
    # 惰性展开可视边。启发式使用直线距离除以最高速度，平手按编号消解。
    queue = [(0., 0., 0)]
    best = {0: 0.}
    parent = {}
    closed = set()
    while queue:
        _, elapsed, i = heapq.heappop(queue)
        if i in closed:
            continue
        if i == 1:
            path = [end]
            while i:
                i = parent[i]
                path.append(nodes[i])
            return Plan(tuple(reversed(path)), tuple(nodes[2:]), direct)
        closed.add(i)
        for j, p in enumerate(nodes):
            if j in closed:
                continue
            cost = elapsed + _cost(nodes[i], p, yaw)
            if cost >= best.get(j, math.inf) or world.sweep(nodes[i], p, yaw) is not None:
                continue
            best[j], parent[j] = cost, i
            heapq.heappush(queue, (cost+math.dist(p, end)/cfg.MAX_SPEED, cost, j))
    return Plan((), tuple(nodes[2:]), direct, "no route")


@dataclass(frozen=True)
class Leg:
    """以 heading 平移，抵达段末停稳后转到 final。"""
    route: Plan
    heading: float
    final: float


def _travel(leg):
    points = leg.route.path
    return sum(_cost(a,b,leg.heading) for a,b in zip(points,points[1:]))


def _pivots(a, b):
    # 发车区/贴墙目标投影至可整圈回转的内区，补充沿线和棋堆两侧的转向点。
    def inset(p):
        return max(-1.24,min(1.24,p[0])), max(-.74,min(.74,p[1]))

    yield inset(a)
    yield inset(b)
    for t in (.2, .8, .5, .35, .65):
        yield inset((a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])))
    for x in (-.6,.6):
        for y in (-.6,.6):
            yield x,y


def plan_pose(world, pose, goal):
    """确定性比较终点转、起点转和中途转。纯转向指令禁止移车。"""
    x, y, yaw = map(float, pose)
    gx, gy, final = map(float, goal)
    a, b = (x,y), (gx,gy)
    normal = plan(world, pose, goal)
    first = Leg(normal, yaw, final)
    if (math.dist(a,b) < .001 or abs(math.remainder(final-yaw, 2*math.pi)) < .003
            or world.at(a,yaw) is not None or world.at(b,final) is not None):
        return (first,)
    options = []
    if normal.path:
        options.append((first,))
    if world.spin(a,yaw,final) is None:
        after = plan(world, (*a,final),goal)
        if after.path:
            options.append((Leg(Plan((a,a)),yaw,final), Leg(after,final,final)))

    # 所有方案转角相同。中途停车增加一次衔接开销，先比较无需额外搜索的候选。
    fallback = []
    for p in dict.fromkeys(_pivots(a,b)):
        if min(math.dist(a,p),math.dist(b,p)) < .035:
            continue
        before = world.sweep(a,p,yaw) is None
        after = world.sweep(p,b,final) is None
        if not before or not after:
            fallback.append((p, before, after))
        elif world.spin(p,yaw,final) is None:
            options.append((Leg(Plan((a,p)),yaw,final),Leg(Plan((p,b)),final,final)))

    # 两端都不能转且直线无法到达时，对少量安全转向点分别搜索两侧可视图。
    if not options:
        fallback.sort(key=lambda item: (2-int(item[1])-int(item[2]),
                      math.dist(a,item[0])+math.dist(item[0],b)))
        attempts = 0
        for p, before, after in fallback:
            if world.spin(p,yaw,final) is not None:
                continue
            attempts += 1
            left = Plan((a,p)) if before else plan(world,pose,(*p,yaw))
            right = Plan((p,b)) if after else plan(world,(*p,final),goal)
            if left.path and right.path:
                options.append((Leg(left,yaw,final), Leg(right,final,final)))
            if attempts >= 3:
                break
    def cost(legs):
        return sum(map(_travel,legs)) + (.2 if len(legs)>1 else 0.)
    return min(options, key=cost, default=(first,))
