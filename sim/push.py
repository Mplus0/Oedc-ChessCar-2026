"""P10.4/P10.6 推运、侧翼直推、顺路补兜与纯直线退门。"""
import math

from contact import gate
from geometry import World, RADIUS, corners, ENVELOPE, fits, rotate


def front_depth(obs, home):
    return home*obs.x + max(home*rotate(p,obs.yaw)[0] for p in corners(ENVELOPE))


def in_goal_mouth(obs, lane):
    if lane.mode == "sideline":
        # 侧线内推：铲翼前端沿 -push_side*Y 进入 |y| < 0.30 门侧线
        return lane.push_side * obs.y - .19 < .30
    return front_depth(obs, lane.home) >= 1.1


def push_command(obs, lane, scoop, collecting, *, depth=None, protected=frozenset()):
    eff_depth = scoop.depth if depth is None else max(scoop.depth, depth)
    if lane.mode == "sideline":
        remaining = lane.push_side * obs.y - lane.limit(eff_depth)
        if remaining <= .004:
            return 0.
        speed = .38 if collecting else .48
        if lane.push_side * obs.y - .19 < .34:
            speed = min(speed, .28)
        return min(speed, max(.06, 4.5*remaining + min(.06, .006*len(scoop.loaded))))
    # 压实通道不因门内多排串联的深度骤增而提前停在门线外；遇实墙顶满由低速堵转平稳退出。
    limit_depth = min(eff_depth, .24) if lane.compact else eff_depth
    stop_x = lane.limit(limit_depth)
    if protected and not lane.compact:
        # 动态走廊复核：非压实通道遇到前方已得分己棋时，在受推棋堆前端触及前提前停稳。
        reach = .09 + max(.10, eff_depth)
        c = abs(math.cos(lane.yaw))
        for p in obs.pieces:
            if p.id not in protected:
                continue
            bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
            if bx > .086 and abs(by) < .146+RADIUS+.012:
                allow = bx - reach - RADIUS - .015
                stop_x = min(stop_x, lane.home*obs.x + allow*c)
    remaining = (stop_x-lane.home*obs.x)/abs(math.cos(lane.yaw))
    if remaining <= .004:
        return 0.
    speed = .38 if collecting else .70
    if len(scoop.loaded)>=3 or eff_depth>.12:
        speed = min(speed,.42)
    if front_depth(obs,lane.home) > .98:
        speed = min(speed, .26 if lane.compact else .34)
    # 预留底盘响应距离。低速持续推拥时补偿滑动阻力。
    return min(speed, max(.06, 4.8*remaining + min(.07,.006*len(scoop.loaded))))


def wing_push_command(obs, lane, protected=frozenset()):
    """P10.6 侧翼直推：沿车体 ±Y 方向纯横移将门前棋短距推入己门。"""
    stop_x = lane.limit(2*RADIUS)
    if protected and not lane.compact:
        for p in obs.pieces:
            if p.id not in protected:
                continue
            bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
            # 侧翼面位于 x_body ∈ [0.09, 0.19], y_body = push_side * 0.146
            if .05 < bx < .23 and by*lane.push_side > .146:
                allow = by*lane.push_side - .146 - 3*RADIUS - .015
                stop_x = min(stop_x, lane.home*obs.x + allow)
    remaining = stop_x - lane.home*obs.x
    if remaining <= .004:
        return 0.
    speed = min(.42, max(.06, 4.5*remaining))
    return lane.push_side * speed


def wing_retreat_command(obs, lane):
    """P10.6 侧翼直推撤离：纯反向横移远离门线，禁止旋转或沿门线平移。"""
    remain = front_depth(obs, lane.home) - 1.055
    if remain <= .003:
        return 0.
    speed = min(.60, 5*remain)
    blockers = []
    for p in obs.pieces:
        bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
        # 仅检查撤离方向一侧（by * push_side <= 0.146），忽略推面一侧刚脱离的棋。
        if by * lane.push_side >= .146:
            continue
        blockers.append((p.x,p.y))
    rear = World(blockers, gap=.005)
    dx, dy = rotate((0., -lane.push_side * remain), obs.yaw)
    if rear.sweep((obs.x,obs.y),(obs.x+dx,obs.y+dy),obs.yaw) is not None:
        return None
    return -lane.push_side * speed


def pickup_lateral(obs, lane, scoop, protected=frozenset()):
    """P10.6 带棋顺路补兜：在距门较远且铲内未满时，小幅锁头横移顺路兜入沿途己棋。"""
    if (lane.mode == "sideline" or front_depth(obs, lane.home) > .82
            or len(scoop.loaded) > 5 or scoop.depth > .15 or not scoop.own):
        return 0., None
    best = None
    c = abs(math.cos(lane.yaw))
    for p in obs.pieces:
        if (p.team != obs.team or p.id in scoop.loaded or p.id in protected
                or p.z >= .016 or gate(p, obs.team) == "inside"):
            continue
        bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
        if not (.18 < bx < .85 and .035 < abs(by) < .24):
            continue
        # 预估横移后目标落点仍留在球门内，不碰门内占位棋与围墙。
        shift_y = math.cos(lane.yaw) * by
        new_end_y = lane.end[1] + shift_y
        if abs(new_end_y) + (.142 - RADIUS) * c > .262:
            continue
        dx, dy = rotate((0., by), obs.yaw)
        if not fits(obs.x+dx, obs.y+dy, obs.yaw, .03):
            continue
        if any(abs(q.y - new_end_y) < .146+RADIUS+.02 and lane.home*q.x > 1.13
               for q in obs.pieces if q.id in protected):
            continue
        score = abs(by) + .35*bx - .03*p.value
        if best is None or score < best[0]:
            best = (score, by, p.id)
    if best is None:
        return 0., None
    _, by, pid = best
    return max(-.15, min(.15, 2.0*by)), pid


def retreat_command(obs, lane):
    if lane.mode == "wing":
        return wing_retreat_command(obs, lane)
    if lane.mode == "sideline":
        # 侧线内推撤离：沿 +push_side*Y 纯负纵移直至铲翼退出门侧线外 35 mm。
        remain = (.335 + .19) - lane.push_side * obs.y
        if remain <= .003:
            return 0.
        speed = min(.60, 5*remain)
        blockers = [(p.x,p.y) for p in obs.pieces
                    if rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)[0] < .09
                    and abs(rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)[1]) < .146+RADIUS-.001]
        rear = World(blockers, gap=.005)
        dx,dy = rotate((-remain,0.),obs.yaw)
        if rear.sweep((obs.x,obs.y),(obs.x+dx,obs.y+dy),obs.yaw) is not None:
            return None
        return -speed
    # 整个铲翼越过门线后再留净距，纯负纵移，拒绝横移脱困。
    remain = (front_depth(obs,lane.home)-1.055)/abs(math.cos(obs.yaw))
    if remain <= .003:
        return 0.
    speed = min(.65,5*remain)
    # 仅检查推面后方（bx < 0.09）的障碍：纯负纵移对 bx >= 0.09 的前方/翼外棋只增距不碰撞。
    # 门外已被侧翼外侧整齐推开的棋（|y_body| >= 0.146+R-1mm）与直退无碰撞，避免误报阻塞。
    blockers = []
    for p in obs.pieces:
        bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
        if bx >= .09:
            continue
        in_goal = lane.home*p.x > 1.1335 and abs(p.y) < .267
        if abs(by) < .146+RADIUS-.001 or in_goal:
            blockers.append((p.x,p.y))
    rear = World(blockers, gap=.005)
    dx,dy = rotate((-remain,0.),obs.yaw)
    if rear.sweep((obs.x,obs.y),(obs.x+dx,obs.y+dy),obs.yaw) is not None:
        return None
    return -speed
