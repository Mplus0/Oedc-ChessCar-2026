"""P10.2 由门内落点反推车心。所有入门深度均沿己门法向计算。"""
from dataclasses import dataclass
import math

from geometry import World, RADIUS, ENVELOPE, corners, rotate, fits


@dataclass(frozen=True)
class Lane:
    entry: tuple
    end: tuple
    yaw: float
    home: int
    cargo: frozenset
    mode: str = "rear"
    entry_yaw: float | None = None
    push_side: int = 0  # 仅 wing 模式非零：+1 左翼(+vy推)，-1 右翼(-vy推)
    compact: bool = False  # True 表示允许向底墙方向直推压实门内已有棋子

    @property
    def approach_yaw(self):
        return self.yaw if self.entry_yaw is None else self.entry_yaw

    def along(self, p):
        return rotate((p[0]-self.entry[0],p[1]-self.entry[1]),-self.yaw)

    def point(self, distance):
        dx,dy = rotate((distance,0.),self.yaw)
        return self.entry[0]+dx,self.entry[1]+dy

    def limit(self, depth):
        # 车心深度上限同时考虑两翼和多排最前棋缘，底墙预留制动余量。
        if self.mode == "wing":
            return min(self.home*self.end[0], 1.5-.032-.146-max(2*RADIUS, depth))
        if self.mode == "sideline":
            return self.push_side * self.end[1]
        c,s = abs(math.cos(self.yaw)),abs(math.sin(self.yaw))
        reach = max(.19*c+.146*s, (.09+depth)*c+.142*s)
        return min(self.home*self.end[0],1.5-.032-reach)


def _front_depth(point, yaw, home):
    return home*point[0] + max(home*rotate(p,yaw)[0] for p in corners(ENVELOPE))


def _occupied(obs, home, targets):
    return [p for p in obs.pieces if home*p.x > 1.1335 and abs(p.y)<.267
            and p.id not in targets]


def lanes(obs, targets):
    home = 1 if obs.team=="white" else -1
    group = [p for p in obs.pieces if p.id in targets]
    if not group:
        return []
    cx = sum(p.x for p in group)/len(group)
    cy = sum(p.y for p in group)/len(group)
    all_pieces = World((p.x,p.y) for p in obs.pieces)
    occupied = _occupied(obs, home, targets)
    keep = World((p.x,p.y) for p in occupied)
    strict_opts, single_edge_opts, compact_opts, edge_opts = [], [], [], []
    # 常规通道优先保证整铲落入球门内且目标居中；无空道时再回退边带或向底墙直推压实。
    inner_slots = (max(-.14,min(.14,cy)), 0., home*.13, -home*.13, .07*home, -.07*home)
    outer_slots = (home*.19, -home*.19, home*.23, -home*.23, home*.25, -home*.25)
    for is_outer, slot in ([(False, s) for s in dict.fromkeys(inner_slots)]
                           + [(True, s) for s in outer_slots]):
        yaw = math.atan2(slot-cy, home*1.28-cx)
        if abs(math.cos(yaw)) < .68 or math.cos(yaw)*home <= 0:
            continue
        uv = {p.id:rotate((p.x-cx,p.y-cy),-yaw) for p in obs.pieces}
        mid = (min(uv[i][1] for i in targets)+max(uv[i][1] for i in targets))/2
        t_span = max(uv[i][0] for i in targets)-min(uv[i][0] for i in targets)
        offsets = ((mid,mid-.045,mid+.045,mid-.09,mid+.09,mid-.102,mid+.102)
                   if is_outer else (mid,mid-.045,mid+.045,mid-.09,mid+.09))
        for offset in offsets:
            if any(abs(uv[i][1]-offset) > .142-RADIUS-.001 for i in targets):
                continue
            def point(s):
                dx,dy = rotate((s,offset),yaw)
                return cx+dx,cy+dy
            start = min(uv[i][0] for i in targets)-.26
            # 密堆中从外缘切入，避免把绕背位姿放进棋堆。
            while start > -3.:
                entry = point(start)
                hit = all_pieces.at(entry,yaw)
                if hit is None or hit < 0:
                    break
                start = min(start-.04,uv[obs.pieces[hit].id][0]-.26)
            if hit is not None:
                continue
            depths = (1.16,1.11,1.07,1.04) if is_outer else (1.16,1.11,1.07)
            for depth in depths:
                end = point((home*depth-point(0.)[0])/math.cos(yaw))
                if not fits(*end,yaw,.025):
                    continue
                touched_occ = keep.sweep(entry,end,yaw) is not None
                lane = Lane(entry,end,yaw,home,frozenset())
                length = lane.along(end)[0]
                if length < .10:
                    continue
                cargo = frozenset(obs.pieces[j].id for j in all_pieces.hits(entry,end,yaw) if j>=0)
                if not targets <= cargo:
                    continue
                # 仅将铲槽内宽范围内的受扫棋计为随车货物；侧翼外缘擦过的棋不假定被带走。
                in_swath = frozenset(i for i in cargo if abs(uv[i][1]-offset) < .142)
                est_depth = max(2*RADIUS, t_span+2*RADIUS,
                                min(.28, 2*RADIUS*math.ceil(max(1,len(in_swath))/4)))
                stop_x = lane.limit(est_depth)
                stop_len = (stop_x-home*entry[0])/abs(math.cos(yaw))
                if stop_len < .10:
                    continue
                front = lane.point(stop_len+.1235)
                # 预检单排落点及多棋推拥时整铲宽度的横向门线余量，防侧边压线。
                if any(home*(front[0]-math.sin(yaw)*(uv[i][1]-offset)) < 1.145
                       or abs(front[1]+math.cos(yaw)*(uv[i][1]-offset)) > (.252 if is_outer else .25)
                       for i in targets):
                    continue
                # 预检多排受推货物前端是否会触及已有门内占位棋。
                stop_pt = lane.point(stop_len)
                front_occ = any(0. < rotate((p.x-stop_pt[0],p.y-stop_pt[1]),-yaw)[0] < .09+max(.10,est_depth)+RADIUS+.015
                                and abs(rotate((p.x-stop_pt[0],p.y-stop_pt[1]),-yaw)[1]) < .146+RADIUS+.012
                                for p in occupied)
                is_compact = touched_occ or front_occ
                if is_compact:
                    # 压实直推仅允许小角度、整铲居于门内，向底墙压实而不向侧线挤出已有棋。
                    if is_outer or abs(math.sin(yaw)) > .32:
                        continue
                    if abs(front[1])+(.142-RADIUS)*abs(math.cos(yaw)) > .262:
                        continue
                    occ_in_lane = [p for p in occupied if abs(uv[p.id][1]-offset) < .146+RADIUS]
                    compact_depth = min(.24, est_depth + .04*len(occ_in_lane))
                    c_stop_x = lane.limit(compact_depth)
                    c_len = (c_stop_x-home*entry[0])/abs(math.cos(yaw))
                    c_front = lane.point(c_len+.1235)
                    if c_len < .10 or home*c_front[0] < 1.145:
                        continue
                # 退路预检：仅检查非随车货物及围墙，确保纯负纵移可将铲翼完整退出门线。
                retreat_dist = max(0., (_front_depth(end,yaw,home)-1.055)/abs(math.cos(yaw)))
                retreat_end = lane.point(length-retreat_dist)
                if not fits(*retreat_end,yaw):
                    continue
                rear_obs = [p for p in obs.pieces if p.id not in in_swath
                            and (abs(uv[p.id][1]-offset) < .146+RADIUS
                                 or (home*p.x > 1.1-RADIUS and abs(p.y) < .3+RADIUS))]
                if World([(p.x,p.y) for p in rear_obs], gap=.005).sweep(end,retreat_end,yaw) is not None:
                    continue
                cost = length + .35*math.dist(entry,(obs.x,obs.y)) + .1*len(cargo-targets)
                cost += 2*abs(offset-mid)+abs(math.sin(yaw))+1.5*(1.16-depth)
                cost += 2.5*max(0., abs(front[1])-.14)
                if is_compact:
                    cost += .35*len(occ_in_lane)
                    compact_opts.append((cost,Lane(entry,end,yaw,home,cargo,compact=True)))
                else:
                    full_inside = not is_outer and abs(front[1])+(.142-RADIUS)*abs(math.cos(yaw)) <= .262
                    if full_inside:
                        strict_opts.append((cost,Lane(entry,end,yaw,home,cargo)))
                    elif (len(in_swath) == 1 and all(
                            abs(front[1]+math.cos(yaw)*(uv[i][1]-offset)) <= .235 for i in targets)):
                        single_edge_opts.append((cost,Lane(entry,end,yaw,home,cargo)))
                    else:
                        edge_opts.append((cost,Lane(entry,end,yaw,home,cargo)))
                break
    options = strict_opts or single_edge_opts or compact_opts or edge_opts
    if not options:
        return sideline_lanes(obs, targets)
    return [lane for _,lane in sorted(options,key=lambda item:item[0])]


def sideline_lanes(obs, targets):
    """压侧线/门侧外缘棋子向球门内部（±Y→0）直推入框通道。"""
    home = 1 if obs.team=="white" else -1
    group = [p for p in obs.pieces if p.id in targets]
    if not group:
        return []
    cx = sum(p.x for p in group)/len(group)
    cy = sum(p.y for p in group)/len(group)
    if home*cx < 1.06 or not (.24 < abs(cy) < .62):
        return []
    side = 1 if cy > 0 else -1
    yaw = -side * math.pi / 2
    all_pieces = World((p.x,p.y) for p in obs.pieces)
    options = []
    # 在不触碰底墙 (1.5 - 0.146 - 0.025 = 1.329) 的前提下对准目标 X。
    base_x = home * min(1.325, max(1.16, home*cx))
    for dx in (0., -.045*home, .045*home, -.085*home, .085*home):
        car_x = base_x + dx
        if abs(car_x) > 1.328:
            continue
        if any(abs(p.x - car_x) > .142 - RADIUS - .002 for p in group):
            continue
        start_y = side * (max(abs(p.y) for p in group) + .26)
        hit = None
        for _ in range(10):
            entry = (car_x, start_y)
            hit = all_pieces.at(entry, yaw)
            if hit is None or hit < 0:
                break
            start_y += side * .045
        if hit is not None:
            continue
        # 将棋心推至 |y|=0.18（距离 0.2665 边线留足 8 cm 余量），推面止于 |y|=0.2135。
        end = (car_x, side * (.18 + .1235))
        if not fits(*end, yaw, .025) or side*(entry[1]-end[1]) < .08:
            continue
        cargo = frozenset(obs.pieces[j].id for j in all_pieces.hits(entry, end, yaw) if j>=0)
        if not targets <= cargo:
            continue
        # 退路预检：沿 +side*Y 纯负纵移退出门侧线（翼尖离开 |y|=0.335）。
        retreat_end = (car_x, side * (.335 + .19))
        if not fits(*retreat_end, yaw):
            continue
        non_cargo = [p for p in obs.pieces if p.id not in cargo]
        if World([(p.x,p.y) for p in non_cargo], gap=.005).sweep(end, retreat_end, yaw) is not None:
            continue
        cost = abs(entry[1]-end[1]) + .35*math.dist(entry,(obs.x,obs.y)) + 2*abs(dx)
        options.append((cost, Lane(entry, end, yaw, home, cargo, "sideline", yaw, side, compact=True)))
    return [lane for _,lane in sorted(options,key=lambda item:item[0])]


def strafe_lanes(obs, targets):
    """P10.6 横移对准：优先沿当前大致朝向己门的航向锁头横移入位，减少原地调头。"""
    home = 1 if obs.team=="white" else -1
    base = lanes(obs, targets)
    group = [p for p in obs.pieces if p.id in targets]
    if not group:
        return []
    out = []
    # 若当前车头已大致朝向己门，优先尝试保持当前航向直推（零转向横移对准）。
    if math.cos(obs.yaw)*home > .75:
        cx = sum(p.x for p in group)/len(group)
        cy = sum(p.y for p in group)/len(group)
        yaw = obs.yaw
        all_pieces = World((p.x,p.y) for p in obs.pieces)
        occupied = _occupied(obs, home, targets)
        keep = World((p.x,p.y) for p in occupied)
        uv = {p.id:rotate((p.x-cx,p.y-cy),-yaw) for p in obs.pieces}
        mid = (min(uv[i][1] for i in targets)+max(uv[i][1] for i in targets))/2
        t_span = max(uv[i][0] for i in targets)-min(uv[i][0] for i in targets)
        for offset in (mid,mid-.045,mid+.045,mid-.09,mid+.09):
            if any(abs(uv[i][1]-offset) > .142-RADIUS-.001 for i in targets):
                continue
            def point(s):
                dx,dy = rotate((s,offset),yaw)
                return cx+dx,cy+dy
            start = min(uv[i][0] for i in targets)-.26
            while start > -3.:
                entry = point(start)
                hit = all_pieces.at(entry,yaw)
                if hit is None or hit < 0:
                    break
                start = min(start-.04,uv[obs.pieces[hit].id][0]-.26)
            if hit is not None:
                continue
            for depth in (1.16,1.11,1.07):
                end = point((home*depth-point(0.)[0])/math.cos(yaw))
                if not fits(*end,yaw,.025) or keep.sweep(entry,end,yaw) is not None:
                    continue
                lane = Lane(entry,end,yaw,home,frozenset(),"strafe")
                length = lane.along(end)[0]
                if length < .10:
                    continue
                cargo = frozenset(obs.pieces[j].id for j in all_pieces.hits(entry,end,yaw) if j>=0)
                if not targets <= cargo:
                    continue
                in_swath = frozenset(i for i in cargo if abs(uv[i][1]-offset) < .142)
                est_depth = max(2*RADIUS, t_span+2*RADIUS,
                                min(.28, 2*RADIUS*math.ceil(max(1,len(in_swath))/4)))
                stop_x = lane.limit(est_depth)
                stop_len = (stop_x-home*entry[0])/abs(math.cos(yaw))
                if stop_len < .10:
                    continue
                front = lane.point(stop_len+.1235)
                if any(home*(front[0]-math.sin(yaw)*(uv[i][1]-offset)) < 1.145
                       or abs(front[1]+math.cos(yaw)*(uv[i][1]-offset)) > .25
                       for i in targets):
                    continue
                if len(in_swath) > 1 and abs(front[1])+(.142-RADIUS)*abs(math.cos(yaw)) > .262:
                    continue
                stop_pt = lane.point(stop_len)
                if any(0. < rotate((p.x-stop_pt[0],p.y-stop_pt[1]),-yaw)[0] < .09+max(.10,est_depth)+RADIUS+.015
                       and abs(rotate((p.x-stop_pt[0],p.y-stop_pt[1]),-yaw)[1]) < .146+RADIUS+.012
                       for p in occupied):
                    continue
                retreat_dist = max(0., (_front_depth(end,yaw,home)-1.055)/abs(math.cos(yaw)))
                retreat_end = lane.point(length-retreat_dist)
                if not fits(*retreat_end,yaw):
                    continue
                rear_obs = [p for p in obs.pieces if p.id not in in_swath
                            and (abs(uv[p.id][1]-offset) < .146+RADIUS
                                 or (home*p.x > 1.1-RADIUS and abs(p.y) < .3+RADIUS))]
                if World([(p.x,p.y) for p in rear_obs], gap=.005).sweep(end,retreat_end,yaw) is not None:
                    continue
                out.append(Lane(entry,end,yaw,home,cargo,"strafe"))
                break
    # 补充与当前航向夹角最小的常规走廊，统一标记为 strafe。
    base.sort(key=lambda l: abs(math.atan2(math.sin(l.yaw-obs.yaw),math.cos(l.yaw-obs.yaw)))
              + .4*math.dist(l.entry,(obs.x,obs.y)))
    for l in base:
        out.append(Lane(l.entry,l.end,l.yaw,l.home,l.cargo,"strafe",compact=l.compact))
    return out


def oblique_lanes(obs, targets):
    """P10.6 斜向切入：以偏角与偏心铲口切入兜棋，入铲后再平缓回正至推运走廊。"""
    base = lanes(obs, targets)
    if not base:
        return []
    group = [p for p in obs.pieces if p.id in targets]
    cx = sum(p.x for p in group)/len(group)
    cy = sum(p.y for p in group)/len(group)
    all_pieces = World((p.x,p.y) for p in obs.pieces)
    options = []
    for l in base[:6]:
        # 优先朝向当前车位一侧偏转 18°～28°，缩短绕背路程并从铲口偏左/偏右兜入。
        for deg in (22, -22, 16, -16, 28, -28):
            eyaw = math.atan2(math.sin(l.yaw+math.radians(deg)), math.cos(l.yaw+math.radians(deg)))
            if math.cos(eyaw)*l.home <= .55:
                continue
            uv = {p.id:rotate((p.x-cx,p.y-cy),-eyaw) for p in obs.pieces}
            mid = (min(uv[i][1] for i in targets)+max(uv[i][1] for i in targets))/2
            for side_shift in (.035, -.035, 0.):
                offset = mid + side_shift
                if any(abs(uv[i][1]-offset) > .142-RADIUS-.005 for i in targets):
                    continue
                def pt(s):
                    dx,dy = rotate((s,offset),eyaw)
                    return cx+dx,cy+dy
                start = min(uv[i][0] for i in targets)-.25
                while start > -2.5:
                    entry = pt(start)
                    hit = all_pieces.at(entry,eyaw)
                    if hit is None or hit < 0:
                        break
                    start = min(start-.04, uv[obs.pieces[hit].id][0]-.25)
                if hit is not None:
                    continue
                # 确保切入后在目标处有足够的转向与推运余量（离门线仍有距离）。
                if l.home*cx > .92:
                    continue
                capture_pt = pt(max(uv[i][0] for i in targets)-.12)
                if not fits(*capture_pt,l.yaw,.03):
                    continue
                cost = math.dist(entry,(obs.x,obs.y)) + .25*abs(math.atan2(math.sin(eyaw-obs.yaw),math.cos(eyaw-obs.yaw)))
                options.append((cost, Lane(entry,l.end,l.yaw,l.home,l.cargo,"oblique",eyaw,compact=l.compact)))
                break
    return [lane for _,lane in sorted(options,key=lambda item:item[0])]


def wing_lanes(obs, targets):
    """P10.6 侧翼直接推棋：车身平行门线，以 100 mm 侧翼外侧纯横移将门前/压线棋短距推入己门。"""
    home = 1 if obs.team=="white" else -1
    group = [p for p in obs.pieces if p.id in targets]
    if not group:
        return []
    # 侧翼外侧有效推宽 100 mm，仅适合门前短距、横向跨度小的散棋/压线棋。
    xs = [p.x for p in group]
    ys = [p.y for p in group]
    if max(ys)-min(ys) > .08 or max(xs)-min(xs) > .08:
        return []
    cx = sum(xs)/len(xs)
    cy = sum(ys)/len(ys)
    if home*cx < .50 or abs(cy) > .245:
        return []
    all_pieces = World((p.x,p.y) for p in obs.pieces)
    occupied = _occupied(obs, home, targets)
    keep = World((p.x,p.y) for p in occupied)
    options = []
    # push_side=+1 用左翼(+vy)推向己门，push_side=-1 用右翼(-vy)推向己门。
    for push_side in (1, -1):
        yaw = -home * push_side * math.pi / 2
        # 侧翼 x_body ∈ [0.09, 0.19]，中心 x_body=0.14 对齐目标 y。
        sy = 1. if yaw > 0 else -1.
        car_y = cy - .14*sy
        entry_x = home*(home*min(xs, key=lambda v: home*v) - (.146+RADIUS+.04))
        # 若切入位碰到其他棋，向场心后撤一小步。
        for _ in range(8):
            entry = (entry_x, car_y)
            hit = all_pieces.at(entry, yaw)
            if hit is None or hit < 0:
                break
            entry_x -= home*.045
        if hit is not None:
            continue
        # 目标棋心推进至 1.195（过门线 1.1335 约 6 cm），车身仅小幅探入门区。
        for target_depth in (1.20, 1.175):
            end_x = home*(target_depth - .146 - RADIUS)
            if home*(end_x - entry_x) < .05:
                continue
            end = (end_x, car_y)
            if not fits(*end, yaw, .025) or keep.sweep(entry, end, yaw) is not None:
                continue
            # 检查推动目标后不会撞到门内已有占位棋。
            if any(home*(p.x - home*target_depth) < 2*RADIUS+.015
                   and home*p.x > home*cx - .02 and abs(p.y-cy) < 2*RADIUS+.02
                   for p in occupied):
                continue
            # 预检撤离（反向纯横移至侧翼外沿退至 1.055 外）。
            retreat_x = home*(1.055 - .146)
            retreat_end = (retreat_x, car_y)
            if not fits(*retreat_end, yaw):
                continue
            cargo = frozenset(obs.pieces[j].id for j in all_pieces.hits(entry, end, yaw) if j>=0)
            if not targets <= cargo:
                continue
            non_cargo = [p for p in obs.pieces if p.id not in cargo]
            if World([(p.x,p.y) for p in non_cargo], gap=.005).sweep(end, retreat_end, yaw) is not None:
                continue
            cost = abs(end_x-entry_x) + .35*math.dist(entry,(obs.x,obs.y))
            cost += .2*abs(math.atan2(math.sin(yaw-obs.yaw),math.cos(yaw-obs.yaw)))
            options.append((cost, Lane(entry, end, yaw, home, cargo, "wing", yaw, push_side)))
            break
    return [lane for _,lane in sorted(options,key=lambda item:item[0])]


def lanes_for(obs, targets, mode="rear"):
    if mode in ("rear", "pickup"):
        return lanes(obs, targets)
    if mode == "strafe":
        return strafe_lanes(obs, targets)
    if mode == "oblique":
        return oblique_lanes(obs, targets)
    if mode == "wing":
        return wing_lanes(obs, targets)
    if mode == "sideline":
        return sideline_lanes(obs, targets)
    raise ValueError(f"未知收集模式: {mode}")
