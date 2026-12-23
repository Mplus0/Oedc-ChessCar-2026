"""P10.7 单步规则自主选棋与动作方式选择。仅读取观测快照与剩余时间，不读取裁判真值。"""
from dataclasses import dataclass
import math

from collection import approach
from contact import gate
from delivery import lanes_for
from geometry import wrap
from motion import Motion


@dataclass(frozen=True)
class Choice:
    targets: frozenset
    mode: str
    pickup: bool
    score: float
    eta: float


def _estimate_time(obs, lane, golden):
    d_app = math.dist((obs.x, obs.y), lane.entry)
    d_turn = abs(wrap(lane.approach_yaw - obs.yaw))
    t_app = d_app / .62 + d_turn / 1.2 + .8
    d_push = math.dist(lane.entry, lane.end)
    v_push = .36 if len(lane.cargo) >= 3 else (.34 if lane.mode == "wing" else .52)
    t_push = d_push / v_push + (2.4 if lane.mode == "oblique" else .4)
    t_ret = 0. if golden else (.55 if lane.mode in ("wing", "sideline") else .95)
    return t_app + t_push + t_ret


def _candidates(obs, own_pieces, golden):
    """生成有限且确定性的 (targets, mode, pickup) 候选集。"""
    home = 1 if obs.team == "white" else -1
    seen = set()
    facing_home = math.cos(obs.yaw) * home > .70

    def add(ids, mode, pickup=False):
        key = (frozenset(ids), mode, bool(pickup))
        if key not in seen:
            seen.add(key)
            return key
        return None

    items = []
    # 按离己门距离排序（金球完全不读取 piece.value；常规赛高分优先兼顾近距）。
    ordered = sorted(own_pieces, key=lambda p: (
        -home * p.x + .4 * abs(p.y) if golden else (-p.value * .25 - home * p.x * .6)
    ))
    for p in ordered:
        # 0. 门侧压线/侧边外缘己棋优先尝试侧线向内直推入框
        if home * p.x > 1.06 and .24 < abs(p.y) < .62:
            k = add((p.id,), "sideline", False)
            if k:
                items.append(k)
        # 1. 门前短距棋尝试侧翼直推（速度快、不占通道）
        if home * p.x > .55 and abs(p.y) < .245:
            k = add((p.id,), "wing", False)
            if k:
                items.append(k)
        # 2. 单棋正向绕背（常规赛允许顺路补兜）与锁头横移对准
        k = add((p.id,), "rear", not golden)
        if k:
            items.append(k)
        if facing_home:
            k = add((p.id,), "strafe", not golden)
            if k:
                items.append(k)
        # 3. 相邻 2～3 枚同色聚团（兼容中央密堆破堆与多棋收割）
        if not golden:
            near = sorted(
                (q for q in own_pieces if q.id != p.id and math.dist((p.x, p.y), (q.x, q.y)) < .16),
                key=lambda q: math.dist((p.x, p.y), (q.x, q.y)),
            )
            if near:
                cluster = (p.id,) + tuple(q.id for q in near[:2])
                k = add(cluster, "rear", False)
                if k:
                    items.append(k)
        # 4. 少量散棋补充斜向切入候选（仅在目标周围较空旷时使用）
        crowd = sum(1 for q in obs.pieces if q.id != p.id and math.dist((p.x, p.y), (q.x, q.y)) < .20)
        if crowd <= 2:
            k = add((p.id,), "oblique", False)
            if k:
                items.append(k)
    return items


def select(obs, *, golden=False, remaining=120., contact=True, failed=None):
    """选择当前最优可达的 (targets, mode, pickup)。无可行任务返回 None。"""
    home = 1 if obs.team == "white" else -1
    pieces = {p.id: p for p in obs.pieces}
    own_pieces = [p for p in obs.pieces
                  if p.team == obs.team and p.z < .016 and gate(p, obs.team) != "inside"]
    if not own_pieces:
        return None
    goal_fill = sum(1 for p in obs.pieces if home * p.x > 1.1335 and abs(p.y) < .267)
    failed = failed or {}
    scored = []
    for targets, mode, pickup in _candidates(obs, own_pieces, golden):
        # 对近期失败的同一目标/模式做冷却跳过，防止死循环。
        if failed.get((targets, mode), -1e9) > obs.time:
            continue
        if failed.get(targets, -1e9) > obs.time:
            continue
        cands = lanes_for(obs, targets, mode)
        if not cands:
            continue
        lane = cands[0]
        eta = _estimate_time(obs, lane, golden)
        if golden:
            # 金球完全忽略分值，纯粹追求首枚有效己棋最短耗时。
            if eta > remaining + 2.:
                continue
            utility = -eta
        else:
            # 常规赛：按单位时间净收益排序；惩罚大量低分敌棋阻塞己门，仅对顺路高分敌棋（车/将帅）给有限收益。
            own_gain = sum(pieces[i].value for i in lane.cargo
                           if pieces[i].team == obs.team and pieces[i].z < .016
                           and gate(pieces[i], obs.team) != "inside")
            own_gain = max(own_gain, sum(pieces[i].value for i in targets))
            enemy_in = [pieces[i] for i in lane.cargo
                        if pieces[i].team != obs.team and pieces[i].z < .016]
            enemy_high = sum(p.value for p in enemy_in if p.value >= 5)
            clog_w = .55 if goal_fill < 10 else .90
            enemy_net = .10 * enemy_high - clog_w * len(enemy_in)
            edge_bonus = 2.0 if any(gate(pieces[i], obs.team) == "edge"
                                    or (home * pieces[i].x > 1.06 and abs(pieces[i].y) < .55)
                                    for i in targets) else 0.
            crowd_pen = .45 * max(0, len(lane.cargo) - 9)
            time_pen = 1. if eta <= remaining + 1. else .25
            utility = time_pen * (own_gain + edge_bonus + enemy_net - crowd_pen) / max(2.2, eta)
        scored.append(Choice(targets, mode, pickup, utility, eta))
    scored.sort(key=lambda c: (-c.score, c.eta, c.mode, sorted(c.targets)))
    # 仅对排名前 12 的候选做实际路径可达性核验，兼顾决策速度与确定性。
    probe = Motion()
    for choice in scored[:12]:
        lane, _ = approach(obs, choice.targets, probe, golden, contact, choice.mode)
        if lane is not None:
            return choice
    return None
