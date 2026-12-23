"""P10.3/P10.6 指定棋群的多种收集切入接近。接近阶段始终保护目标和门内占位。"""
from contact import Board
from delivery import lanes_for
from geometry import World


class ApproachBoard(Board):
    def candidates(self, pose, goal):
        fixed = self.targets | {p.id for p in self.pieces.values()
                                if self.home*p.x>1.1 and abs(p.y)<.3}
        seen = set()
        for ids in super().candidates(pose,goal):
            clean = ids - fixed
            if (not ids or clean) and clean not in seen:
                seen.add(clean)
                yield clean


def approach(obs, targets, motion, golden, contact, mode="rear"):
    candidates = lanes_for(obs, targets, mode)
    strict = World((p.x,p.y) for p in obs.pieces)
    if not contact:
        for lane in candidates[:8]:
            if motion.start((obs.x,obs.y,obs.yaw),obs.time,*lane.entry,lane.approach_yaw,world=strict):
                return lane, False
        return None, False
    board = ApproachBoard(obs, golden, targets)
    # 优先选择无碰撞或仅轻触少量散棋（≤2枚）的快速路线；避免在接近阶段钻入大堆被限速超时。
    for max_touch in (2, 32):
        for lane in candidates[:8]:
            if motion.start((obs.x,obs.y,obs.yaw),obs.time,*lane.entry,lane.approach_yaw,world=board):
                if len(motion.allowed) <= max_touch:
                    return lane, bool(motion.allowed)
                motion.cancel()
        if max_touch == 2:
            for lane in candidates[:8]:
                if motion.start((obs.x,obs.y,obs.yaw),obs.time,*lane.entry,lane.approach_yaw,world=strict):
                    return lane, False
    return None, False
