"""P9 空车航向随弧长变化。路径、预测和动态复核共用偏心车体扫掠。"""
from dataclasses import dataclass
import math

import config as cfg
from geometry import REACH, wrap


def sweep_pose(world, a, b, yaw, end):
    # 车心沿线段移动，航向单调变化。任意车体点相对中间角的位移不超过此弦长。
    delta = wrap(end-yaw)
    pad = 2*REACH*math.sin(abs(delta)/4)
    return world.sweep(a, b, yaw+delta/2, pad)


@dataclass(frozen=True)
class Turn:
    yaw: float
    delta: float
    start: float
    end: float

    def sample(self, s):
        length = self.end-self.start
        t = min(1., max(0., (s-self.start)/length))
        return (self.yaw+self.delta*t*t*(3-2*t),
                self.delta*6*t*(1-t)/length)

    def request(self, s, yaw, speed):
        # 以速度前馈补偿底盘角速度一阶滞后，位置反馈修正累计偏差。
        target, _ = self.sample(s)
        _, slope = self.sample(s + speed*cfg.YAW_TAU)
        error = wrap(target-yaw)
        if not slope and abs(error) < math.radians(.12):
            return 0.
        return speed*slope + 8*error

    def clear(self, world, ref, progress, p, yaw):
        # 同时在折线顶点和转角细分点切段，确保每段都覆盖完整平移和转角。
        n = math.ceil(abs(self.delta)/math.radians(2)*1.5)
        cuts = set(ref.s)
        cuts.update(self.start+(self.end-self.start)*i/n for i in range(n+1))
        for s in sorted(cuts):
            if s <= progress:
                continue
            q = ref.sample(s)[0]
            angle = self.sample(s)[0]
            if sweep_pose(world,p,q,yaw,angle) is not None:
                return False
            p, yaw = q, angle
        return True

    def speed(self, s):
        # 在转向区给角速度、角加速度和麦轮联合轮速留余量，入段前留制动距离。
        length = self.end-self.start
        slope = 1.5*abs(self.delta)/length
        curvature = 6*abs(self.delta)/length**2
        limit = min(.91*cfg.MAX_TURN/slope, math.sqrt(.8*cfg.TURN_ACCEL/curvature),
                    cfg.DRIVE_BUDGET/(math.sqrt(2)+cfg.ARM*slope))
        outside = max(0., self.start-s, s-self.end)
        return math.sqrt(limit**2 + 2*.8*cfg.ACCEL*outside)


def schedule(world, ref, yaw, final):
    delta = wrap(final-yaw)
    length = ref.length
    if abs(delta) < math.radians(1) or length < .18:
        return None
    # 优先铺开转向，贴墙时缩进，绕棋时尝试在进入或离开窄道的一侧完成。
    tail = min(.11, length*.18)
    for left,right in ((0,1),(.12,1),(0,.88),(.12,.88),(.25,.75),
                       (0,.55),(.45,1),(0,.32),(.68,1)):
        turn = Turn(yaw,delta,length*left,min(length-tail,length*right))
        if turn.end-turn.start < max(.14,.12*abs(delta)):
            continue
        if turn.clear(world,ref,0.,ref.points[0],yaw):
            return turn
    return None
