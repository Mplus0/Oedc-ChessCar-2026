"""0° 正装的车体级等效模型。分开模拟主机 50 Hz 限速和板端航向保持。"""
import math

import config as cfg
from geometry import wrap

STOP = (0., 0., 0.)


def wheel_load(vx, vy, wz):
    return abs(vx) + abs(vy) + cfg.ARM * abs(wz)


def limit(vx, vy, wz):
    """保持指令比例，同时满足合速度、角速度与轮速预算。"""
    factor = max(1., math.hypot(vx, vy)/cfg.MAX_SPEED,
                 abs(wz)/cfg.MAX_TURN, wheel_load(vx, vy, wz)/cfg.DRIVE_BUDGET)
    return vx/factor, vy/factor, wz/factor


def ramp(previous, request, dt):
    """沿可行速度之间的线段插值。反向先刹至零，避免各轴单独裁剪破坏联合预算。"""
    x, y, w = previous
    tx, ty, tw = limit(*request)
    if x*tx + y*ty < 0:
        tx = ty = 0.
    if w*tw < 0:
        tw = 0.
    a = cfg.BRAKE if math.hypot(tx, ty) < math.hypot(x, y) else cfg.ACCEL
    b = cfg.TURN_BRAKE if abs(tw) < abs(w) else cfg.TURN_ACCEL
    dx, dy, dw = tx-x, ty-y, tw-w
    steps = max(1., math.hypot(dx, dy)/(a*dt), abs(dw)/(b*dt))
    if steps == 1.:
        return tx, ty, tw
    return x+dx/steps, y+dy/steps, w+dw/steps


class Drive:
    def __init__(self, yaw):
        self.sent = STOP
        self.heading = yaw

    def cut(self):
        """立即清除旧速度和航向目标，禁止停机后回转追旧方向。"""
        self.sent = STOP
        self.heading = None

    def update(self, request, dt, yaw):
        self.sent = ramp(self.sent, request, dt)
        if self.sent[2] != 0.:
            self.heading = None
        elif self.heading is None:
            self.heading = float(yaw)

    def servo(self, yaw):
        """只用剩余轮速做板端锁头修正，不修改上层发出的零角速度。"""
        vx, vy, wz = self.sent
        if self.heading is not None:
            available = max(0., cfg.WHEEL_SPEED - abs(vx) - abs(vy))
            bound = min(cfg.HOLD_RATE, available / cfg.ARM)
            wz = max(-bound, min(bound, cfg.HOLD_GAIN * wrap(self.heading-yaw)))
        return vx, vy, wz
