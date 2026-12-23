"""空车滚动预测。每个控制周期重算候选，只执行第一条速度。"""
import math

import config as cfg
from dcar import ramp
from geometry import rotate, World, REACH
from trajectory import sections
from joint import sweep_pose


class LocalPlanner:
    def __init__(self, path, world, yaw):
        self.parts = list(sections(path, world, yaw))
        self.part = 0
        self.progress = 0.
        self.preview = ()
        self.world = world
        self.turn = None
        self.speed_limit = cfg.MAX_SPEED

    @property
    def profile(self):
        return self.parts[self.part]

    def rollout(self, p, v, sent, yaw, scale, look, world, dt, offset=0.):
        ref = self.profile
        s = self.progress
        path = [p]
        omega = self.omega if self.turn else 0.
        cost = 0.
        for i in range(cfg.PREVIEW_STEPS):
            speed = math.hypot(*v)
            # 前瞻方向补偿底盘滞后，并以当前实测速度提前读取制动约束。
            target, _ = ref.sample(s + look + .09*speed)
            _, cap = ref.sample(s + .07*speed)
            cap = min(cap,self.speed_limit)
            dx,dy = target[0]-p[0], target[1]-p[1]
            if offset:
                # 名义候选都受阻时，试探小幅左右偏移，接近终点时收回。
                length = max(math.hypot(dx,dy), 1e-6)
                side = offset*min(1., (ref.length-s)/.25)
                dx,dy = dx-dy/length*side, dy+dx/length*side
            distance = math.hypot(dx,dy)
            gain = min(scale*cap/max(distance,1e-9), 4. if s+look+.09*speed >= ref.length else 20.)
            rate = 0.
            if self.turn:
                gain = min(gain, self.turn.speed(s)/max(distance,1e-9))
                rate = self.turn.request(s,yaw,speed)
            request = (*rotate((gain*dx, gain*dy), -yaw), rate)
            if i == 0:
                first = request
            h = dt if i == 0 else cfg.PREVIEW_DT
            nxt = ramp(sent, request, h)
            # 粗预测段使用平均指令，一阶响应解析积分。
            cmd = nxt[:2] if not i else ((sent[0]+nxt[0])/2, (sent[1]+nxt[1])/2)
            angle = yaw
            if self.turn:
                w = nxt[2] if not i else (sent[2]+nxt[2])/2
                dw = (w-omega)*(1-math.exp(-h/cfg.YAW_TAU))
                angle += h*w-cfg.YAW_TAU*dw
                omega += dw
            ux,uy = rotate(cmd, (yaw+angle)/2)
            tau = cfg.BODY_MASS/cfg.VELOCITY_GAIN
            f = 1-math.exp(-h/tau)
            dvx,dvy = (ux-v[0])*f, (uy-v[1])*f
            q = p[0]+ux*h-tau*dvx, p[1]+uy*h-tau*dvy
            if sweep_pose(world,p,q,yaw,angle) is not None:
                return None
            yaw = angle
            s, error = ref.project(q,s)
            cost += 10*error**2 + .003*math.dist(nxt,sent)**2/h
            sent, p, v = nxt, q, (v[0]+dvx,v[1]+dvy)
            path.append(p)
        return cost-(s-self.progress), first, path

    def command(self, p, v, sent, yaw, dt, omega=0.):
        self.omega = omega
        self.progress, _ = self.profile.project(p, self.progress)
        # 只裁掉预测时域内不可能接触的棋，仍对每段做连续扫掠。
        radius = REACH+self.world.radius+max(cfg.MAX_SPEED,math.hypot(*v))*(
            dt + (cfg.PREVIEW_STEPS-1)*cfg.PREVIEW_DT)
        nearby = World((q for q in self.world.centers if math.dist(q,p) <= radius), gap=.004)
        best = None
        for scale, look in ((1.,.060), (.92,.028), (.72,.018)):
            trial = self.rollout(p, v, sent, yaw, scale, look, nearby, dt)
            if trial and (best is None or trial[0] < best[0]):
                best = trial
        if best is None:
            for offset in (.022, -.022, .045, -.045):
                trial = self.rollout(p, v, sent, yaw, .65, .05, nearby, dt, offset)
                if trial and (best is None or trial[0] < best[0]):
                    best = trial
        if best is None:
            self.preview = ()
            return None
        _, first, self.preview = best
        return first
