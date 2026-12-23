"""折线转角圆滑化及弧长速度上限。空间不足时保留停车点。"""
from bisect import bisect_right
import math

import config as cfg
from geometry import rotate


def unit(a, b):
    length = math.dist(a, b)
    return (b[0]-a[0])/length, (b[1]-a[1])/length


def blend(a, b, c, world, yaw):
    """对二次 Bézier 分段。用解析弦偏差扩大每段扫掠区域。"""
    ux, uy = unit(a, b)
    vx, vy = unit(b, c)
    if ux*vx+uy*vy < -.94:
        return ()
    cut = min(cfg.BLEND_DISTANCE, .45*math.dist(a, b), .45*math.dist(b, c))
    while cut >= .025:
        n = max(6, math.ceil(2*cut/.032))
        curve = []
        for i in range(n+1):
            t = i/n
            curve.append((b[0]+cut*(vx*t*t-ux*(1-t)**2),
                          b[1]+cut*(vy*t*t-uy*(1-t)**2)))
        pad = cut*math.hypot(vx-ux, vy-uy)/(4*n*n)
        if all(world.sweep(p, q, yaw, pad) is None for p,q in zip(curve, curve[1:])):
            return curve
        cut *= .7
    return ()


def sections(path, world, yaw):
    points = [path[0]]
    for a,b,c in zip(path, path[1:], path[2:]):
        rounded = blend(a, b, c, world, yaw)
        if rounded:
            points.extend(rounded)
        else:
            yield Profile(points+[b], yaw)
            points = [b]
    yield Profile(points+[path[-1]], yaw)


class Profile:
    def __init__(self, points, yaw):
        self.points = points
        self.s = [0.]
        self.dirs = []
        caps = [cfg.MAX_SPEED**2]*len(points)
        for i, (p,q) in enumerate(zip(points, points[1:])):
            u = unit(p,q)
            self.dirs.append(u)
            self.s.append(self.s[-1]+math.dist(p,q))
            x,y = rotate(u,-yaw)
            cap = (cfg.DRIVE_BUDGET/(abs(x)+abs(y)))**2
            caps[i] = min(caps[i], cap)
            caps[i+1] = min(caps[i+1], cap)
        self.length = self.s[-1]
        for i in range(1, len(points)-1):
            a,b = self.dirs[i-1:i+1]
            k = 2*abs(a[0]*b[1]-a[1]*b[0])/math.dist(points[i-1],points[i+1])
            if k > 1e-6:
                caps[i] = min(caps[i], cfg.LATERAL_ACCEL/k)
        # 细分长直线的速度计算由 sample 完成，避免两端限速压低整条直线。
        caps[-1] = 0.
        for i in reversed(range(len(points)-1)):
            caps[i] = min(caps[i], caps[i+1]+2*cfg.BRAKE*.78*(self.s[i+1]-self.s[i]))
        for i in range(1,len(points)):
            caps[i] = min(caps[i], caps[i-1]+2*cfg.ACCEL*.85*(self.s[i]-self.s[i-1]))
        self.caps = caps

    def project(self, p, previous):
        # 沿当前路径邻域投影，避免近距离折返时跳段。
        best, progress = math.inf, previous
        for i in range(max(0,bisect_right(self.s,previous-.045)-1), len(self.dirs)):
            if self.s[i] > previous+.14:
                break
            x,y = self.points[i]
            u,v = self.dirs[i]
            dx,dy = p[0]-x,p[1]-y
            ds = min(self.s[i+1]-self.s[i], max(0.,dx*u+dy*v))
            err = math.hypot(dx-u*ds, dy-v*ds)
            if err < best:
                best, progress = err, self.s[i]+ds
        return progress, best

    def sample(self, s):
        s = min(self.length, max(0.,s))
        i = min(len(self.dirs)-1, bisect_right(self.s,s)-1)
        u,v = self.dirs[i]
        x,y = self.points[i]
        ds = s-self.s[i]
        max2 = min(cfg.MAX_SPEED**2, self.caps[i]+2*cfg.ACCEL*.85*ds,
                   self.caps[i+1]+2*cfg.BRAKE*.78*(self.s[i+1]-s))
        return (x+u*ds, y+v*ds), math.sqrt(max2)
