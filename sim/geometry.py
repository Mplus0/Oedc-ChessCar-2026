"""P1/P2 平面几何。坐标以底板中心为原点，单位 m、rad。"""
import math

RADIUS = .0335
WALL_GAP = .002
PIECE_GAP = .010
ENVELOPE = (-.086, .190, -.146, .146)
# 左、右、下、上，与 arena.model 中实际接触几何一致。
PARTS = ((-.086, .086, -.124, .124), (.086, .090, -.146, .146),
         (.090, .190, .142, .146), (.090, .190, -.146, -.142))
REACH = math.hypot(.190, .146)
WALL = -1


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(p, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    x, y = p
    return c*x-s*y, s*x+c*y


def corners(box):
    l, r, b, t = box
    return ((l, b), (r, b), (r, t), (l, t))


def fits(x, y, yaw, gap=WALL_GAP):
    c, s = math.cos(yaw), math.sin(yaw)
    return all(abs(x+c*u-s*v) < 1.5-gap and abs(y+s*u+c*v) < 1-gap
               for u, v in corners(ENVELOPE))


def _disk_sweep(x, y, dx, dy, box, radius):
    """相对棋心线段与圆角矩形求交。先判两条矩形带，再判四个角圆。"""
    l, r, b, t = box
    x0, x1 = min(x, x+dx), max(x, x+dx)
    y0, y1 = min(y, y+dy), max(y, y+dy)
    if x1 < l-radius or x0 > r+radius or y1 < b-radius or y0 > t+radius:
        return False
    # 分离轴为 x、y 和线段法向。投影以矩形中心为原点。
    cross = abs((2*x-l-r)*dy - (2*y-b-t)*dx)
    span = (r-l)*abs(dy) + (t-b)*abs(dx)
    if (y1 >= b and y0 <= t and cross <= span + 2*radius*abs(dy) or
            x1 >= l and x0 <= r and cross <= span + 2*radius*abs(dx)):
        return True
    length2 = dx*dx + dy*dy
    for u, v in corners(box):
        f = min(1., max(0., ((u-x)*dx+(v-y)*dy)/length2)) if length2 else 0.
        if (x+f*dx-u)**2 + (y+f*dy-v)**2 <= radius**2:
            return True
    return False


class World:
    """一帧障碍快照，棋子序号为输入顺序。None 表示无碰撞，-1 表示围墙。"""
    def __init__(self, centers, gap=PIECE_GAP):
        self.centers = tuple((float(x), float(y)) for x, y in centers)
        self.radius = RADIUS + gap + 1e-12

    def sweep(self, start, end, yaw, extra=0.):
        return next(self.hits(start, end, yaw, extra), None)

    def hits(self, start, end, yaw, extra=0.):
        """按输入顺序枚举本段触及的全部障碍。"""
        if not (fits(*start, yaw, WALL_GAP+extra) and fits(*end, yaw, WALL_GAP+extra)):
            yield WALL
            return
        c, s = math.cos(yaw), math.sin(yaw)
        sx, sy = start
        dx, dy = sx-end[0], sy-end[1]
        du, dv = c*dx+s*dy, c*dy-s*dx
        radius = self.radius + extra
        for i, (x, y) in enumerate(self.centers):
            x, y = x-sx, y-sy
            u, v = c*x+s*y, c*y-s*x
            if _disk_sweep(u, v, du, dv, ENVELOPE, radius) and any(
                    _disk_sweep(u, v, du, dv, box, radius) for box in PARTS):
                yield i

    def at(self, point, yaw, extra=0.):
        return self.sweep(point, point, yaw, extra)

    def spin(self, point, yaw, target):
        """最短角扫掠。半步弦长作为离散角采样之间的保守余量。"""
        delta = wrap(target-yaw)
        if abs(delta) < 1e-10:
            return self.at(point, yaw)
        n = math.ceil(abs(math.degrees(delta)))
        padding = 2*REACH*math.sin(abs(delta)/(4*n))
        near = [(i, p) for i, p in enumerate(self.centers)
                if math.dist(point, p) <= REACH+self.radius+padding]
        if not near and abs(point[0])+REACH < 1.5-WALL_GAP and abs(point[1])+REACH < 1-WALL_GAP:
            return None
        local = World((p for _, p in near), self.radius-RADIUS)
        for j in range(n+1):
            hit = local.at(point, yaw+delta*j/n, padding)
            if hit is not None:
                return WALL if hit == WALL else near[hit][0]
        return None
