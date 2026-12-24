"""P1/P2 平面几何。坐标以底板中心为原点，单位 m、rad。"""
import math
import os
try:
    if os.environ.get("CHESS_GEOMETRY")=="python":raise ImportError
    import _chess_geometry as _native
except ImportError:
    _native=None
from bisect import bisect_left, bisect_right
from contextvars import ContextVar
from functools import wraps

RADIUS = .0335
WALL_GAP = .002
PUSH_WALL_GAP = .012  # 推棋执行入口最小净空；空车定点几何仍保留原余量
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
    # 旋转矩形在场地轴上的投影，保留底板原点到包络中心的偏置。
    l, r, b, t = ENVELOPE
    center, half = (l+r)*.5, (r-l)*.5
    return (abs(x+c*center)+abs(c)*half+abs(s)*t < 1.5-gap and
            abs(y+s*center)+abs(s)*half+abs(c)*t < 1-gap)


def _disk_sweep(x, y, dx, dy, box, radius):
    """相对棋心线段与圆角矩形求交。先判两条矩形带，再判四个角圆。"""
    l, r, b, t = box
    x0, x1 = (x,x+dx) if dx>=0 else (x+dx,x)
    if abs(dy) <= 1.e-14:
        # 同向直推经坐标变换可能留下舍入尾数。距离下界加上尾数仍够时直接判定。
        a = l-x1 if x1<l else x0-r if x0>r else 0.
        h = b-y if y<b else y-t if y>t else 0.
        d2 = a*a+h*h
        if not dy or d2 <= radius*radius:
            return d2 <= radius*radius
        if d2 > (radius+abs(dy))**2:
            return False
    y0, y1 = (y,y+dy) if dy>=0 else (y+dy,y)
    if x1 < l-radius or x0 > r+radius or y1 < b-radius or y0 > t+radius:
        return False
    # 分离轴为 x、y 和线段法向。投影以矩形中心为原点。
    cross = abs((2*x-l-r)*dy - (2*y-b-t)*dx)
    span = (r-l)*abs(dy) + (t-b)*abs(dx)
    if (y1 >= b and y0 <= t and cross <= span + 2*radius*abs(dy) or
            x1 >= l and x0 <= r and cross <= span + 2*radius*abs(dx)):
        return True
    length2 = dx*dx + dy*dy
    # 线段法向上的间距已超过角圆半径时，免算四个端点投影。
    if cross > span and (cross-span)**2 > 4*radius*radius*length2+1.e-15:
        return False
    for u, v in corners(box):
        f = min(1., max(0., ((u-x)*dx+(v-y)*dy)/length2)) if length2 else 0.
        if (x+f*dx-u)**2 + (y+f*dy-v)**2 <= radius**2:
            return True
    return False


_active_batch=ContextVar("chess_geometry_batch", default=None)
_MISS=object()

class _Batch:
    """只在一次上层选路快照内复用精确命中；按原顺序、完整精度和膨胀半径分组。"""
    def __init__(self):self.groups={};self.size=0;self.open=True
    def group(self,points,radius):
        key=(points,radius);g=self.groups.get(key)
        if g is None:
            if len(self.groups)>=512:return None
            g={};self.groups[key]=g
        return g
    def put(self,group,key,value):
        if self.size<12288:group[key]=value;self.size+=1
        return value
    def close(self):
        self.open=False
        for g in self.groups.values():g.clear()
        self.groups.clear()

def batched_geometry(f):
    @wraps(f)
    def bounded(*a,**kw):
        if _active_batch.get() is not None:return f(*a,**kw)
        batch=_Batch();token=_active_batch.set(batch)
        try:return f(*a,**kw)
        finally:
            batch.close()
            _active_batch.reset(token)
    return bounded

def _prefix(points,component):
    order=sorted(range(len(points)),key=lambda i:points[i][component]);mask=0;bits=[0]
    for j in order:mask|=1<<j;bits.append(mask)
    return [points[j][component] for j in order],bits

def _point_hit(u,v,r2):
    # 两个翼内沿关于 y=0 对称；最靠近的那条翼已包含另一翼能产生的所有首次阻挡。
    a=abs(v)
    x=-.086-u if u<-.086 else u-.086 if u>.086 else 0.;y=a-.124 if a>.124 else 0.
    if x*x+y*y<=r2:return True
    x=.086-u if u<.086 else u-.090 if u>.090 else 0.;y=a-.146 if a>.146 else 0.
    if x*x+y*y<=r2:return True
    x=.090-u if u<.090 else u-.190 if u>.190 else 0.;y=.142-a if a<.142 else a-.146 if a>.146 else 0.
    return x*x+y*y<=r2


class World:
    """一帧障碍快照，棋子序号为输入顺序。None 表示无碰撞，-1 表示围墙。"""
    def __init__(self, centers, gap=PIECE_GAP):
        self.centers = tuple((float(x), float(y)) for x, y in centers)
        self.radius = RADIUS + gap + 1e-12
        batch=_active_batch.get();self._batch=batch
        self._cache=batch.group(self.centers,self.radius) if batch is not None else None
        if self._cache is None:self._batch=None
        self._queries=0;self._index=None;self._native_world=None

    def _prepared(self):
        if self._native_world is None:self._native_world=_native.prepare(self.centers,PARTS,ENVELOPE)
        return self._native_world

    def _first(self,start,end,yaw,extra):
        if _native is not None:
            k=_native.first(self._prepared(),start[0],start[1],end[0],end[1],yaw,self.radius+extra,WALL_GAP+extra)
            if k!=-2:return None if k==-3 else k
        return next(self.hits(start,end,yaw,extra),None)

    def sweep(self, start, end, yaw, extra=0.):
        b=self._batch
        if b is None or not b.open:return self._first(start,end,yaw,extra)
        k=(start[0],start[1],end[0],end[1],yaw,extra);v=self._cache.get(k,_MISS)
        if v is not _MISS:return v
        return b.put(self._cache,k,self._first(start,end,yaw,extra))

    def hits(self, start, end, yaw, extra=0.):
        """按输入顺序枚举本段触及的全部障碍。"""
        if _native is not None:
            m=_native.hits(self._prepared(),start[0],start[1],end[0],end[1],yaw,self.radius+extra,WALL_GAP+extra)
            if m!=-2:
                if m==-1:yield WALL
                else:
                    while m:
                        one=m&-m;yield one.bit_length()-1;m^=one
                return
        c,s=math.cos(yaw),math.sin(yaw);ac,av=abs(c),abs(s)
        sx,sy=start;ex,ey=end;l,r,b,t=ENVELOPE;mid=(l+r)*.5;half=(r-l)*.5
        mx,my=c*mid,s*mid;ax,ay=ac*half,av*half;tx,ty=av*t,ac*t
        wx,wy=1.5-(WALL_GAP+extra),1.-(WALL_GAP+extra)
        if not (abs(sx+mx)+ax+tx<wx and abs(sy+my)+ay+ty<wy and
               abs(ex+mx)+ax+tx<wx and abs(ey+my)+ay+ty<wy):
            yield WALL;return
        dx,dy=sx-ex,sy-ey
        du, dv = c*dx+s*dy, c*dy-s*dx
        radius = self.radius + extra
        # 车体系下线段扫过的包络，循环外一次计算。窄相仍按真实四块推板检查。
        left, right, bottom, top = ENVELOPE
        lo_x = left-radius-max(0.,du)
        hi_x = right+radius-min(0.,du)
        lo_y = bottom-radius-max(0.,dv)
        hi_y = top+radius-min(0.,dv)
        # 对角长段的包围盒较松，补一次与运动法向的分离轴测试。
        diagonal = abs(du*dv) > .001
        pad = .138*abs(dv)+.146*abs(du)+radius*math.hypot(du,dv)+1.e-12
        if not self.centers:return
        # 世界坐标轴宽相仅排除不在整段扫掠 AABB 内的盘。掩码低位优先保持输入下标顺序。
        # 小局部世界/只调用一两次的临时世界不建索引。
        index=self._index
        if index is None and len(self.centers)>=12:
            self._queries+=1
            if self._queries==5:
                index=self._index=(*_prefix(self.centers,0),*_prefix(self.centers,1))
        if index is not None:
            xs,xm,ys,ym=index;hx=ax+tx+radius+1e-12;hy=ay+ty+radius+1e-12
            ix=xm[bisect_right(xs,max(sx,ex)+mx+hx)]^xm[bisect_left(xs,min(sx,ex)+mx-hx)]
            iy=ym[bisect_right(ys,max(sy,ey)+my+hy)]^ym[bisect_left(ys,min(sy,ey)+my-hy)]
            mask=ix&iy
            if not mask:return
            def indices(bits):
                while bits:
                    one=bits&-bits;yield one.bit_length()-1;bits^=one
            source=((i,self.centers[i]) for i in indices(mask))
        else:source=enumerate(self.centers)
        stationary=du==0. and dv==0.;r2=radius*radius
        for i,(x,y) in source:
            x, y = x-sx, y-sy
            u, v = c*x+s*y, c*y-s*x
            if not (lo_x <= u <= hi_x and lo_y <= v <= hi_y):
                continue
            if stationary:
                if _point_hit(u,v,r2):yield i
                continue
            if diagonal and abs((u-.052)*dv-v*du) > pad:
                continue
            for box in PARTS:
                if _disk_sweep(u,v,du,dv,box,radius):
                    yield i
                    break

    def at(self, point, yaw, extra=0.):
        return self.sweep(point, point, yaw, extra)

    def spin(self, point, yaw, target):
        """最短角扫掠。半步弦长作为离散角采样之间的保守余量。"""
        b=self._batch
        if b is None or not b.open:return self._spin(point,yaw,target)
        k=(point[0],point[1],yaw,target);v=self._cache.get(k,_MISS)
        if v is not _MISS:return v
        return b.put(self._cache,k,self._spin(point,yaw,target))

    def _spin(self,point,yaw,target):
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
        if _native is not None:
            result=_native.spin(local._prepared(),point[0],point[1],yaw,delta,n,local.radius+padding,WALL_GAP+padding)
            if result!=-2:return None if result==-3 else WALL if result==WALL else near[result][0]
        for j in range(n+1):
            hit = local.at(point, yaw+delta*j/n, padding)
            if hit is not None:
                return WALL if hit == WALL else near[hit][0]
        return None
