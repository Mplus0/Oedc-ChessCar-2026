"""预览占位件。局部 +Y 从车内指向轮外，轮心为原点，联轴器原点在内端。"""
from pathlib import Path
from math import sin, cos, radians, sqrt, pi
import cadquery as cq

OUT = Path(__file__).resolve().parent
R, WIDTH, COUNT = 32.5, 30.4, 9
BARREL_R, HALF = 6.55, 14.
PITCH = R-BARREL_R
AXIS = (0,1,0)
ORIGIN = (0,0,0)
PA, TPU, BRASS = '#2f353b', '#17a36b', '#c9a23f'
EPS = 1e-5


def require(ok, message):
    if not ok:
        raise ValueError(message)


def cyl(r, y, length):
    return cq.Solid.makeCylinder(r, length, (0,y,0), AXIS)


def hexagon(flat, y, length):
    return (cq.Workplane('XZ', origin=(0,y,0)).polygon(6,2*flat/sqrt(3))
            .extrude(-length).val().rotate(ORIGIN, AXIS, 30))


def coupler():
    body = cyl(5.7,0,12).fuse(hexagon(12,12,6))
    screw = cq.Solid.makeCylinder(1.65,7,(0,4.5,0),(0,0,1))
    return body.cut(cyl(3,-1,13),cyl(1.65,12,7),screw).clean()


def barrel():
    # 令外圆柱与倾斜旋转面的公法线一致，求母线上各切点 (半径, 轴向距离)。
    def profile(a):
        w = sqrt(1-sin(a)**2/2)
        return (R-PITCH/cos(a))*w, sin(a)*(R+PITCH/cos(a))/sqrt(2)
    lo, hi = 0, pi/4
    for _ in range(50):
        mid = (lo+hi)/2
        if profile(mid)[1] < HALF:
            lo = mid
        else:
            hi = mid
    angles = [radians(i/2) for i in range(-38,39)]
    pts = [profile(t) for t in [-lo,*angles,lo]]
    return (cq.Workplane('XY').moveTo(0,-HALF).lineTo(*pts[0])
            .spline(pts[1:], includeCurrent=True).lineTo(0,HALF).close()
            .revolve(360,ORIGIN,AXIS).val().rotate(ORIGIN,(0,0,1),-45)
            .translate((0,0,-PITCH)))


def hub():
    # 中段收腰给胶辊留空间，外侧阶梯凹腔保留锁轮孔。
    edge = [(0,-15.2),(17,-15.2),(17,-14.5),(23,-14.5),(24,-13.5),
            (24,-13),(19,-9),(19,9),(24,13),(24,13.5),(23,14.5),(17,14.5),
            (17,15.2),(15,15.2),(14,14.2),(14,10),(8,10),(8,15.2),(0,15.2)]
    core = cq.Workplane('XY').polyline(edge).close().revolve(360,ORIGIN,AXIS).val()
    # 内端面 |Y|=93，六角头 |Y|=101..107；外端沉孔底 |Y|=110。
    core = core.cut(hexagon(12.2,-16,14.8),cyl(2.2,-2,5),cyl(5.1,1.8,15))
    # 外侧减重孔，错开两端的辊子支耳。
    vents = [cyl(1.85,-16,32).translate((11,0,0)).rotate(ORIGIN,AXIS,i*40) for i in range(COUNT)]
    core = core.cut(*vents)
    lug = (cq.Workplane('XZ',origin=(0,15.2,0)).center(10.8,-22.3)
           .slot2D(14,6.6,-62).extrude(1.7).edges('>Y').fillet(.55).val())
    pin = cyl(1.7,HALF,5.25).rotate(ORIGIN,(0,0,1),-45).translate((0,0,-PITCH))
    ear = lug.fuse(pin)
    require(len(ear.Solids())==1,'轴销与支耳分离')
    other = ear.rotate(ORIGIN,(0,0,1),180)
    parts = [v.rotate(ORIGIN,AXIS,i*360/COUNT) for i in range(COUNT) for v in (ear,other)]
    return core.fuse(*parts).clean()


def save(name, items):
    model = cq.Assembly(name=name)
    for label,shape,color in items:
        require(shape.isValid() and len(shape.Solids())==1, label+' 实体异常')
        model.add(shape,name=label,color=cq.Color(color))
    path = OUT/(name+'.step')
    model.export(str(path))
    obj = cq.Assembly.load(str(path)).toCompound()
    require(obj.isValid() and len(obj.Solids())==len(items),name+' STEP 回读失败')
    require(abs(obj.Volume()-sum(shape.Volume() for _,shape,_ in items))<.001,
            name+' STEP 体积偏差超限')
    b = obj.BoundingBox()
    print(f'{name}: {len(items)} 实体，X/Y/Z {b.xlen:.6f} × {b.ylen:.6f} × {b.zlen:.6f}')
    return b


def main():
    b = save('coupler_6mm_hex',[('brass',coupler(),BRASS)])
    require(abs(b.ylen-18)<EPS and abs(b.xlen-12)<EPS,'联轴器尺寸异常')
    body, roller = hub(), barrel()
    rollers = [roller.rotate(ORIGIN,AXIS,i*360/COUNT) for i in range(COUNT)]
    # 九重旋转对称，只需检查一颗辊子。
    for i,s in enumerate([body,*rollers[1:]]):
        vol = roller.intersect(s).Volume()
        require(abs(vol)<1e-6,f'辊子干涉 {i}: {vol}')
    for side in ('L','R'):
        def hand(shape):
            return shape if side=='L' else shape.mirror('YZ')
        parts = [('PA66',hand(body),PA)]
        parts += [(f'TPU_{i+1:02}',hand(v),TPU) for i,v in enumerate(rollers)]
        b = save('mecanum_65mm_'+side,parts)
        require(max(abs(b.ylen-WIDTH),abs(b.zmin+R),abs(b.xmax-R),abs(b.xmin+R))<EPS,
                f'轮廓错误 {b.xmin} {b.xmax} {b.zmin} {b.ylen}')


if __name__ == '__main__':
    main()
