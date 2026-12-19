"""OEDC V3 P2，所有尺寸为 mm。运行后重新导出并检查。"""
from pathlib import Path
from math import cos, sin, radians, hypot, dist
from itertools import product, combinations
import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
STEP = ROOT / 'step'
STL = ROOT / 'stl'
MOTOR_FILE = ROOT.parent / 'vendor' / 'MG513P30_12V_GMR.step'
PUSHER_HOLE_D = 3.4
HEAD_D, HEAD_DEPTH = 6.6, 2.6  # Ø6 × 2.5 盘头的平底沉孔
L, W, T = 172., 172., 4.
H, R, ECC = 18.5, 18.5, 7.3
BORE_D = 13.0
RELIEF_WIDTH = 6.0  # 已确认保留 6 mm 通缝。置 0 可复现相切导致的非流形边。
INSERT_D, DEPTH = 4.2, 4.2
SIGNS = (-1, 1)
MOTOR = list(product((-71,-39,39,71), (-76.,-62.,62.,76.)))
POST = list(product((-81,81),(-76,76))) + [(-26,-80),(28,78)]
PUSH = [(79,y) for y in (-50,-20,20,50)]
INSERT = list(product((-16,16),(10,24)))
FACE = [(15.5*cos(radians(a)), H+15.5*sin(radians(a))) for a in range(30,360,60)]
XY = cq.Workplane

def block(x0,x1,y0,y1,z0,z1):
    return XY().box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))

def drill(part, points, diameter, top):
    return part.cut(XY(origin=(0,0,-1)).pushPoints(points).circle(diameter/2).extrude(top+1))

LOCK = [(-17,68),(17,68)]
TRAVEL = 5.5
STRAPS = (-30,30)

def plate():
    p = block(-L/2,L/2,-W/2,W/2,0,T).edges('|Z').fillet(6)
    # 右侧盲插，左侧两只锁耳。窗口留出托盘向 +Y 移动的行程。
    p = p.cut(block(-25.5,25.5,-59,64.5,-1,5))
    p = p.cut(block(-10,10,64,78,-1,5))
    for sign in SIGNS:
        x=sign*17
        p=p.union(block(27.5*sign-2,27.5*sign+2,-67,74,4,10))
        p=p.union(block(x-7,x+7,-67,-59,4,9))
        p=p.cut(block(x-5.5,x+5.5,-64,-58,1.4,4.3))
        p=p.union(block(x-7,x+7,64.5,81,4,12))
        p=p.cut(block(x-6.5,x+6.5,64,79,-1,6))
        p=p.cut(XY(origin=(x,68,6)).circle(2.1).extrude(4.3))
    p = drill(p,MOTOR+POST,3.4,T+1)
    p = drill(p,MOTOR+POST,HEAD_D,HEAD_DEPTH)
    return drill(p,PUSH,PUSHER_HOLE_D,T+1).val()

def tray():
    p=block(-25,25,-58.5,58.5,0,4)
    for sign in SIGNS:
        x=17*sign
        p=p.union(block(x-5,x+5,-63,-58,1.6,4))
        p=p.union(block(x-6,x+6,56,58.5,4,6))
        p=p.union(block(x-6,x+6,58.5,73,3,6))
        for t in SIGNS:
            p=p.union(block(x-4,x+4,57*t-1.5,57*t+1.5,4,10))
        for ya,yb in [(-55,-42),(-18,18),(42,55)]:
            p=p.union(block(20*sign-1.5,20*sign+1.5,ya,yb,4,10)
                      .faces('>Z').edges().chamfer(.7))
    for y in STRAPS:
        p=p.cut(block(-22,22,y-11,y+11,-1,1.3))
        for x in (-20.5,20.5):
            p=p.cut(block(x-1.5,x+1.5,y-10.5,y+10.5,-1,5).edges('|Z').fillet(1))
    return drill(p,LOCK,3.4,7).val()

def strap(y):
    # 16 × 1 绑带占位，闭合搭接在电池顶面。
    loop=block(-21,21,y-8,y+8,.3,37).cut(block(-20,20,y-9,y+9,1.3,36))
    return loop.union(block(-15,15,y-8,y+8,37,38)).val()

def fastener(x,y):
    # M3×6 十字盘头保守外廓；3 厚锁耳，旋入 3。原 Ø10×3 快拆锁钉仍可装。
    head=XY(origin=(x,y,.5)).circle(3).extrude(2.5)
    head=head.cut(block(x-2,x+2,y-.45,y+.45,0,1.6))
    head=head.cut(block(x-.45,x+.45,y-2,y+2,0,1.6))
    return head.union(XY(origin=(x,y,3)).circle(1.5).extrude(6)).val()

def cradle():
    return XY('XZ',origin=(0,5,H)).circle(R).extrude(-26)

def mount():
    wall = (XY('XZ').moveTo(-21,0).lineTo(21,0).lineTo(21,H)
            .threePointArc((0,H+21),(-21,H)).close().extrude(-5))
    wall = wall.cut(XY('XZ').pushPoints(FACE).circle(1.65).extrude(-5))
    wall = wall.cut(XY('XZ').center(-ECC,H).circle(BORE_D/2).extrude(-5))
    ears = block(-21,21,5,30,0,7).edges('|Z and >Y').fillet(1)
    for x in (-21,17.5):
        rib = XY('YZ',origin=(x,0,0)).polyline([(5,7),(28,7),(5,30)]).close().extrude(3.5)
        ears = ears.union(rib)
    ears = ears.cut(cradle())
    # Ø37 圆柱与底面相切，移除相切线两侧的薄尖边，所有孔位保持不变。
    if RELIEF_WIDTH:
        w = RELIEF_WIDTH/2
        ears = ears.cut(block(-w,w,5,31,-1,7))
    return drill(wall.union(ears),INSERT,INSERT_D,DEPTH).val()

def require(ok,msg):
    if not ok:
        raise ValueError(msg)

def size(shape):
    b = shape.BoundingBox()
    return np.array([b.xlen,b.ylen,b.zlen])

def check_part(name,part,expected):
    step,stl = STEP/(name+'.step'), STL/(name+'.stl')
    require(part.isValid() and len(part.Solids())==1,name+' 源实体无效')
    part.exportStep(str(step))
    part.exportStl(str(stl),tolerance=0.008,angularTolerance=0.055,relative=False)
    solid = cq.importers.importStep(str(step)).val()
    mesh = trimesh.load_mesh(stl,process=True)
    require(solid.isValid() and len(solid.Solids())==1 and
            abs(solid.Volume()-part.Volume())<0.001,name+' STEP 回读失败')
    require(max(abs(size(solid)-expected))<1e-5 and
            max(abs(mesh.extents-expected))<0.02,name+' 尺寸错误')
    require(mesh.is_watertight and mesh.is_volume and mesh.body_count==1 and
            np.all(np.bincount(mesh.edges_unique_inverse)==2) and
            mesh.nondegenerate_faces().all() and abs(mesh.bounds[0,2])<1e-5 and
            abs(mesh.volume/solid.Volume()-1)<.001,name+' 网格异常')
    print(f'{name}  STEP {size(solid)} mm 有效单实体 | STL {len(mesh.faces)} 三角面，水密、定向一致、每边两面 | {solid.Volume()*1.25*.55/1000:.2f} g')
    return solid

def circles(shape,r,axis,level):
    points = []
    for e in shape.Edges():
        if e.geomType()=='CIRCLE' and abs(e.radius()-r)<1e-6 and e.IsClosed():
            c = list(e.arcCenter().toTuple())
            if abs(c.pop(axis)-level)<1e-6:
                points.append(tuple(c))
    return points

def deviation(found,expected):
    require(len(found)==len(expected),f'孔数错误 {found} / {expected}')
    err = max(min(dist(a,b) for a in found) for b in expected)
    require(err<.001,f'孔偏差 {err}')
    return err

def check_slots(p):
    arcs=[e.arcCenter().toTuple() for e in p.Edges()
          if e.geomType()=='CIRCLE' and abs(e.radius()-1)<1e-6]
    expected=[(x+i*.5,y+j*9.5) for x,i,y,j in product((-20.5,20.5),SIGNS,STRAPS,SIGNS)]
    deviation([(x,y) for x,y,h in arcs if abs(h-4)<1e-6],expected)
    deviation(circles(p,1.7,2,6),LOCK)
    print('托盘四个穿带槽及两个锁孔通过')

def assembly(p,a,b,motor,carrier):
    check_slots(carrier)
    deviation(circles(p,2.1,2,6),LOCK)
    assy = cq.Assembly(name='OEDC_P2')
    items = {}
    def add(name,obj,color):
        items[name] = obj
        assy.add(obj,name=name,color=cq.Color(color))
    add('plate',p,'#35475a')
    add('tray',carrier,'#16968e')
    for i,(x,y) in enumerate(LOCK):
        add(f'lock_{i}',fastener(x,y),'#e2a337')
        add(f'strap_{i}',strap(STRAPS[i]),'#344254')
    mapped = []
    axes = []
    for sx,sy in product(SIGNS,SIGNS):
        tag = ('F' if sx>0 else 'R')+('L' if sy>0 else 'R')
        kind = 'A' if sx!=sy else 'B'
        m = a if kind=='A' else b
        if sy>0:
            m = m.rotate((0,0,0),(0,0,1),180)
        m = m.translate((sx*55.0,sy*W/2,T))
        mapped.extend(circles(m,INSERT_D/2,2,T))
        add(tag+'_'+kind,m,'#00ada3' if kind=='A' else '#f09935')
        x = sx*55.0
        axis_x = x-sx*ECC
        bore = circles(m,BORE_D/2,1,sy*W/2)
        deviation(bore,[(axis_x,T+H)])
        axes.append(bore[0][0])
        # 厂家模型轴肩朝 +Y，轴心在 -X。只旋转，不镜像厂家零件。
        unit = motor
        if sy<0:
            unit = unit.rotate((0,0,0),(0,0,1),180)
        if sx!=sy:
            unit = unit.rotate((0,0,0),(0,1,0),180)
        unit = unit.translate((x,sy*81,T+H))
        deviation(circles(unit,6,1,sy*81),bore)
        add(tag+'_MG513P30',unit,'#abb6c0')
    print(f'轴距 {max(axes)-min(axes):.3f} mm，Ø65 轮理论离地 {32.5-T-H:.2f} mm')
    add('battery',block(-18,18,-55,55,T,T+32).val(),'#2968b0')
    require(15 <= max(axes)-min(axes)-65 < 67,'轮间净距')
    print(f'轮间净距 {max(axes)-min(axes)-65:.2f} mm，座间净空 68 mm')
    actual = circles(p,1.7,2,T)
    deviation(actual,MOTOR+POST+(PUSH if PUSHER_HOLE_D==3.4 else []))
    for level in (0,HEAD_DEPTH):
        deviation(circles(p,HEAD_D/2,2,level),MOTOR+POST)
    engage=5-(T-HEAD_DEPTH)
    require(3<=engage<4 and T-HEAD_DEPTH>=1.4,'底板余厚或电机座螺丝长度')
    require(HEAD_DEPTH>2.5 and HEAD_D>6,'盘头余量')
    print(f'底板平底沉孔 Ø{HEAD_D} 深 {HEAD_DEPTH}，M3×5 旋入 {engage:.1f}，主柱 M3×6 旋入 {engage+1:.1f}')
    if PUSHER_HOLE_D!=3.4:
        deviation(circles(p,PUSHER_HOLE_D/2,2,T),PUSH)
    holes = [pt for pt in actual if 35<abs(pt[0])<75]
    print(f'16 孔装配最大偏差 {deviation(mapped,holes):.8f} mm，22 个底沉孔及 4 个快换孔通过')
    for (n,u),(k,v) in combinations(items.items(),2):
        if u.distance(v)<1e-6:
            require(u.intersect(v).Volume()<1e-6,n+' 与 '+k+' 干涉')
    assy.export(str(STEP/'P2_assembly_preview.step'))
    preview = cq.importers.importStep(str(STEP/'P2_assembly_preview.step'))
    require(len(preview.solids().vals())==sum(len(obj.Solids()) for obj in items.values()) and all(obj.isValid() for obj in preview.vals()),'装配回读错误')
    print('厂家 MG513P30 × 4', '装配无正体积干涉，含托盘锁钉与绑带占位，未含其他紧固件、轮组与线束。')

def main():
    print('P2 自检 | mm | 1.25 g/cm³ × 55% 等效实心率')
    print(f'托槽 Ø{2*R} mm，中心通缝宽 {RELIEF_WIDTH} mm，偏心 {ECC} mm')
    # 导出前验证厂件，防止误用其他减速比或轴肩尺寸的模型。
    motor = cq.importers.importStep(str(MOTOR_FILE)).val()
    require(len(motor.Solids())==2 and motor.isValid(),'厂家 STEP 异常')
    deviation(circles(motor,1.25,1,0),[(x,z-H) for x,z in FACE])
    deviation(circles(motor,6,1,0),[(-ECC,0)])
    STEP.mkdir(exist_ok=True)
    STL.mkdir(exist_ok=True)
    raw = mount()
    p = check_part('P2_bottom_plate',plate(),[L,W,12])
    carrier=check_part("P2_battery_tray",tray(),[50,136,10])
    a,b = [check_part('P2_motor_mount_'+k,m,[42,30,39.5]) for k,m in [('A',raw),('B',raw.mirror('YZ'))]]
    gaps = []
    for m,offset in [(a,-ECC),(b,ECC)]:
        deviation(circles(m,1.65,1,0),FACE)
        deviation(circles(m,BORE_D/2,1,0),[(offset,H)])
        deviation(circles(m,INSERT_D/2,2,DEPTH),INSERT)
        for x,y in INSERT:
            tool = cq.Solid.makeCylinder(INSERT_D/2,DEPTH,(x,y,0))
            gap = tool.distance(cradle().val())
            require(gap>0 and abs(gap-(hypot(abs(x)-INSERT_D/2,H-DEPTH)-R))<1e-5,'盲孔穿透或距离错误')
            gaps.append(gap)
    assembly(p,a,b,motor,carrier)
    print(f'8 个热熔孔均未穿透。最短壁厚 {min(gaps):.6f} mm，要求 ≥1.4 mm。')
    if min(gaps)<1.4:
        raise SystemExit('未通过：最短壁厚不足。请复核尺寸。')
    print(f'底板、托盘及四座预估合计 {(p.Volume()+carrier.Volume()+2*a.Volume()+2*b.Volume())*1.25*.55/1000:.2f} g，全部检查通过')

if __name__=='__main__':
    main()
