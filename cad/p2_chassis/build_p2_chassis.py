"""OEDC V2.1 P2，所有尺寸为 mm。运行后重新导出并检查。"""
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
L, W, T = 218., 172., 4.
H, R, ECC = 18.5, 18.5, 7.3
BORE_D = 13.0
RELIEF_WIDTH = 6.0  # 已确认保留 6 mm 通缝。置 0 可复现相切导致的非流形边。
INSERT_D, DEPTH = 4.2, 4.2
SIGNS = (-1, 1)
MOTOR = list(product((-92.5,-60.5,60.5,92.5), (-76.,-62.,62.,76.)))
POST = [(x,s*y) for x,y in [(-102,76),(0,78),(102,76)] for s in SIGNS]
PUSH = [(102,y) for y in (-50,-20,20,50)]
INSERT = list(product((-16,16),(10,24)))
FACE = [(15.5*cos(radians(a)), H+15.5*sin(radians(a))) for a in range(30,360,60)]
XY = cq.Workplane

def block(x0,x1,y0,y1,z0,z1):
    return XY().box(x1-x0,y1-y0,z1-z0,centered=False).translate((x0,y0,z0))

def drill(part, points, diameter, top):
    return part.cut(XY(origin=(0,0,-1)).pushPoints(points).circle(diameter/2).extrude(top+1))

def plate():
    p = block(-L/2,L/2,-W/2,W/2,0,T).edges('|Z').fillet(6)
    for x in (9,51):
        p = p.union(block(x,x+3,-56.5,56.5,T,12).faces('>Z').edges().chamfer(1))
    for s in SIGNS:
        p = p.union(block(-53.5,53.5,84.5*s-1.5,84.5*s+1.5,T,10))
        for x in (9,42):
            p = p.union(block(x,x+12,58*s-1.5,58*s+1.5,T,12))
        y = 30*s
        p = p.cut(block(12.25,50.75,y-11,y+11,-1,1.5))
        for x in (14,49):
            p = p.cut(block(x-1.75,x+1.75,y-11,y+11,-1,T+1).edges('|Z').fillet(1.5))
        for length,width,top in [(7.5,4.5,T+1),(11.2,8.2,1.8)]:
            p = p.cut(XY(origin=(-20,s*26.5,-1)).slot2D(length,width,90).extrude(top+1))
    p = drill(p,MOTOR+POST,3.4,T+1)
    p = drill(p,MOTOR+POST,6.2,2.2)
    return drill(p,PUSH,PUSHER_HOLE_D,T+1).val()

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
            mesh.nondegenerate_faces().all(),name+' 网格异常')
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
    # 直接从 STEP 读取长圆两端及穿带槽的圆角圆心。
    for radius,z,expected in [
        (2.25,T,[(-20,s*26.5+d) for s,d in product(SIGNS,(-1.5,1.5))]),
        (4.1,0,[(-20,s*26.5+d) for s,d in product(SIGNS,(-1.5,1.5))]),
        (1.5,T,[(x+i*.25,s*30+j*9.5) for x,i,s,j in product((14,49),SIGNS,SIGNS,SIGNS)])
    ]:
        arcs = [e.arcCenter().toTuple() for e in p.Edges()
                if e.geomType()=='CIRCLE' and abs(e.radius()-radius)<1e-6]
        deviation([(x,y) for x,y,h in arcs if abs(h-z)<1e-6],expected)
    print('Y1 两组腰孔及沉槽、4 个穿带槽圆角坐标通过')

def assembly(p,a,b,motor):
    check_slots(p)
    assy = cq.Assembly(name='OEDC_P2')
    items = {}
    def add(name,obj,color):
        items[name] = obj
        assy.add(obj,name=name,color=cq.Color(color))
    add('plate',p,'#35475a')
    mapped = []
    axes = []
    for sx,sy in product(SIGNS,SIGNS):
        tag = ('F' if sx>0 else 'R')+('L' if sy>0 else 'R')
        kind = 'A' if sx!=sy else 'B'
        m = a if kind=='A' else b
        if sy>0:
            m = m.rotate((0,0,0),(0,0,1),180)
        m = m.translate((sx*76.5,sy*W/2,T))
        mapped.extend(circles(m,INSERT_D/2,2,T))
        add(tag+'_'+kind,m,'#00ada3' if kind=='A' else '#f09935')
        x = sx*76.5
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
    add('battery',block(13.5,49.5,-55,55,T,T+32).val(),'#2968b0')
    add('Y1',block(-55,5,-33,33,T,T+22).val(),'#78818a')
    actual = circles(p,1.7,2,T)
    deviation(actual,MOTOR+POST+(PUSH if PUSHER_HOLE_D==3.4 else []))
    deviation(circles(p,3.1,2,0),MOTOR+POST)
    if PUSHER_HOLE_D!=3.4:
        deviation(circles(p,PUSHER_HOLE_D/2,2,T),PUSH)
    holes = [pt for pt in actual if 55<abs(pt[0])<95]
    print(f'16 孔装配最大偏差 {deviation(mapped,holes):.8f} mm，22 个底沉孔及 4 个快换孔通过')
    for (n,u),(k,v) in combinations(items.items(),2):
        if u.distance(v)<1e-6:
            require(u.intersect(v).Volume()<1e-6,n+' 与 '+k+' 干涉')
    assy.export(str(STEP/'P2_assembly_preview.step'))
    preview = cq.importers.importStep(str(STEP/'P2_assembly_preview.step'))
    require(len(preview.solids().vals())==sum(len(obj.Solids()) for obj in items.values()) and all(obj.isValid() for obj in preview.vals()),'装配回读错误')
    print('厂家 MG513P30 × 4', '装配无正体积干涉，未含紧固件、轮组与线束。')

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
    assembly(p,a,b,motor)
    print(f'8 个热熔孔均未穿透。最短壁厚 {min(gaps):.6f} mm，要求 ≥1.4 mm。')
    if min(gaps)<1.4:
        raise SystemExit('未通过：最短壁厚不足。请复核尺寸。')
    print(f'底板及四座预估合计 {(p.Volume()+2*a.Volume()+2*b.Volume())*1.25*.55/1000:.2f} g，全部检查通过')

if __name__=='__main__':
    main()
