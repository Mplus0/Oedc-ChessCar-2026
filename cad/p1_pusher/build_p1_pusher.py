"""OEDC 2026 P1。STEP 沿用 P2 坐标，STL 移至打印平面。单位 mm。"""
from pathlib import Path
from math import radians, sin, cos, tan, dist
from itertools import combinations
import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
P2 = ROOT.parent / 'p2_chassis' / 'step'
STEP, STL = ROOT / 'step', ROOT / 'stl'
GROUND, LOW = -10., -6.
# 顶沿离地高度，依次为后壁、翼板、圆头。独立于安装法兰。
BACK_TOP, WING_TOP, NOSE_TOP = 20., 18., 16.
HIGH, SIDE, NOSE = (GROUND+h for h in (BACK_TOP,WING_TOP,NOSE_TOP))
REAR, WALL = 86., 4.
FACE = REAR + WALL
BACK, ANGLE = 160., 20.
# 直框净宽、棋子中心 Y、颜色。双棋版带导入口。
VARIANTS = {
    'P1E': (284., (-105., -35., 35., 105.), '#df792b'),
    'P1D': (BACK, (-35., 35.), '#df792b'),
    'P1C_deep': (236., (-69., 0., 69.), '#158e94'),
}

def width_limit(code):
    return 292. if code == 'P1E' else 250.

SQUARE_DEPTH = 100.
HOLES = [(79., y) for y in (-50., -20., 20., 50.)]
CLEAR_D, HEAD_D, HEAD_DEPTH = 3.4, 6.6, 2.6
INNER_R, OUTER_R = 6., 4.
EPS = 1e-5


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def flange():
    base = cq.Workplane('XY', origin=(0, 0, LOW))
    f = base.center(78.5, 0).rect(15, 110).extrude(-LOW)
    f = f.edges('|Z and <X').fillet(4)
    for diameter, depth in ((CLEAR_D, -LOW), (HEAD_D, HEAD_DEPTH)):
        f = f.cut(base.pushPoints(HOLES).circle(diameter/2).extrude(depth))
    return f


def pusher(square, opening):
    # 上半轮廓的平行翼面用法向量偏移。R2 半圆与两侧相切，最大 X 锁定在 tip。
    a = radians(0 if square else ANGLE)
    y = opening/2
    depth = SQUARE_DEPTH if square else 95.
    tip = FACE + depth
    r = WALL/2
    k = (1-sin(a))/cos(a)
    outer_y = y + WALL
    bend = FACE + 65
    mouth = y + (tip-bend)*tan(a)
    cx, cy = tip-r, mouth+r*k
    dx, dy = r*sin(a), -r*cos(a)
    half = (cq.Workplane('XY', origin=(0, 0, LOW))
            .moveTo(REAR, 0).lineTo(FACE, 0).lineTo(FACE, y))
    if not square:
        half = half.lineTo(bend,y)
    half = half.lineTo(cx+dx, cy+dy).threePointArc((tip, cy), (cx-dx, cy-dy))
    if not square:
        half = half.lineTo(bend-WALL*tan(a/2),outer_y)
    half = half.lineTo(REAR, outer_y).close().extrude(HIGH-LOW)
    print(f"内深 {depth} mm，圆头内切点间宽 {2*(cy+dy):.3f} mm")
    for x, yy, radius in ((FACE, y, INNER_R), (REAR, outer_y, OUTER_R)):
        half = half.edges(cq.selectors.NearestToPointSelector((x, yy, 0))).fillet(radius)
    # 两道 10 mm 过渡，折弯圆角上方保持平整；仅切削上缘，推面全高竖直。
    check(HIGH > SIDE > NOSE > LOW and tip-16 > FACE+17, '高度或过渡段无效')
    profile = [(REAR-1,LOW-1),(tip+1,LOW-1),(tip+1,NOSE),(tip-6,NOSE),
               (tip-16,SIDE),(FACE+17,SIDE),(FACE+7,HIGH),(REAR-1,HIGH)]
    cap = cq.Workplane('XZ').polyline(profile).close().extrude(opening,both=True)
    half = half.intersect(cap)
    part = half.union(half.mirror('XZ')).union(flange()).val()
    return part, tip, 2*(cy+r)


def centers(shape, z, diameter):
    result = []
    for edge in shape.Edges():
        if edge.geomType() != 'CIRCLE' or not edge.IsClosed():
            continue
        x, y, h = edge.arcCenter().toTuple()
        if abs(h-z) < EPS and abs(2*edge.radius()-diameter) < EPS and abs(x-79) < 1 and abs(y)<55:
            result.append((x, y))
    check(len(result) == 4, f'Z={z} Ø{diameter} 快换孔数量错误')
    return sorted(result, key=lambda xy: xy[1])


def no_overlap(u, v, label):
    if u.distance(v) < EPS:
        vol = u.intersect(v).Volume()
        check(abs(vol) < 1e-6, f'{label} 干涉 {vol} mm³')


def export_part(name, obj):
    step, stl = STEP/(name+'.step'), STL/(name+'.stl')
    check(obj.isValid() and len(obj.Solids()) == 1, name+' 源实体异常')
    obj.exportStep(str(step))
    loaded = cq.importers.importStep(str(step)).solids().vals()
    check(len(loaded) == 1 and loaded[0].isValid(), name+' STEP 无效')
    s = loaded[0]
    check(abs(s.Volume()-obj.Volume()) < .001, '回读体积异常')
    s.translate((0, 0, -LOW)).exportStl(str(stl), tolerance=.008,
                                         angularTolerance=.055, relative=False)
    m = trimesh.load_mesh(stl, process=True)
    check(m.is_watertight and m.is_volume and m.body_count == 1
          and np.all(np.bincount(m.edges_unique_inverse) == 2)
          and m.nondegenerate_faces().all(), name+' STL 拓扑异常')
    check(np.allclose(m.bounds[:, 2], [0, HIGH-LOW], atol=EPS)
          and abs(m.volume/s.Volume()-1) < .001, 'STL 高度或体积异常')
    print(f'{name} | STEP 有效单实体 | STL 水密、每边两面、无退化面，Z=0…{HIGH-LOW:g} | {s.Volume()*.60*1.25/1000:.2f} g')
    return s


VENDOR = ROOT.parent / 'vendor'
INNER_Y, WHEEL_WIDTH = 93., 30.4
SHOULDER_GAP = 2.5  # 由 1 增至 2.5，避免厂家轴尖穿入 12 深的孔底。
TAGS = ('FL','FR','RL','RR')


def axis_data(motor):
    shoulders = []
    for face in motor.Faces():
        if face.geomType() == 'CYLINDER':
            cylinder = face._geomAdaptor().Cylinder()
            if abs(cylinder.Radius()-6) < EPS:
                x, _, z = cylinder.Location().Coord()
                box = face.BoundingBox()
                shoulders.append((x,max(abs(box.ymin),abs(box.ymax)),z))
    check(len(shoulders)==1,'未识别 Ø12 轴肩')
    b = next(f.BoundingBox() for f in motor.Faces() if f.geomType()=="CYLINDER" and abs(f._geomAdaptor().Cylinder().Radius()-3)<EPS)
    return (*shoulders[0],max(abs(b.ymin),abs(b.ymax)))


def interference(u, v, label):
    # 先排除轴对齐包围盒不相交的组合，再逐实体计算公共体积。
    a,b = u.BoundingBox(), v.BoundingBox()
    if any(getattr(a,k+'max') < getattr(b,k+'min') or
           getattr(b,k+'max') < getattr(a,k+'min') for k in 'xyz'):
        return
    check(abs(u.intersect(v).Volume())<1e-6,label+' 正体积干涉')


def drive(chassis, plate):
    vendor = cq.importers.importStep(str(VENDOR/'MG513P30_12V_GMR.step')).val()
    vx, shoulder, vz, end = axis_data(vendor)
    check(abs(vx+7.3)<EPS and abs(vz)<EPS, '厂件偏心错误')
    parts = {k.name:k.toCompound() for k in chassis.children}
    parts['独立底板'] = plate
    wheels = {h:cq.Assembly.load(str(VENDOR/f'mecanum_65mm_{h}.step')) for h in 'LR'}
    brass = cq.Assembly.load(str(VENDOR/'coupler_6mm_hex.step'))
    output = {}
    for tag in TAGS:
        sx,sy = (1 if tag[0]=='F' else -1), (1 if tag[1]=='L' else -1)
        x,y,z,tip = axis_data(parts[tag+'_MG513P30'])
        check(np.allclose([x,y,z,tip],[sx*47.7,81+shoulder,22.5,81+end],
                          atol=EPS,rtol=0), tag+' 轴端位置异常')
        start = y+SHOULDER_GAP
        check(start+12>=tip and start+18<=INNER_Y+14+EPS,tag+' 套入深度错误')
        hand = 'L' if sx==sy else 'R'
        for key,model,offset in [('wheel_'+hand,wheels[hand],INNER_Y+WHEEL_WIDTH/2),
                                 ('coupler',brass,start)]:
            loc = cq.Location((x,sy*offset,z),(0,0,1),180 if sy<0 else 0)
            obj = model.toCompound().moved(loc)
            name = tag+'_'+key
            for label,part in parts.items():
                interference(obj,part,name+' / '+label)
            for label,(_,_,other) in output.items():
                interference(obj,other,name+' / '+label)
            output[name] = (model,loc,obj)
        print(f'{tag} {hand} | 轴肩 {y:.2f}，轴端 {tip:.2f}，联轴器 |Y|={start:.2f}…{start+18:.2f}，孔底余量 {start+12-tip:.2f}')
    print('四轮、四联轴器与 P2 全部零件及相互间无正体积干涉')
    return output


def check_preview(path, code, n, expected_length, expected_width):
    scene = cq.Assembly.load(str(path))
    items = {node.name:node.toCompound() for node in scene.children}
    floor = items['ground'].BoundingBox()
    check(abs(floor.zmax-GROUND)<EPS and abs(floor.zmin-GROUND+1)<EPS,'地面高度错误')
    check(abs(items['P2'].BoundingBox().zmin)<EPS,'底盘高度错误')
    zmins, fronts = [], []
    for name,part in items.items():
        b = part.BoundingBox()
        if '_wheel_' in name:
            zmins.append(b.zmin)
            if name[0]=='F':
                fronts.append(b.xmax)
            check(len(part.Solids())==10 and abs(max(abs(b.ymin),abs(b.ymax))-123.4)<EPS
                  and abs(min(abs(b.ymin),abs(b.ymax))-93)<EPS,name+' 轮宽或位置异常')
        if name.startswith('piece_'):
            check(abs(b.zmin-GROUND)<EPS and abs(b.zmax-7)<EPS,'棋子未贴地')
    check(len(zmins)==4 and all(abs(z-GROUND)<EPS for z in zmins),'麦轮未贴地')
    check(len(fronts)==2 and all(abs(x-80.2)<EPS and abs(REAR-x-5.8)<EPS for x in fronts),
          '前轮净空错误')
    body = cq.Compound.makeCompound([p for k,p in items.items()
                                    if k!='ground' and not k.startswith('piece_')])
    b = body.BoundingBox()
    check(abs(b.ylen-expected_width)<EPS and abs(b.xlen-expected_length)<EPS
          and b.ylen<=width_limit(code)+EPS and b.xlen<=285,'装配包络错误')
    check(len(scene.toCompound().Solids())==19+1+44+1+n and scene.toCompound().isValid(),
          '预览回读异常')
    print(f'  STEP 回读：四轮与 {n} 枚棋子 Zmin=-10.000，前轮 Xmax=80.200，止口净空 5.800')
    print(f'  含轮长×宽 {b.xlen:.3f} × {b.ylen:.3f} mm；底板离地 10，推板底沿 {LOW-GROUND:g} mm，后壁/翼/圆头顶沿 {BACK_TOP:g}/{WING_TOP:g}/{NOSE_TOP:g} mm')


def build(code, plate, chassis, running, preview_only):
    opening, positions, color = VARIANTS[code]
    name = code
    square = code != 'P1D'
    raw, tip, width = pusher(square, opening)
    expected_width = max(246.8, opening+2*WALL)
    if code == 'P1E':
        check(len(positions)==4 and opening-4*67==16 and width==292, '四棋横排尺寸错误')
        gap = opening/2-max(map(abs,positions))-33.5
        spacing = min(b-a-67 for a,b in zip(positions,positions[1:]))
        check(min(gap,spacing)>0,'四棋横排余量不足')
        print(f'四棋横排，两侧各 {gap} mm，棋间 {spacing} mm')
    if preview_only:
        s = cq.importers.importStep(str(STEP/(name+'.step'))).val()
        check(s.isValid() and abs(s.Volume()-raw.Volume())<.001,'推板与当前参数不一致')
    else:
        s = export_part(name, raw)
    b = s.BoundingBox()
    check(np.allclose([b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax],
                      [71,tip,-width/2,width/2,LOW,HIGH], atol=EPS, rtol=0), '推板轮廓错误')
    check(LOW-GROUND == 4, '离地错误')
    for x,z in ((REAR+2,HIGH),(FACE+20,SIDE),(tip-2,NOSE)):
        band = s.intersect(cq.Solid.makeBox(.2,300,40,(x-.1,-150,-15)))
        check(abs(band.BoundingBox().zmax-z)<EPS,'推板顶高错误')
    for y in (-155,55):
        side = s.intersect(cq.Solid.makeBox(200,100,30,(0,y,-15)))
        check(side.BoundingBox().xmin >= REAR-EPS, '外侧越过止口')
    # 在实际输出的顶面圆弧上核对两端半圆及内、外过渡。
    radii = sorted(e.radius() for e in s.Edges() if e.geomType()=='CIRCLE'
                   and min(abs(e.arcCenter().z-h) for h in (HIGH,NOSE))<EPS)
    check(np.allclose(radii, sorted([WALL/2, INNER_R, OUTER_R]*2)), '圆角半径错误')
    ref = centers(plate, 0, CLEAR_D)
    check(HEAD_DEPTH>2.5 and HEAD_D>6,'盘头余量')
    print(f'前铲平底沉孔 Ø{HEAD_D} 深 {HEAD_DEPTH}，M3×12 穿过底板后余 {12-(-LOW-HEAD_DEPTH+4):.1f} mm')
    error = max(dist(x,y) for group in [HOLES,centers(plate,4,CLEAR_D),
                centers(s,0,CLEAR_D),centers(s,LOW+HEAD_DEPTH,CLEAR_D),
                centers(s,LOW,HEAD_D),centers(s,LOW+HEAD_DEPTH,HEAD_D)]
                for x,y in zip(ref,group))
    check(error < .001, '孔位偏差超限')
    base = chassis.toCompound()
    solids = base.Solids()
    check({f'{tag}_MG513P30' for tag in ('FL','FR','RL','RR')}
          .issubset({child.name for child in chassis.children}), '缺少厂家电机')
    check(len(solids) == 19 and base.isValid(), 'P2 装配不完整')
    no_overlap(s, plate, '独立底板')
    for i, part in enumerate(solids):
        no_overlap(s, part, f'P2 实体 {i}')
    for label,(_,_,obj) in running.items():
        interference(obj,s,code+' / '+label)
    print(code+' 与四个麦轮及四个联轴器无正体积干涉')
    envelope = cq.Compound.makeCompound([s,base]+[v[2] for v in running.values()]).BoundingBox()
    length, span = envelope.xlen, envelope.ylen
    check(length <= 285 and span <= width_limit(code)+EPS and abs(length-tip-86)<EPS, '装配外廓超限')
    if square:
        check(abs(length-276)<EPS and abs(span-expected_width)<EPS, '方框尺寸错误')
    print(f'  同心偏差 {error:.8f} mm | 与独立底板及 P2 全部 {len(solids)} 个实体无体积干涉')
    # 棋子独立于包络检查，棋底落在真实地面，后缘紧贴工作面。
    demo = cq.Assembly(name=code+'_on_P2')
    demo.add(chassis, name='P2')
    demo.add(s, name=name, color=cq.Color(color))
    for label,(model,loc,_) in running.items():
        demo.add(model,loc=loc,name=label)
    # X 中点 36，使参考地面覆盖前方整枚棋子。
    ground = cq.Solid.makeBox(340,300,1,(-134,-150,GROUND-1))
    demo.add(ground,name='ground',color=cq.Color(216/255,220/255,224/255,.32))
    pieces = []
    for i, y in enumerate(positions):
        piece = cq.Solid.makeCylinder(33.5,17,(FACE+33.5,y,GROUND))
        no_overlap(piece, s, '棋子与推板')
        no_overlap(piece, base, '棋子与底盘')
        # 棋子从原位上移至完全高过后壁的扫掠体；另检验后缘紧贴推面时的脱离。
        sweep = cq.Solid.makeCylinder(33.5,HIGH-GROUND+18,(FACE+33.5,y,GROUND))
        no_overlap(sweep,s,'贴壁棋子竖直脱离')
        pieces.append(piece)
        demo.add(piece, name=f'piece_{i+1}', color=cq.Color('#eed39b'))
    print('  贴壁棋子竖直脱离扫掠体无正体积干涉')
    for u,v in combinations(pieces,2):
        no_overlap(u,v,'棋子之间')
    path = STEP/(code+'_on_P2_preview.step')
    demo.export(str(path))
    check_preview(path,code,len(pieces),tip+86,expected_width)


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--preview-only',action='store_true',help='仅读取推板 STEP，保留全部打印文件')
    args = parser.parse_args()
    STEP.mkdir(exist_ok=True)
    STL.mkdir(exist_ok=True)
    plate = cq.importers.importStep(str(P2/'P2_bottom_plate.step')).val()
    chassis = cq.Assembly.load(str(P2/'P2_assembly_preview.step'))
    running = drive(chassis, plate)
    for code in VARIANTS:
        build(code, plate, chassis, running, args.preview_only)
    print('全部通过。包络不含示意棋子、参考地面、紧固件或上层设备。')


if __name__ == '__main__':
    main()

