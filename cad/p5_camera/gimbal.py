"""按用户提供的精巧下沉式 STEP 复用云台，安装面倾转前的局部几何。"""
from hashlib import sha256
from pathlib import Path
from math import dist
import cadquery as cq

SOURCE=Path(__file__).resolve().parents[1]/'vendor'/'camera_gimbal_compact.step'
SHA='4dcd5d62558f3f9c046482fbacaf7f6eeab25f9bc6266d11a2fbbc7da955342f'
TOP=157

def check(ok,msg):
    if not ok:
        raise ValueError(msg)

def cylinder(pt,d,z,h):
    return cq.Solid.makeCylinder(d/2,h,(*pt,z))

def color(i):
    if i==13: return '#252c35'
    if i in (3,9): return '#205798'
    if i in (4,11): return '#344354'
    if i in (5,10): return '#f0ede3'
    return '#9daab6'

def gimbal(center):
    check(sha256(SOURCE.read_bytes()).hexdigest()==SHA,'云台 STEP 已改变，需重新核对零件和安装面')
    solids=cq.importers.importStep(str(SOURCE)).solids().vals()
    check(len(solids)==45 and all(s.isValid() for s in solids),'云台原件错误')
    # 底舵机耳片下表面 Y=-2.5，原厂镜头沿 −Z 朝前。
    def place(s):
        return (s.translate((0,2.5,0))
                .rotate((0,0,0),(1,0,0),90).rotate((0,0,0),(0,0,1),-90)
                .translate((*center,TOP)))
    parts={i:place(s) for i,s in enumerate(solids)}
    anchors=sorted({(round(e.arcCenter().x,5),round(e.arcCenter().y,5))
                    for e in parts[3].Edges() if e.geomType()=='CIRCLE'
                    and abs(e.arcCenter().z-TOP)<1e-5 and abs(e.radius()-1.1)<1e-5})
    check(len(anchors)==2 and abs(dist(*anchors)-28)<.01,'舵机安装孔距')
    b=cq.Compound.makeCompound(list(parts.values())).BoundingBox()
    check(abs(b.zmin-TOP+16)<.01 and abs(b.zmax-TOP-62)<.5,'云台安装高度')
    check(abs(parts[13].BoundingBox().ylen-32.6)<.01,'摄像头板宽')
    print(f'精巧云台 45 实体，含紧固件 {b.xlen:.3f}×{b.ylen:.3f}×{b.zlen:.3f}，板下 {TOP-b.zmin:.2f}，耳孔 {anchors}')
    # 从实际镜筒前缘读取光轴参考点，不等同于相机光心。
    lens=max((e.arcCenter().toTuple() for e in parts[13].Edges()
              if e.geomType()=='CIRCLE' and abs(e.radius()-7)<1e-5),key=lambda p:p[0])
    return parts,anchors,lens
