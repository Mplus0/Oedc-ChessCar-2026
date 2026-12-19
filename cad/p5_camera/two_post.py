"""P5 双柱前倾座，基准坐标为舵机耳片下表面中心。"""
from math import sqrt
import cadquery as cq
import numpy as np
from p5_camera.gimbal import cylinder as cyl, check as require

FEET=[(70,-23),(70,23)]
BASE=(55,0,157)
MOVING={*range(10,23),29,30,35,*range(37,45)}

def slope(s,angle=30):
    return s.rotate(BASE,(55,1,157),angle)

def saddle(anchors):
    plate=cq.Workplane('XY',origin=(55,0,153)).rect(24,40).extrude(4).val()
    slot=cq.Workplane('XY',origin=(55,0,151)).rect(13,24).extrude(8).val()
    deck=slope(plate.cut(slot,*[cyl(t,2.5,151,8) for t in anchors]))
    # 两侧三角筋连接倾斜面和水平锁紧面，避开舵机耳片。
    outline=[(43,138),(76,138),(76,146),(65,146),(65,157-10/sqrt(3)),
             (55-6*sqrt(3),163),(43,163-2*sqrt(3))]
    for y in (30,-17):
        rib=cq.Workplane('XZ',origin=(0,y,0)).polyline(outline).close().extrude(13).val()
        deck=deck.fuse(rib)
    return deck.cut(*[cyl(t,3.4,137,12) for t in FEET]).clean()

def projection(lens,down,face):
    # 镜筒前缘近似光心。对称直线投影视场，不假设厂商畸变模型。
    a=np.radians(down)
    c,s=np.cos(a),np.sin(a)
    for r in (0,33.5):
        t=np.linspace(0,2*np.pi,1440,endpoint=False)
        pts=np.vstack([np.column_stack((face+33.5+r*np.cos(t),y+r*np.sin(t),
                                        np.full_like(t,7))) for y in (-105,-35,35,105)])
        x,y,z=(pts-lens).T
        depth=x*c-z*s
        require(depth.min()>0,'目标在相机后方')
        fov=2*np.degrees(np.arctan(np.max(np.abs([y/depth,(x*s+z*c)/depth]),axis=1)))
        print('四棋心' if not r else '四棋面', '所需水平、垂直视场',fov.round(2))

def pitch_samples(parts, lens, face, obstacles, clear):
    """零偏航，绕厂模俯仰轴旋转。外部用装车坐标，内部用原件坐标。"""
    pivot=parts[18].BoundingBox().center
    end=pivot+cq.Vector(0,1,0)
    heights=[]
    for a in range(-30,46,5):
        moving={i:parts[i].rotate(pivot,end,a) for i in MOVING}
        for i in (*range(11,18),*range(37,45)):
            for j in (3,4,5,9):
                clear(moving[i],parts[j],f'俯仰 {a}° 套件 {i}/{j}')
        raised=[slope(v) for v in moving.values()]
        for obj in raised:
            for k,b in obstacles.items():
                clear(obj,b,f'俯仰 {a}° 与 {k}')
        h=max(o.BoundingBox().zmax for o in raised)+10
        heights.append(h)
        require(h<240,'俯仰超高')
        if a in (-20,0,45):
            eye=slope(cq.Vertex.makeVertex(*lens).rotate(pivot,end,a)).Center()
            print(f'舵机 {a:+d}°，镜头俯角约 {29.012+a:.1f}°，前缘离地 {eye.z+10:.2f} mm')
            if a==45:
                projection(np.array(eye.toTuple()),74.012,face)
                for y in (-105,-35,35,105):
                    ray=cq.Edge.makeLine(eye,(face+33.5,y,7))
                    require(all(ray.distance(b)>.01 for b in obstacles.values()),'遮挡棋心')
    print(f'零偏航 −30…45° 每 5° 抽检通过，最高 {max(heights):.3f} mm，近场四棋心连线通过')
