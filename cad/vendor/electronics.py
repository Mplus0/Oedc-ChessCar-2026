"""从厂家 STEP 读取控制板接口，并建立整车预览用的轻量器件。"""
from pathlib import Path
from math import dist
import numpy as np
import cadquery as cq

VENDOR=Path(__file__).resolve().parent
EPS=1e-5

MOUNT_HOLES=[(x,y) for x in (0,86) for y in (0,58)]
JPORTS=[523,526,564,587,682,726]

def check(ok, why):
    if not ok:
        raise ValueError(why)


def box(x0,x1,y0,y1,z0,z1,r=0):
    obj = cq.Workplane('XY').box(x1-x0,y1-y0,z1-z0,centered=False)
    if r:
        obj = obj.edges('|Z').fillet(r)
    return obj.translate((x0,y0,z0)).val()


def rect(center,dx,dy,lo,hi,r=0):
    x,y = center
    return box(x-dx/2,x+dx/2,y-dy/2,y+dy/2,lo,hi,r)


def disk(center,d,lo,hi):
    return cq.Solid.makeCylinder(d/2,hi-lo,(*center,lo))


def bounds(s):
    b = s.BoundingBox()
    return np.array([b.xmin,b.ymin,b.zmin,b.xmax,b.ymax,b.zmax])


def vendor_data():
    # 只使用实体提取 DCar 高度，排除裸曲线等辅助几何。保留 Jetson 的整体标称外廓。
    data = {}
    for name,file,n in [('Jetson','Jetson_Orin_Nano_P3768_DevKit.step',1393),
                        ('DCar','DCar_V3_Pro.step',810)]:
        print('校验原厂文件',file,flush=True)
        wp = cq.importers.importStep(str(VENDOR/file))
        solids = wp.solids().vals()
        check(len(solids)==n, name+' 版本变更，请重新映射接口')
        bb = np.array([bounds(s) for s in solids])
        low, high = bb[:,:3].min(axis=0),bb[:,3:].max(axis=0)
        data[name] = bb
        if name=='Jetson':
            overall = bounds(wp.val())
            check(np.allclose(overall,[-5.5,-18.87687,-4.90002,97.5,72,29.866],atol=.001),
                  'Jetson 外廓变更')
            check(np.allclose(bb[277],[89.46,3.6,-1.43,94.54,54.4,10.17],atol=.001)
                  and all(bb[i,1]<-18 for i in JPORTS),'Jetson 排针或接口边变更')
            data['outline'] = overall
            # 载板四孔由原装支架的四颗螺丝定位。去掉底座、原螺丝，另置天线。
            axes=set()
            for face in solids[274].Faces():
                if face.geomType()=='CYLINDER':
                    c=face._geomAdaptor().Cylinder()
                    if abs(c.Radius()-1.375)<EPS and abs(face.BoundingBox().zlen-1.57)<EPS:
                        axes.add(tuple(round(v,4) for v in c.Location().Coord()[:2]))
            check(set(MOUNT_HOLES)<=axes,'载板四孔变化')
            for x,y in MOUNT_HOLES:
                check(any(np.allclose((b[:2]+b[3:5])/2,(x,y),atol=.001)
                          for b in bb[1267:1271]),'原支架螺丝位置变化')
                tool=cq.Solid.makeCylinder(2.32,7,(x,y,-7))
                for i,b in enumerate(bb[:1380]):
                    if i in range(1266,1271) or b[2]>=-EPS or min(b[3]-x,x-b[0],b[4]-y,y-b[1])<-2.32:
                        continue
                    check(tool.intersect(solids[i]).Volume()<1e-6,f'铜柱碰背面器件 {i}')
            check(np.allclose(bb[274],[-4,-17,0,96,62,1.57],atol=.001),'载板尺寸变化')
            print('Jetson 载板 100×79，4×Ø2.75，孔距 86×58，接口 +Y，天线另置')
        else:
            check(np.allclose(high-low,[93.2,60.6,22.5],atol=.001)
                  and bb[570,1]<-27 and bb[473,0]<-43 and bb[474,3]>43,'DCar 外形或接口方向变化')
            # 原厂 Z 正向指向底面。底壳内轮廓用于检查当前绑带固定方案。
            shell = solids[int(np.argmax(bb[:,3]-bb[:,0]))]
            bottom = max((f for f in shell.Faces() if f.geomType()=='PLANE'
                          and abs(f.BoundingBox().zmin-high[2])<EPS),key=lambda f:f.Area())
            holes = []
            for loop in bottom.innerWires():
                edges = loop.Edges()
                if all(e.geomType()=='CIRCLE' and 1.2<=e.radius()<=1.8 for e in edges):
                    x,y,_ = edges[0].arcCenter().toTuple()
                    if all(dist(e.arcCenter().toTuple(),(x,y,high[2]))<.001 for e in edges):
                        holes.append((x,y))
            check(len(holes)!=4, 'DCar 底孔变更，请重新核对安装方式')
            print(f'DCar 实体 {high-low}，底面内轮廓 {len(bottom.innerWires())}，M3 候选 {len(holes)}',
                  '采用 L 挡块及两组扎带槽')
        del wp, solids
    return data


def controllers(jet_origin,dc_center,switch,*,z_dcar,z_jetson,z_switches):
    data=vendor_data()
    # 使用原厂接口的独立包围盒，保留实际位置。忽略焊脚、线缆、板上细小元器件。
    jet,dc = data['Jetson'],data['DCar']
    outline = data['outline']
    # 先在局部坐标绘制，Jetson 绕 Z 转 180°，DCar 原厂 (Y,X,−Z) 对应车体 (X,Y,Z)。Z 取 PCB 下表面。
    ox,oy,oz = 0,0,z_jetson
    def jb(i):
        x,y,z,u,v,w = jet[i]
        return (ox-u,ox-x,oy-v,oy-y,oz+z,oz+w)
    def db(i):
        x,y,z,u,v,w = dc[i]
        return (y,v,x,u,z_dcar+14.5-w,z_dcar+14.5-z)
    dark, silver, green = '#272f39','#b3bdc5','#216f60'
    items = {}
    def add(k,obj,color):
        items[k] = (obj,color)
    pcb=box(*jb(274)).cut(*[disk((-x,-y),2.75,oz-1,oz+3) for x,y in MOUNT_HOLES])
    add('Jetson_PCB',pcb,green)
    add('SSD',box(*jb(1377)),dark)
    for idx,i in enumerate(JPORTS):
        x,u,y,v,z,w = jb(i)
        if i==682:
            # 原始整体最外边超出 RJ45 实体 0.127 mm，保留该包络。
            v = oy-outline[1]
        add(f'IO_{i}',box(x,u,y,v,oz+1.57,w),dark if idx==0 else silver)
    x,u,y,v,z,w = jb(277)
    # 裸露 2×20 排针，外廓沿用原厂 STEP，绝缘座高度和针宽用于示意。
    seat=box(x,u,y,v,oz+1.57,oz+4.1)
    pins=[rect((x+1.27+row*2.54,y+1.27+i*2.54),.64,.64,oz+4.1,w)
          for row in range(2) for i in range(20)]
    add('GPIO40',seat.fuse(*pins).clean(),dark)
    x,u,y,v,z,w = jb(268)
    add('Orin',box(*jb(2)),green)
    add('heatsink',box(x,u,y,v,oz+12.34,w-10),dark)
    fan = ((x+u)/2,(y+v)/2)
    shell = box(x,u,y,v,w-10,w,2).cut(disk(fan,34,w-11,w+1))
    add('fan_guard',shell,'#424b52')
    add('fan_motor',disk(fan,13,w-10,w-.5),dark)
    for i in range(9):
        blade = box(fan[0]+6.6,fan[0]+16,fan[1]-1.8,fan[1]+1.8,w-8,w-1,1)
        add(f'fan_{i}',blade.rotate((*fan,0),(*fan,1),40*i),dark)

    for key,(part,color) in list(items.items()):
        items[key]=(part.translate((*jet_origin,0)),color)
    # DCar 外壳以底板及边框表示，保留四组左右排线、中央电源及前端插座。
    dx,du,dy,dv,_,_=db(805)
    add('DCar_floor',box(dx,du,dy,dv,z_dcar,z_dcar+4.5,4.3),'#d8dfe1')
    # 轻量侧壁只画至插口下沿。外围干涉按整壳包络，壳内通道用原厂实体校验。
    for sy in [-1,1]:
        add('rim_'+str(sy),rect((0,sy*45.8),48,1.6,z_dcar+4.5,z_dcar+8),'#d8dfe1')
    x,u,y,v,z,w=db(186)
    add('DCar_PCB',box(x,u,y,v,z,w),dark)
    for i in (399,413,427,441,473,474,475,476,619,620,570,669):
        x,u,y,v,_,high=db(i)
        add(f'DCar_port_{i}',box(x,u,y,v,w,high),'#edad34' if i==570 else '#f1e9cf')
    x,u,y,v,z,high=db(806)
    add('DCar_cover',box(x,u,y,v,z_dcar+14.5,high,2),'#e4e7eb')
    add('DCar_screen',rect((.7,0),31,41,high-.8,high,1),dark)
    # 屏面嵌入盖板。
    items['DCar_cover'] = (items['DCar_cover'][0].cut(items['DCar_screen'][0]),'#e4e7eb')
    for k,(shape,color) in list(items.items()):
        if k.startswith(('DCar','rim_')):
            items[k]=(shape.translate((*dc_center,0)),color)
    # 从板底起算下探深度，给端子留出整板厚的余量。
    t = z_switches
    b = t-4
    black = '#222933'
    items.update({
        'JD03_lower':(rect(switch,35.8,29.8,b-31.6,b),black),
        'JD03_stem':(rect(switch,22,30,b,t),black),
        'JD03_frame':(rect(switch,29.8,35.8,t,t+3,2),black),
        'JD03_rocker':(rect(switch,19.3,27.6,t+3,t+9.6,1),'#444e5b')
    })
    return items


def check_dcar_openings():
    """在厂家坐标下检查插座至外壳口的直通截面。量规不代表实际插头尺寸。"""
    solids=cq.importers.importStep(str(VENDOR/'DCar_V3_Pro.step')).solids().vals()
    check(len(solids)==810,'DCar 版本变更，请重新映射接口')
    bb=np.array([bounds(s) for s in solids])
    for name,i in [('M1',476),('M2',473),('M3',475),('M4',474),('XT30',570),('Type-C',669)]:
        x,y,z,u,v,w=bb[i]
        if name=='XT30':
            gauge=box(-5.5,5.5,-30.3,y,1.25,5.75)
        elif name=='Type-C':
            center=(x+u)/2
            gauge=box(center-5,center+5,v,30.3,w-6,w)
        else:
            lo,hi=(u,46.6) if x>0 else (-46.6,x)
            center=(y+v)/2
            gauge=box(lo,hi,center-6.5,center+6.5,1.5,5.5)
        b=bounds(gauge)
        for j,a in enumerate(bb):
            if min(np.minimum(b[3:],a[3:])-np.maximum(b[:3],a[:3]))>EPS:
                check(abs(gauge.intersect(solids[j]).Volume())<1e-6,f'{name} 壳内量规碰实体 {j}')
    print('DCar 厂家 STEP 壳内直通量规通过（mm）：M1～M4 13×4，XT30 11×4.5，Type-C 10×6。实物插头待核。')


if __name__=='__main__':
    check_dcar_openings()
