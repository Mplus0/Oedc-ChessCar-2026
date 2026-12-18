"""从厂家 STEP 读取控制板接口，并建立整车预览用的轻量器件。"""
from pathlib import Path
from math import dist
import numpy as np
import cadquery as cq

VENDOR=Path(__file__).resolve().parent
EPS=1e-5
TOP=68.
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
            print(f'Jetson 整体 {overall[3:]-overall[:3]}，绕 Z 旋转 180°，接口 +Y，40-pin −X')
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


def controllers(jet_center,dc_center,stop,switch):
    data=vendor_data()
    # 使用原厂接口的独立包围盒，保留实际位置。忽略焊脚、线缆、板上细小元器件。
    jet,dc = data['Jetson'],data['DCar']
    outline = data['outline']
    ox,oy,oz = jet_center[0]+(outline[0]+outline[3])/2, jet_center[1]+(outline[1]+outline[4])/2, TOP-outline[2]
    def jb(i):
        x,y,z,u,v,w = jet[i]
        return (ox-u,ox-x,oy-v,oy-y,oz+z,oz+w)
    def db(i):
        x,y,z,u,v,w = dc[i]
        return (y,v,x,u,82.5-w,82.5-z)
    dark, silver, green = '#272f39','#b3bdc5','#216f60'
    items = {}
    def add(k,obj,color):
        items[k] = (obj,color)
    x,u,y,v,z,w = jb(1266)
    add('Jetson_base',box(x,u,y,v,TOP,oz,2),dark)
    add('Jetson_PCB',box(*jb(274)),green)
    for idx,i in enumerate(JPORTS):
        x,u,y,v,z,w = jb(i)
        if i==682:
            # 原始整体最外边超出 RJ45 实体 0.127 mm，保留该包络。
            v = oy-outline[1]
        add(f'IO_{i}',box(x,u,y,v,oz+1.57,w),dark if idx==0 else silver)
    x,u,y,v,z,w = jb(277)
    add('GPIO40',box(x,u,y,v,oz+1.57,w),dark)
    # 排针靠 HAT 长边，板朝尾端伸展。插座高度与显示屏厚度为预留值。
    hx,hy = (x+u)/2,(y+v)/2
    add('HAT_socket',rect((hx,hy),5.08,50.8,w,w+3),dark)
    add('OLED_HAT',rect((hx-11.6,hy),30.2,65,w+3,w+4.6,2), '#225395')
    add('OLED_window',rect((hx-12,hy),18,34,w+4.6,w+7.6,1),'#101e29')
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

    # DCar 外壳以底板及边框表示，保留四组左右排线、中央电源及前端插座。
    dx,du,dy,dv,_,_=db(805)
    add('DCar_floor',box(dx,du,dy,dv,68,72.5,4.3),'#d8dfe1')
    for sy in [-1,1]:
        add('rim_'+str(sy),rect((0,sy*45.8),48,1.6,72.5,85),'#d8dfe1')
    x,u,y,v,z,w=db(186)
    add('DCar_PCB',box(x,u,y,v,z,w),dark)
    for i in (399,413,427,441,473,474,475,476,619,620,570):
        x,u,y,v,_,high=db(i)
        add(f'DCar_port_{i}',box(x,u,y,v,w,high),'#edad34' if i==570 else '#f1e9cf')
    x,u,y,v,z,high=db(806)
    add('DCar_cover',box(x,u,y,v,82.5,high,2),'#e4e7eb')
    add('DCar_screen',rect((.7,0),31,41,high-.8,high,1),dark)
    # 屏面嵌入盖板。
    items['DCar_cover'] = (items['DCar_cover'][0].cut(items['DCar_screen'][0]),'#e4e7eb')
    for k,(shape,color) in list(items.items()):
        if k.startswith(('DCar','rim_')):
            items[k]=(shape.rotate((0,0,0),(0,0,1),-90).translate((*dc_center,0)),color)
    black = '#222933'
    items.update({
        'E_stop_lower':(rect(stop,40,30,11.1,64),black),
        'E_stop_stem':(disk(stop,22,64,76),black),
        'E_stop':(disk(stop,40.2,76,98),'#ce242e'),
        'JD03_lower':(rect(switch,29.8,35.8,32.4,64),black),
        'JD03_stem':(rect(switch,30,22,64,68),black),
        'JD03_frame':(rect(switch,35.8,29.8,68,71,2),black),
        'JD03_rocker':(rect(switch,27.6,19.3,71,77.6,1),'#444e5b')
    })
    return items




def blank(x0,x1,y0,y1,z0,z1):
    return cq.Workplane('XY',origin=(x0,y0,z0)).box(x1-x0,y1-y0,z1-z0,centered=False)


def radial(x,y,r,lo,hi):
    return cq.Solid.makeCylinder(r,hi-lo,(x,y,lo))


def lidar(CX):
    TOP=98.
    CAP, SCAN=TOP+33.90, TOP+26.30
    # 参考 11 号尺寸图，排线口朝 -X。两颗对角通孔，另一对为底盲孔。
    shoulder = TOP+21.15
    body = blank(CX-19.3,CX+19.3,-19.3,19.3,TOP,shoulder).edges('|Z').fillet(4).val()
    socket = blank(CX-20,CX-16,-4.35,4.35,TOP+2.4,TOP+6.9).val()
    body = body.cut(socket)
    for sign in (-1,1):
        x,y = CX+sign*14.1,sign*14.1
        body = body.cut(radial(x,y,1.25,TOP-1,shoulder+1),
                        radial(x,y,2.4,TOP-1,TOP+12.3),
                        radial(x,y,1.79,shoulder-5.2,shoulder+1),
                        radial(CX+sign*15.7,-sign*15.7,1.25,TOP-1,TOP+7.2))
    head = (cq.Workplane('XY',origin=(CX,0,shoulder)).circle(18.1)
            .extrude(CAP-shoulder).edges('>Z').fillet(.8).val())
    # 激光中心的视觉标记，不纳入车体包络。
    ring = cq.Solid.makeTorus(87,.42,(CX,0,SCAN),(0,0,1))
    return {'T_MINI_base':(body,'#343a43'),'T_MINI_rotor':(head,'#161c23'),
            'rear_socket':(blank(CX-19,CX-16,-4,4,TOP+2.65,TOP+6.65).val(),'#e1d9c4'),
            'scan_plane':(ring,'#ff2424')}


