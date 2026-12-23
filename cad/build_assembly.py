"""V3 双层直装与三款深铲总装。"""
from pathlib import Path
from itertools import product, combinations
from math import sqrt,dist
from functools import lru_cache
import cadquery as cq
import numpy as np
import trimesh

from p5_camera import gimbal as cam, two_post as mount
from vendor.electronics import controllers, MOUNT_HOLES
from p2_chassis.build_p2_chassis import POST as POSTS, TRAVEL, LOCK
from p1_pusher.build_p1_pusher import FACE, VARIANTS, width_limit

CAD=Path(__file__).resolve().parent
ROOT=CAD/"assembly"
# 两板同心，Jetson 原厂 PCB 中心 (46,22.5)，绕 Z 转 180°。
DC=(-6,16)
JET=(DC[0]+46,DC[1]+22.5)
PCB_Z=88
LOGIC=(0,-74)
CAMERA=mount.BASE[:2]
UPPER=[(JET[0]-x,JET[1]-y) for x,y in MOUNT_HOLES]
ANTENNAS=[(-77,-44),(-77,44)]
FEEDS=[(DC[0]-1,DC[1]+sy*55) for sy in (-1,1)]
P5=mount.FEET
LEGACY=list(product((59,79),(-12,12)))  # 与试装中板兼容
TOL=1e-5

def require(ok,message):
    if not ok:
        raise ValueError(message)

def block(x,y,a,b,z,h,r=0):
    p=cq.Workplane('XY',origin=(x,y,z)).rect(a,b).extrude(h)
    if r:
        p=p.edges('|Z').fillet(r)
    return p.val()

def cyl(pt,d,z,h):
    return cq.Solid.makeCylinder(d/2,h,(*pt,z))

def post(pt,z,h):
    return (cq.Workplane('XY',origin=(*pt,z)).polygon(6,11/sqrt(3)).extrude(h)
            .val().cut(cyl(pt,2.5,z-1,h+2)))

def plate():
    z=49
    ribs=[]
    cuts=[cyl(t,2.8,z-1,6) for t in UPPER]
    p=block(0,0,172,172,z,4,6).fuse(block(0,-80,40,24,z,4,4))
    cuts += [cyl(t,3.4,z-1,6) for t in POSTS+P5+LEGACY]
    cuts += [block(*LOGIC,22.3,30.3,z-1,6)]
    for sx,sy in product((-1,1),repeat=2):
        x,y=DC[0]+sx*30.8,DC[1]+sy*47.1
        ribs.extend([block(x+sx,y-5*sy,2,11,53,4),
                     block(x-2*sx,y+1.25*sy,5,2.5,53,4)])
    ties=product((DC[0]-35,DC[0]+35),(DC[1]-16,DC[1]+16))
    channels=[(*pt,52,10) for pt in FEEDS]
    channels += [(*DC,39,66),(-59,17,16,52),(51,17,11,50),
                 (-52,-45,31,42),(52,-50,42,38),
                 (-53,68,30,20),(55,68,32,20),(0,-22,32,8)]
    cuts += [block(*pt,3.5,10,z-1,6,1.5) for pt in ties]
    cuts += [block(*spec,z-1,6,3) for spec in channels]
    return p.fuse(*ribs).cut(*cuts).clean()

def circles(s,d,z):
    return [e.arcCenter().toTuple()[:2] for e in s.Edges() if e.geomType()=='CIRCLE'
            and e.IsClosed() and abs(e.radius()*2-d)<TOL and abs(e.arcCenter().z-z)<TOL]

def match(points,found):
    error=max(min(dist(a,b) for b in found) for a in points)
    require(error<.001,f'孔位误差 {error} mm')
    return error

def export(folder,name,s,z):
    out=CAD/folder
    for sub in ("step","stl"):
        (out/sub).mkdir(parents=True,exist_ok=True)
    path=out/'step'/(name+'.step')
    require(s.isValid() and len(s.Solids())==1,name+' 源实体')
    s.exportStep(str(path))
    r=cq.importers.importStep(str(path)).val()
    require(r.isValid() and len(r.Solids())==1 and abs(s.Volume()-r.Volume())<.001,name+' STEP')
    path=out/'stl'/(name+'.stl')
    r.translate((0,0,-z)).exportStl(str(path),tolerance=.008,angularTolerance=.055,relative=False)
    m=trimesh.load_mesh(path,process=True)
    require(m.is_volume and m.is_watertight and m.body_count==1 and abs(m.bounds[0,2])<TOL
            and m.nondegenerate_faces().all() and np.all(np.bincount(m.edges_unique_inverse)==2)
            and abs(m.volume/r.Volume()-1)<.001,name+' STL')
    print(name, '单实体，水密且无退化面，估重 %.2f g'%(r.Volume()*.55*.00125))
    return r

@lru_cache(maxsize=500)
def bbox(s):
    b=s.BoundingBox()
    return np.array([b.xmin,b.ymin,b.zmin,b.xmax,b.ymax,b.zmax])

def clear(a,b,label):
    u,v=bbox(a),bbox(b)
    if min(np.minimum(u[3:],v[3:])-np.maximum(u[:3],v[:3]))>TOL:
        vol=a.intersect(b).Volume()
        require(abs(vol)<1e-6,f'{label} 干涉 {vol:.4f} mm³')

def load(folder,filename):
    return cq.Assembly.load(str(CAD/folder/'step'/(filename+'.step')))

def check_removal(parts):
    """以矩形包络的连续并集校验左移和下取两段，锁钉先独立取下。"""
    moving={'battery','tray','strap_0','strap_1'}
    fixed={k:v for k,v in parts.items() if k not in moving and not k.startswith('lock_')}
    for i,pt in enumerate(LOCK):
        lock=bbox(parts[f'lock_{i}'])
        require(abs(lock[2]-.5)<TOL and abs(lock[5]-9)<TOL,'M3×6 锁钉位置')
        # 额外保留原 Ø10×3 快拆锁钉的拆卸空间。
        for k,v in {**fixed,**{n:parts[n] for n in moving}}.items():
            clear(cyl(pt,10,-55,58),v,'螺头下取/'+k)
            clear(cyl(pt,3,-55,65),v,'螺杆下取/'+k)
    # x0, x1, y0, y1, z0, z1。边界涵盖绑带搭接、插舌和两只锁耳。
    boxes=[(-25,25,-58.5,58.5,0,10),(-21,21,-55,55,10,38)]
    for x,_ in LOCK:
        boxes.extend([(x-5,x+5,-63,-58.5,1.6,4),(x-6,x+6,58.5,73,3,6)])
    def box(b):
        x,u,y,v,z,w=b
        return cq.Solid.makeBox(u-x,v-y,w-z,(x,y,z))
    bounds=[box(b) for b in boxes]
    for k in moving:
        require(abs(parts[k].cut(*bounds).Volume())<1e-6,k+' 超出拆卸包络')
    for x,u,y,v,z,w in boxes:
        for step,area in [('左移',box((x,u,y,v+TRAVEL,z,w))),
                          ('下取',box((x,u,y+TRAVEL,v+TRAVEL,z-55,w)))]:
            for k,s in fixed.items():
                clear(area,s,'带电池托盘'+step+'/'+k)
    require(parts['tray'].translate((0,0,-1)).intersect(parts['plate']).Volume()>1,
            '插舌未防脱')
    print(f'两锁钉可下取，插舌防脱；含电池与两绑带沿 +Y 平移 {TRAVEL} 再沿 −Z 下取 55，连续包络通过')

def main():
    (ROOT/'step').mkdir(parents=True,exist_ok=True)
    mid=export('p3_top_plate','P3_middle_plate',plate(),49)
    p2=load('p2_chassis','P2_assembly_preview')
    base={k.name:k.toCompound() for k in p2.children}
    require(len(base)==15,'P2 缺件')
    for pts,d,z,obj in [(POSTS,3.4,4,base['plate']),(POSTS+P5+LEGACY,3.4,49,mid),
                        (UPPER,2.8,53,mid)]:
        match(pts,circles(obj,d,z))
    require(abs(mid.BoundingBox().zmin-49)<TOL,'层高')
    print('下层六柱、Jetson 四铜柱、P5 孔位通过')
    upper=cq.Assembly(name='V3')
    upper.add(p2,name='P2')
    items=base.copy()
    def add(name,shape,color):
        require(shape.isValid(),name)
        items[name]=shape
        upper.add(shape,name=name,color=cq.Color(color))
    add('L2',mid,'#507588')
    for i,t in enumerate(ANTENNAS):
        add(f'WiFi_{i}',block(*t,11,48,53,1),'#252c35')
        require(abs(block(*t,11,48,49,4).intersect(mid).Volume()-11*48*4)<.001,'天线贴面')
    for i,t in enumerate(POSTS):
        add(f'lower_{i}',post(t,4,45),'#cb9e4f')
    for i,t in enumerate(UPPER):
        brass=(cq.Workplane('XY',origin=(*t,53)).polygon(6,8/sqrt(3))
               .extrude(PCB_Z-53).val().cut(cyl(t,2.05,52,PCB_Z-51)))
        add(f'upper_{i}',brass,'#cb9e4f')
    electronics=controllers(JET,DC,LOGIC,z_dcar=53,z_jetson=PCB_Z,z_switches=53)
    for k,(shape,color) in electronics.items():
        add(k,shape,color)
    dc=block(*DC,60.6,93.2,53,22.5)
    match(UPPER,circles(items['Jetson_PCB'],2.75,PCB_Z))
    for label in ('Jetson_PCB','DCar_floor'):
        bb=bbox(items[label])
        center=(bb[:2]+bb[3:5])/2
        print(f'{label} 中心 X={center[0]:.3f}，Y={center[1]:.3f} mm')
        require(abs(center[1]-DC[1])<TOL and abs(center[0]-DC[0])<TOL,'控制板未对中')
    jet=block(*DC,100,79,PCB_Z,29.866)
    # 背面按 5 mm 整体保留，四根铜柱对应原厂螺钉位。
    back=block(*DC,100,79,PCB_Z-5,5)
    require(back.distance(dc)>=7.5-TOL,'Jetson 背面净空')
    print('无顶板，M2.5×35 铜柱，载板下方保留 5 mm，至 DCar 余 7.5 mm')
    core=list(items.values())
    raw,anchors,lens=cam.gimbal(CAMERA)
    parts={i:mount.slope(s) for i,s in raw.items()}
    adapter=export('p5_camera','P5_saddle',mount.saddle(anchors),138)
    match(P5,circles(adapter,3.4,138))
    match(anchors,circles(mount.slope(adapter,-30),2.5,153))
    add('P5_saddle',adapter,'#14797c')
    for i,t in enumerate(P5):
        add(f'P5_post_{i}',cyl(t,8,53,85).cut(cyl(t,2.5,52,87)),'#9faeb8')
    # 厂家组件内部为原始配合关系，整体校验与自制板及车体的外部干涉。
    module=cq.Assembly(name='P5_camera')
    for i,s in parts.items():
        module.add(s,name=f'unit_{i}',color=cq.Color(cam.color(i)))
    upper.add(module,name='P5_camera')
    items['P5_camera']=module.toCompound()
    reserved={f'cam_screw_{i}':mount.slope(cyl(t,4.5,150.5,2.5)) for i,t in enumerate(anchors)}
    reserved.update({f'cam_head_{i}':cyl(t,6,146,2.5) for i,t in enumerate(P5)})
    reserved.update({f'servo_head_{i}':mount.slope(cyl(t,4,159.5,2)) for i,t in enumerate(anchors)})
    # 六根下柱的螺头位于板上，四根铜柱由板下锁紧。
    reserved.update({f'lower_head_{i}':cyl(t,6.2,53,2.5) for i,t in enumerate(POSTS)})
    reserved.update({f'upper_head_{i}':cyl(t,6.2,46.5,2.5) for i,t in enumerate(UPPER)})
    reserved.update({f'nut_{i}':cyl(t,8,39,10) for i,t in enumerate(P5)})
    reserved.update({f'pcb_head_{i}':cyl(t,5,PCB_Z+1.57,2) for i,t in enumerate(UPPER)})
    for t in P5:
        contact=cyl(t,9,49,4).intersect(mid).Volume()
        require(abs(contact-np.pi*(4.5**2-1.7**2)*4)<.001,'P5 柱脚支承')
    for n,s in {**items,**reserved}.items():
        if n not in electronics or n.startswith('JD03'):
            clear(s,dc,n+'/DCar 包络')
            if not n.startswith('pcb_head_'):
                clear(s,jet,n+'/Jetson 包络')
            if not n.startswith('upper_'):
                clear(s,back,n+'/背面预留')
    name='JD03_lower'
    gaps=[(items[name].distance(s),k) for k,s in
          {**base,'DCar':dc,
           **{k:v for k,v in items.items() if k.startswith(('upper_','lower_'))}}.items()]
    nearest,key=min(gaps)
    l1=min(g for g,k in gaps if k in base)
    print(f'{name} 距 {key} {nearest:.2f} mm，距 L1 {l1:.2f} mm')
    require(min(gaps)[0]>2,'开关净距')
    require(abs(bbox(items[name])[2]-17.4)<TOL and
            abs(bbox(items['JD03_frame'])[2]-53)<TOL,'开关安装面')
    seat=block(*LOGIC,29.8,35.8,49,4).intersect(mid).Volume()
    require(abs(seat-(29.8*35.8-22.3*30.3)*4)<.001,'开关框支承面')
    require(bbox(items[name])[1]>-93 and bbox(items[name])[4]<-55,'开关超出电机间区域')
    print('开关框贴合 L2 顶面 Z=53，下体底端 Z=17.4，上方预留 32×40')

    for side in ('FR','RR'):
        gap=items[name].distance(base[side+'_MG513P30'])
        require(gap>2,'开关至电机')
        print(f'开关下体至 {side} 电机 {gap:.2f} mm')
    print('P5 两柱孔、斜座四孔、舵机窗口、板下 Ø8×10 通过')
    for k,s in items.items():
        x,y,z,u,v,w=bbox(s)
        if k.startswith('IO_') or k=='DCar_port_570':
            length=20 if k.startswith('IO_') else 24
            if k.startswith('IO_'):
                require(v+length<=86,'Jetson 插头越界')
                reserved[k+'_plug']=block((x+u)/2,v+length/2,u-x,length,z,w-z)
            else:
                length+=x-(DC[0]-30.3)
                require(x-length>=-86,'XT30 插头越界')
                reserved[k+'_plug']=block(x-length/2,(y+v)/2,length,v-y,z,w-z)
        if k=='JD03_rocker':
            reserved['switch_access']=block(*LOGIC,32,40,w,240-w)
        if k=='GPIO40':
            # 按原厂排针全长检查插线空间。
            reserved['gpio_access']=block((x+u)/2,(y+v)/2,8,54,w,20)
        if k=='fan_guard':
            reserved[k+'_access']=block((x+u)/2,(y+v)/2,u-x,v-y,w,240-w)
    # 从插座面起保守覆盖到壳外指定距离。壳内实际通道另见 check_dcar_openings。
    x,y,z,u,v,w=bbox(items['DCar_port_669'])
    length=DC[0]+30.3+14-u
    reserved['type_c']=block(u+length/2,(y+v)/2,length,10,z,6)
    for motor,i,sy,sx in [('M1',476,1,1),('M4',474,1,-1),('M2',473,-1,1),('M3',475,-1,-1)]:
        x,y,z,u,v,w=bbox(items[f'DCar_port_{i}'])
        edge=v if sy>0 else y
        require(sy*(edge-DC[1])>43 and sx*((x+u)/2-DC[0])>0,motor+' 插座方向')
        length=46.6+16-sy*(edge-DC[1])
        reserved[motor+'_plug']=block((x+u)/2,edge+sy*length/2,u-x,length,z,w-z)
    for i,pt in enumerate(FEEDS):
        reserved[f'feedthrough_{i}']=block(*pt,49,7,45,12)
    require(len(reserved)==39,'预留区数量')
    common={**items,**reserved}
    for (k,a),(n,b) in combinations(common.items(),2):
        clear(a,b,k+'/'+n)
    print('全车共用件、P5、Jetson 6×20、XT30 −X 24、M1/M4 +Y 与 M2/M3 −Y 各 16、Type-C 14、下穿槽、GPIO40 上方 8×54×20、风扇和JD03-A1上方净空通过')
    mount.pitch_samples(raw,lens,FACE,{k:v for k,v in common.items() if k!='P5_camera'},clear)
    require(max(bbox(s)[5] for s in core)+10<=150,'无相机车高')
    for code in VARIANTS:
        mobile=load('p1_pusher',code+'_on_P2_preview')
        demo=cq.Assembly(name=code+'_V3')
        demo.add(upper,name='stack')
        extra={}
        for node in mobile.children:
            if node.name in ['P2','ground'] or node.name.startswith('piece_'):
                continue
            s=node.toCompound()
            for k,a in {**common,**extra}.items():
                clear(s,a,k+'/'+node.name)
            extra[node.name]=s
            demo.add(node,name=node.name)
        require(len(extra)==9 and code in extra,'缺轮组或推板')
        check_removal({**common,**extra})
        if code=='P1E':
            for side in ('FR','RR'):
                wheel=next(v for k,v in extra.items() if k.startswith(side+'_wheel_'))
                gap=wheel.distance(items[name])
                require(gap>2,'开关至车轮')
                print(f'开关下体至 {side} 麦轮 {gap:.2f} mm')
        path=ROOT/'step'/(code+'_full.step')
        demo.export(str(path))
        loaded=cq.Assembly.load(str(path))
        labels={name.split('/')[-1] for _,name,_,_ in loaded}
        require({'tray','strap_0','strap_1','lock_0','lock_1','P5_saddle','P5_post_0','P5_post_1',*(f'unit_{i}' for i in parts)}<=labels,'云台回读缺件')
        require('GPIO40' in labels and not any(n.startswith(('OLED_', 'HAT_')) for n in labels),
                '总装应保留裸排针并移除 OLED 扩展板')
        read=loaded.toCompound()
        require(read.isValid() and len(read.Solids())==len(demo.toCompound().Solids()),'总装 STEP')
        b=read.BoundingBox()
        require(b.xlen<=285 and b.ylen<=width_limit(code)+TOL and b.zlen<=240,'包络超限')
        print(f'{code} 云台与车身无正体积干涉，整车 {b.xlen:.3f} × {b.ylen:.3f} × {b.zlen:.3f} mm')
    print('全部通过，包络及干涉检查含 P5 双柱前倾 30°、舵机零位，不含外挂稳压模块和实际线束')

if __name__=='__main__':
    main()
