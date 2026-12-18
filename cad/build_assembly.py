"""生成并排式 P3、独立 P4 与两款整车总装。"""
from pathlib import Path
from itertools import product, combinations
from math import sqrt,dist
from functools import lru_cache
import cadquery as cq
import numpy as np
import trimesh

from vendor.electronics import controllers, lidar

CAD=Path(__file__).resolve().parent
ROOT=CAD/"assembly"
DC=(39.1,56.8)
JET=(0,-43.6)
ESTOP=(-33,71)
LOGIC=(-34,33)
CAMERA=(-90,0)
P5=[(CAMERA[0]+dx,CAMERA[1]+dy) for dx,dy in product((-10,10),(-12,12))]
LASER=80.
POSTS=[(x,s*y) for x,y in [(-102,76),(0,78),(102,76)] for s in (-1,1)]
FEET=list(product((LASER-23,LASER+23),(-10,10)))
M2=list(product((LASER-14.1,LASER+14.1),(-14.1,14.1)))
TIES=list(product((-11.5,89.7),(40,73)))+list(product((-56.5,56.5),(-20,-81)))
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
    p=block(0,0,218,184,64,4,6)
    ribs=[]
    # DCar 四角，端面中段敞开给电机插座。电源口朝 +Y，避开 Jetson 供电插头。
    for sx,sy in product((-1,1),repeat=2):
        x,y=DC[0]+sx*47.1,DC[1]+sy*30.8
        ribs.extend([block(x+1.25*sx,y-2*sy,2.5,9,68,4),
                     block(x-4* sx,y+1.25*sy,13,2.5,68,4)])
    # Jetson 40-pin 侧只挡两端。接口朝车身中间。
    for x in (-37,0,37):
        ribs.append(block(x,-90.75,18,2.5,68,5))
    for y in (-31,-48,-66):
        ribs.append(block(53.25,y,2.5,10,68,5))
    for y in (-7,-73):
        ribs.append(block(-53.25,y,2.5,9,68,5))
    p=p.fuse(*ribs).clean()
    cuts=[cyl(t,3.4,63,6) for t in POSTS+FEET+P5]
    cuts += [cyl(t,6.2,66,3) for t in POSTS]
    cuts += [cyl(ESTOP,22.4,63,6),block(*LOGIC,30.3,22.3,63,6)]
    cuts += [block(*pt,3.5,10,63,6,1.5) for pt in TIES]
    # 中央线槽中间保留横筋；前部独立雷达线槽，两端电机线及右侧扩展线槽。
    channels=[(-25,12.5,45,11),(25,14,43,14),(80,0,17,12),
              (-62,37,13,24),(94,56,16,17),(78,-55,20,35),(-84,-45,13,33)]
    cuts += [block(*spec,63,6,3) for spec in channels]
    return p.cut(*cuts).clean()

def platform():
    p=block(LASER,0,54,44,93,5,4)
    cuts=[cyl((LASER,0),16,92,7)]
    cuts += [cyl(t,2.3,92,7) for t in M2]
    cuts += [cyl(t,3.4,92,7) for t in FEET]
    return p.cut(*cuts).clean()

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

def main():
    (ROOT/'step').mkdir(parents=True,exist_ok=True)
    p=export('p3_top_plate','P3_top_plate',plate(),64)
    deck=export('p4_lidar_mount','P4_lidar_mount',platform(),93)
    p2=load('p2_chassis','P2_assembly_preview')
    base={k.name:k.toCompound() for k in p2.children}
    require(len(base)==11,'P2 版本变更')
    for pts,d,z,obj in [(POSTS,3.4,4,base['plate']),(POSTS+FEET+P5,3.4,64,p),
                         (POSTS,6.2,68,p),(FEET,3.4,93,deck),(M2,2.3,98,deck)]:
        match(pts,circles(obj,d,z))
    error=match(P5,circles(p,3.4,68))
    print(f'P5 四孔顶面最大偏差 {error:.6f} mm')
    print('六主柱、四雷达柱、四 M2 孔位校验通过')
    upper=cq.Assembly(name='Parallel')
    upper.add(p2,name='P2')
    items={}
    def add(name,shape,color):
        items[name]=shape
        upper.add(shape,name=name,color=cq.Color(color) if isinstance(color,str) else color)
    add('P3_parallel',p,'#526778')
    add('P4_standalone',deck,'#258d92')
    for i,t in enumerate(POSTS):
        add(f'main_post_{i}',post(t,4,60),'#cb9e4f')
    for i,t in enumerate(FEET):
        add(f'lidar_post_{i}',post(t,68,25),'#cb9e4f')
    for k,(shape,color) in controllers(JET,DC,ESTOP,LOGIC).items():
        add(k,shape,color)
    for k,(shape,color) in lidar(LASER).items():
        add(k,shape,color)
    require({'T_MINI_base','T_MINI_rotor','scan_plane','rear_socket'}<=items.keys(),'雷达缺件')
    for k,a in items.items():
        require(a.isValid(),k)
        for n,b in base.items():
            clear(a,b,k+'/'+n)
    for (k,a),(n,b) in combinations(items.items(),2):
        clear(a,b,k+'/'+n)
    # P5 仅校验安装面和板下紧固件空间，不将假想支架导出至装配。
    pad=block(*CAMERA,32,36,68,6)
    contact=block(*CAMERA,32,36,64,4).intersect(p).Volume()
    require(abs(contact-(32*36-4*np.pi*1.7**2)*4)<.001,'P5 底座不平整或有额外开口')
    for name,obj in items.items():
        clear(pad,obj,'P5/'+name)
    for pt in P5:
        nut=cyl(pt,8,54,10)
        for name,obj in {**base,**items}.items():
            clear(nut,obj,'P5 板下/'+name)
    print('P5 32 × 36 安装面及四孔板下 Ø8 × 10 空间通过')
    # 额外检查两个整机包围盒，避免轻量模型空隙造成漏检。
    dc=block(*DC,93.2,60.6,68,22.5)
    jet=block(*JET,103,90.87688,68,34.76602)
    for k,v in items.items():
        if k.startswith(('P3','P4','lidar_post','E_stop','JD03','T_MINI')):
            clear(v,dc,k+' / DCar')
            clear(v,jet,k+' / Jetson')
    for key in ['JD03_lower','E_stop_lower']:
        s=items[key]
        gap,nearest=min((s.distance(t),n) for n,t in base.items())
        col=min(s.distance(items[f'main_post_{i}']) for i in range(6))
        print(f'{key} 距 {nearest} {gap:.2f} mm，距主柱 {col:.2f} mm')
        # 急停底缘 Z=11.1，局部跨过 Z=10 的窄边筋，单独核对其余器件。
        if key=='E_stop_lower':
            require(s.distance(base['plate'])>=1.1-TOL,'急停至边筋间隙不足')
            gap=min(s.distance(t) for n,t in base.items() if n!='plate')
            print(f'急停距其余底层器件 {gap:.2f} mm')
        require(min(gap,col)>2,'底部净距偏小')
    gap=bbox(dc)[1]-bbox(jet)[4]
    print(f'板间净宽 {gap:.2f} mm，雷达台到 DCar 包络 {deck.distance(dc):.2f} mm')
    require(gap>24 and bbox(deck)[4]<bbox(dc)[1] and bbox(deck)[0]>bbox(jet)[3],'雷达台遮挡')
    oled_gap=items['E_stop'].distance(items['OLED_HAT'])
    print(f'急停与 OLED 间距 {oled_gap:.2f} mm')
    require(oled_gap>4,'急停净距不足')
    # 独立测量各插头沿插接轴线的直线预留，尚未计线束弯折和插壳加宽。
    for label,a in items.items():
        if not (label.startswith('IO_') or label=='DCar_port_570'):
            continue
        x0,y0,z0,x1,y1,z1=bbox(a)
        length = 24 if label=='DCar_port_570' else 20
        proxy=block((x0+x1)/2,y1+length/2,x1-x0,length,z0,z1-z0)
        require(y1+length<=123.4,'线束超出轮廓')
        for k,v in items.items():
            if k!=label:
                clear(proxy,v,label+' 预留 / '+k)
    print('Jetson 六个接口直出 20 mm、DCar 电源直出 24 mm 空间通过')
    # DCar、Jetson 顶部维护空间，雷达与 HAT 不可占用风扇和屏幕的上方。
    for label in ['fan_guard','DCar_cover']:
        x0,y0,z0,x1,y1,z1=bbox(items[label])
        keep=block((x0+x1)/2,(y0+y1)/2,x1-x0,y1-y0,z1,50)
        for k,v in items.items():
            if k!='scan_plane':
                clear(keep,v,label+' 上方 / '+k)
    require(abs(bbox(items['scan_plane'])[2]+.42-124.3)<TOL,'扫描高度')
    body=[v for k,v in items.items() if k!='scan_plane']
    for code in ['P1B','P1C']:
        mobile=load('p1_pusher',code+'_on_P2_preview')
        demo=cq.Assembly(name=code+'_parallel')
        demo.add(upper,name='P2_P3_P4')
        chassis=[]
        for node in mobile.children:
            if node.name in ['P2','ground'] or node.name.startswith('piece_'):
                continue
            s=node.toCompound()
            chassis.append(s)
            for k,a in items.items():
                clear(s,a,k+'/'+node.name)
            demo.add(node,name=node.name)
        require(len(chassis)==9,'缺轮组或推板')
        path=ROOT/'step'/(code+'_full.step')
        demo.export(str(path))
        read=cq.Assembly.load(str(path)).toCompound()
        require(read.isValid() and len(read.Solids())==len(demo.toCompound().Solids()),'总装 STEP')
        b=cq.Compound.makeCompound(body+chassis+[p2.toCompound()]).BoundingBox()
        require(b.xlen<=285 and b.ylen<=250 and abs(b.zlen-141.9)<TOL,'包络超限')
        print(f'{code} 无正体积干涉，整车 {b.xlen:.3f} × {b.ylen:.3f} × {b.zlen:.3f} mm')
    print('全部通过')

if __name__=='__main__':
    main()
