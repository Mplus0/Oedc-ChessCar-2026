"""从各模块的正式 STL 生成单车四棋打印包。"""
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

CAD = Path(__file__).resolve().parent
PARTS = [
    ('p2_chassis','P2_bottom_plate',1),
    ('p2_chassis','P2_battery_tray',1),
    ('p2_chassis','P2_motor_mount_A',2),
    ('p2_chassis','P2_motor_mount_B',2),
    ('p3_top_plate','P3_middle_plate',1),
    ('p5_camera','P5_saddle',1),
    ('p1_pusher','P1E',1),
]

def pack():
    target=CAD/'assembly/P1E_print.zip'
    files={f'{k}x_{n}.stl':CAD/d/'stl'/(n+'.stl') for d,n,k in PARTS}
    count=sum(k for _,_,k in PARTS)
    notes=[f'双柱前倾快拆版 · 单车 {len(files)} 个 STL 共 {count} 件，尺寸单位 mm。文件名前缀为数量。']
    notes.extend(f'{n} × {k} 件' for _,n,k in PARTS)
    notes.extend(['底板和托盘筋朝上，清理插舌、锁耳和穿带槽。备用托盘另印。',
                  'P5 斜座双脚贴床，检查斜面下方支撑。P1E 长边 292 mm，留足平台边距。'])
    tmp=target.with_suffix('.tmp')
    with ZipFile(tmp,'w',ZIP_DEFLATED) as z:
        for name,path in files.items():
            z.write(path,name)
        z.writestr('打印数量.txt','\n'.join(notes))
    with ZipFile(tmp) as z:
        if z.testzip() or any(z.read(n)!=p.read_bytes() for n,p in files.items()):
            raise ValueError('打印包与 STL 不符')
    tmp.replace(target)
    print(notes[0])

if __name__=='__main__':
    pack()
