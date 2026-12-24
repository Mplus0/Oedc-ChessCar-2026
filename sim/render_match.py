"""Render a previously captured physical match, with no planning or control."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import mujoco as mj
import numpy as np
from arena import model,camera

def _clock(frames):
    # ASS 的时间精度为 1/100 秒；25 fps 每帧正好 4 个单位。
    cs = frames*4
    return f'{cs//360000}:{cs//6000%60:02}:{cs//100%60:02}.{cs%100:02}'


def render(out, font='Noto Sans CJK SC', movie=None):
    rows = json.loads((out/'hud.json').read_text(encoding='utf-8'))
    rep = json.loads((out/'report.json').read_text(encoding='utf-8'))
    demo=rep.get('result')=='demo' or rep.get('case') in ('curve','end-wing','pocket','traffic','rear','wing','rear-open','wing-open') or bool(rep.get('dual_car') and rep.get('result')=='demo')
    assert (demo or rows[-1]['phase']=='end') and len(rows)>1
    hold=25
    modes={'loaded-merge':'保持实货横向接入','relay':'多棋接力','nest':'拥挤口兜棋','traffic-pass':'保持载棋绕行','pocket':'偏置兜棋','end-wing':'端墙侧铲','soft-goal':'带接触送门','curve':'载棋动态曲线','stage':'中转换位','gate-shift':'门口腾位','sweep':'多棋扫运','rear':'绕背正推','wing':'侧翼切入','strafe':'横移对准',
           'sideline':'门侧直推','oblique':'斜向切入','':'准备'}
    phases={'pair separated':'前棋离开可达区','recatch blocked':'复取通道受阻','pocket corridor blocked':'送门通道受阻','holonomic-exit':'已验证的全向退门','release-contact':'非铲口接触 · 向内脱开','pocket-carry':'保持载棋、转向送门','wing-contact':'翼面已接触','wing-arc':'翼面边推边转','no-lane':'暂无可行路线','stage-release':'卸力退出','staged':'已换位','approach':'前往入口','scoop':'收棋','push':'推向球门','retreat':'退门',
            'settle':'制动','verify':'验收','align':'回正','success':'已完成',
            'partial':'部分送达','missed':'未入门','brake':'停车','stalled':'推运受阻',
            'no approach':'无可达入口','lost cargo':'棋子滑脱','target moved':'目标移动',
            'retreat blocked':'退门受阻','timeout':'超时','replan failed':'重规划失败',
            'settling':'终场静止复核','end':'终场裁判','':'等待起步'}
    phases.update(rake='向场内拨棋',search='选棋',release='卸力',shift='侧移',retreat='退门',push='推运')
    side='' if rep.get('dual_car') else ('红' if rep['team']=='red' else '白')+'方单车   ·   '
    head = f"""[Script Info]
ScriptType: v4.00+
PlayResX: 900
PlayResY: 696
[V4+ Styles]
Format: Name,Fontname,Fontsize,PrimaryColour,SecondaryColour,OutlineColour,BackColour,Bold,Italic,Underline,StrikeOut,ScaleX,ScaleY,Spacing,Angle,BorderStyle,Outline,Shadow,Alignment,MarginL,MarginR,MarginV,Encoding
Style: HUD,{font},19,&H00F2F6F6,&H00FFFFFF,&H00000000,&H00000000,0,0,0,0,100,100,0,0,1,0,0,7,0,0,0,1
[Events]
Format: Layer,Start,End,Style,Name,MarginL,MarginR,MarginV,Effect,Text
"""
    def sub(i,j,fmt,label):
        return f'Dialogue: 0,{_clock(i)},{_clock(j)},HUD,,0,0,0,,{{{fmt}}}{label}\n'
    endframe=len(rows)+hold
    title=('端墙侧铲  /  真实棋位与接触' if rep.get('case')=='end-wing' else '载棋曲线  /  独立物理对照' if demo else '32 枚分散棋子  /  全场自主推运')
    guide='青线 = 预期棋迹   ·   黄圈 = 实测目标棋' if rep.get('case')=='end-wing' else '青带 = 铲口预测扫掠   ·   黄圈 = 当前机会棋'
    title=rep.get('title',title);guide=rep.get('guide',guide)
    parts=[head,sub(0,endframe,r'\an7\pos(18,9)\b1\fs21',title),
           sub(0,endframe,r'\an9\pos(882,13)\fs17',f'{side}{guide}   ·   {rep["speed"]}× 连播')]
    for i,row in enumerate(rows):
        j=endframe if i==len(rows)-1 else i+1
        mode,phase=row['mode'],row['phase']
        if row.get('recovery'):
            phase=dict(impulse='夹具施加短时外力',clear='翼尖退让',align='侧移打开入口',
                       take='复取并核实贴面',retain='保持原棋送门')[row['recovery']]
        label = f'仿真 {row["t"]:05.1f} s    第 {row["trip"]:02d} 趟    {modes.get(mode,mode)} · {phases.get(phase,phase)}'
        if phase=='end':
            ruling={'red':'红方胜','white':'白方胜','golden_required':'进入加赛','review':'需复核','weigh':'需称重'}[rep['result']]
            label=f'仿真 {row["t"]:.1f} s     终场裁判  /  {ruling}     '+("双车真实物理 / 各自控制" if rep.get("dual_car") else "脚本占位体 / 非自主对手" if rep.get("traffic_radius") else "本局未配置对手车")
        elif row['trip'] and phase!='settling':
            contact_label='实贴翼' if mode=='end-wing' else '槽内'
            label+=f'    目标 {row["targets"]}   {contact_label} {row["held"]}'
        if rep.get('dual_car') and phase not in ('end','settling'):
            wp=row.get("white_phase","")
            label=f'{row["t"]:05.1f} s   红  {phases.get(phase,phase)} {row["held"]}   |   白  {phases.get(wp,wp)} {row.get("white_loaded",0)}'
        if row.get('tactic')=='loaded-lateral':label+='   /   铲口横向覆盖'
        if row.get("tactic")=="side-cutback":label+="   /   侧廊回钩"
        if rep.get('traffic_radius') and phase not in ('end','settling'):
            last=next((e for e in reversed(rep.get('traffic_events',())) if e[0]<=row['t'] and e[1] in ('yield with cargo','resume cargo','side passage','alternate empty entry')),None)
            if last and (last[1]=='yield with cargo' or row['t']-last[0]<1.05):
                action={'yield with cargo':'停车让行 · 不换趟','resume cargo':'原铲原趟恢复','side passage':'载棋弯绕占位','alternate empty entry':'换侧兜取剩棋'}[last[1]]
                label+='   /   '+action
        if 'opps' in row:
            fmt=lambda v: ','.join(map(str,v)) if v else '无'
            parts.append(sub(i,j,r'\an7\pos(18,680)\fs14\c&H99DFC4&','当前机会：'+fmt(row['opps'])+'    实测载棋：'+fmt(row['actual'])))
        if 'pocket' in row:
            pid,by,loaded=row['pocket']
            if phase in ('scoop','pocket-carry','settle'):
                parts.append(sub(i,j,r'\an7\pos(18,681)\fs14\c&H99DFC4&',f'目标 #{pid}    实测侧偏 {by:+d} mm    '+('贴合推面' if loaded else '尚未贴合/已释放')))
        if 'recover' in row:
            rs=','.join(str(k) for k in row['recover']) or '无'
            parts.append(sub(i,j,r'\an7\pos(18,680)\fs14\c&H99DFC4&','观察出线、待补救：'+rs))
        if row.get('band') and 'opps' not in row:
            ids=lambda v:','.join(str(k) for k in v) or '无'
            info=f'预测覆盖：{ids(row.get("covered",()))}     当前实收：{ids(row.get("actual",()))}'
            parts.append(sub(i,j,r'\an7\pos(18,681)\fs13\c&H99DFC4&',info))
        parts.extend([sub(i,j,r'\an7\pos(18,652)\fs18',label),
                      sub(i,j,r'\an9\pos(882,653)\b1\fs23',f'红  {row["red"]:02d}  :  {row["white"]:02d}  白')])
    (out/'overlay.ass').write_text(''.join(parts),encoding='utf-8')
    qs=np.load(out/'poses.npz')['qpos']
    assert len(qs)==len(rows)
    m=model(traffic_radius=rep.get("traffic_radius",0.),rival=rep.get("dual_car",False)); d=mj.MjData(m); cam=camera(); cam.distance=2.86
    m.vis.quality.offsamples=0
    m.vis.quality.shadowsize=512
    movie=(movie or out/'ChessCar-sweep120.mp4').resolve()
    command=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-s','900x600','-r','25',
             '-pix_fmt','rgb24','-i','-','-vf','pad=900:696:0:48:color=0x102433,ass=overlay.ass',
             '-an','-c:v','libx264','-threads','2','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(movie)]
    with mj.Renderer(m,height=600,width=900) as renderer:
        p=subprocess.Popen(command,stdin=subprocess.PIPE,cwd=out)
        try:
            ob=np.load(out/'poses.npz')['obstacle'] if rep.get('traffic_radius') else None
            for j,(q,meta) in enumerate(zip(qs,rows)):
                d.qpos[:]=q
                if ob is not None:d.mocap_pos[0]=ob[j]
                mj.mj_forward(m,d)
                renderer.update_scene(d,camera=cam)
                if meta['line']:
                    a=np.array([*meta['line'][:2],.0015])
                    b=np.array([*meta['line'][2:],.0015])
                    delta=b-a
                    n=max(1,math.ceil(np.linalg.norm(delta)/.09))
                    scene=renderer.scene
                    for k in range(n):
                        if scene.ngeom>=scene.maxgeom:
                            break
                        geom=scene.geoms[scene.ngeom]
                        mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),
                                        np.eye(3).ravel(),np.array([.12,.85,.70,1.],dtype=np.float32))
                        mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_CAPSULE,.0035,a+delta*k/n,a+delta*(k+.50)/n)
                        scene.ngeom+=1
                def tickmark(a,b,rgb,width=.003,z=.003):
                    sc=renderer.scene
                    if sc.ngeom>=sc.maxgeom:return
                    a=np.array([*a,z]);b=np.array([*b,z]);geom=sc.geoms[sc.ngeom]
                    if np.linalg.norm(a-b)<1e-5:return
                    mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),
                                    np.eye(3).ravel(),np.asarray(rgb,dtype=np.float32))
                    mj.mjv_connector(geom,mj.mjtGeom.mjGEOM_CAPSULE,width,a,b);sc.ngeom+=1
                band=meta.get('band') or ()
                for k,(a,b) in enumerate(zip(band,band[1:])):
                    for side_ in (0,1):
                        tickmark(a[side_],b[side_],(.03,.75,.62,.92),.004)
                    if k%3==0:tickmark(*a,(.12,.68,.60,.60),.0025)
                line=meta.get('curve') or ()
                for a,b in zip(line,line[1:]):tickmark(a,b,(.15,.84,1.,1.),.005,.008)
                target=meta.get('focus')
                if target is not None and (band or meta.get('mode') in ('end-wing','pocket')):
                    xy=q[3+target*7:5+target*7]
                    ri=np.linspace(0,2*math.pi,13)
                    ring=xy+np.stack([np.cos(ri),np.sin(ri)],axis=1)*.050
                    for a,b in zip(ring,ring[1:]):tickmark(a,b,(1.,.72,.10,1.),.0035,.004)
                frame=renderer.render().tobytes()
                p.stdin.write(frame)
            for _ in range(hold):
                p.stdin.write(frame)
        finally:
            p.stdin.close()
            status=p.wait()
        if status:
            raise RuntimeError(f'ffmpeg 退出码 {status}')
    print(movie, movie.stat().st_size, 'bytes,', endframe, 'frames', flush=True)



if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--out',type=Path,required=True);a.add_argument('--movie',type=Path,required=True);args=a.parse_args()
    render(args.out,movie=args.movie)
