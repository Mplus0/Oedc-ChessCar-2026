"""Competition simulation. The controller sees only planar observations."""
import argparse
import json
import math
import time
import mujoco as mj
import numpy as np
import config as cfg
from config import CONTROL_HZ, PHYSICS_HZ, control_stride
from dcar import Drive, STOP
from perception import deal, observe
from referee import Referee
from tactics import Tactics

def new_policy(golden=False):
    return Tactics(golden,net=True,extra=True,reentry=True,relocate=True,edge_post=True,balanced_recover=True,golden_entry=True,wall_guard=True)

def layout(seed):
    rng = np.random.default_rng(seed)
    points = []
    for _ in range(5000):
        p = rng.uniform(-.266, .266, 2)
        if all(math.dist(p, q) > .069 for q in points):
            points.append(p)
            if len(points) == 32:
                return np.array(points)
    raise RuntimeError("布棋失败，请更换随机种子")


def model(*, traffic_radius=0., rival=False):
    xml = [f'''<mujoco>
    <option timestep="{1 / PHYSICS_HZ}" cone="elliptic"/>
    <visual><global offwidth="900" offheight="600"/></visual>
    <worldbody>
    <light pos="0 0 4" directional="true"/>
    <geom type="box" pos="0 0 -.025" size="1.52 1.02 .025" rgba=".18 .28 .31 1"/>
    ''']
    for sign, color in [(-1, ".64 .25 .22"), (1, ".5 .61 .67")]:
        xml.append(f'''
        <geom type="box" pos="{1.51*sign} 0 .15" size=".01 1 .15"/>
        <geom type="box" pos="0 {1.01*sign} .15" size="1.52 .01 .15"/>
        <geom type="box" pos="{1.3*sign} 0 0" size=".2 .3 .0001"
              contype="0" conaffinity="0" rgba="{color} 1"/>''')
    xml.append(f'''
    <body name="car">
      <inertial pos="0 0 .06" mass="{cfg.BODY_MASS}" diaginertia=".013 .013 {cfg.YAW_INERTIA}"/>
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="hinge" axis="0 0 1"/>
      <geom type="box" size=".086 .124 .05" pos="0 0 .055" rgba=".09 .14 .19 1"/>
      <geom type="box" size=".002 .146 .008" pos=".088 0 .012" rgba="1 .62 .12 1"/>
      <geom type="box" size=".05 .002 .007" pos=".14 .144 .011" rgba="1 .62 .12 1"/>
      <geom type="box" size=".05 .002 .007" pos=".14 -.144 .011" rgba="1 .62 .12 1"/>
      <geom type="box" size=".012 .1 .002" pos=".065 0 .106" rgba="1 .62 .12 1"/>
    </body>''')
    for i in range(32):
        color = ".98 .16 .1" if i < 16 else ".93 .95 .98"
        xml.append(f'''<body name="piece{i}"><freejoint/>
            <geom type="cylinder" size=".0335 .0085" mass=".045"
                  friction=".36 .002 .0001" priority="1" rgba="{color} 1"/>
            </body>''')
    if rival:
        # P1E: identical collision geometry, mass and finite drive; distinct body and three planar joints.
        xml.append(f"""
        <body name="rival">
          <inertial pos="0 0 .06" mass="{cfg.BODY_MASS}" diaginertia=".013 .013 {cfg.YAW_INERTIA}"/>
          <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="hinge" axis="0 0 1"/>
          <geom type="box" size=".086 .124 .05" pos="0 0 .055" rgba=".14 .48 .68 1"/>
          <geom type="box" size=".002 .146 .008" pos=".088 0 .012" rgba=".36 .82 1 1"/>
          <geom type="box" size=".05 .002 .007" pos=".14 .144 .011" rgba=".36 .82 1 1"/>
          <geom type="box" size=".05 .002 .007" pos=".14 -.144 .011" rgba=".36 .82 1 1"/>
          <geom type="box" size=".012 .1 .002" pos=".065 0 .106" rgba=".36 .82 1 1"/>
        </body>""")
    if traffic_radius:
        # 测试夹具：已知半径的可接触移动体，无自由关节，不影响棋盘或裁判的数据布局。
        xml.append(f'<body name="traffic" mocap="true" pos="0 .70 .061"><geom type="cylinder" size="{traffic_radius} .055" rgba=".12 .52 .70 1"/></body>')
    return mj.MjModel.from_xml_string(''.join(xml) + '</worldbody></mujoco>')


def reset(m, d, seed, white=False):
    mj.mj_resetData(m, d)
    d.qpos[:3] = (1.404, .85, math.pi) if white else (-1.404, -.85, 0)
    pieces = d.qpos[3:].reshape(32, 7)
    pieces[:, :2] = layout(seed)
    pieces[:, 2] = .00851
    mj.mj_forward(m, d)


def step(m, d, forward, left, turn):
    # 车体系速度目标转到场地系，限制推力以保留碰撞反馈。
    c, s = math.cos(d.qpos[2]), math.sin(d.qpos[2])
    vx, vy = c*forward-s*left, s*forward+c*left
    fx, fy = cfg.VELOCITY_GAIN*(vx-d.qvel[0]), cfg.VELOCITY_GAIN*(vy-d.qvel[1])
    scale = max(1, math.hypot(fx, fy)/cfg.FORCE_LIMIT)
    d.qfrc_applied[:3] = fx/scale, fy/scale, np.clip(cfg.RATE_GAIN*(turn-d.qvel[2]), -cfg.TORQUE_LIMIT, cfg.TORQUE_LIMIT)
    mj.mj_step(m, d)



class Match:
    def __init__(self,model,data,seed=42,white=False,golden=False,*,auto=True):
        self.model,self.data=model,data
        self.white=white
        self.team='white' if white else 'red'
        self.stride=control_stride(model.opt.timestep,CONTROL_HZ)
        self.auto=auto
        self.reset(seed,golden)

    def reset(self,seed,golden=False):
        self.seed=seed
        self.tick=0
        self.race=new_policy(golden)
        reset(self.model,self.data,seed,self.white)
        self.drive=Drive(float(self.data.qpos[2]))
        self.ref=Referee(deal(seed),golden)
        self.paused=False
        self.command=STOP

    def observe(self):
        return observe(self.data,self.ref.kinds,self.team)

    def stop(self,reset_policy=False):
        if reset_policy:
            self.race=new_policy(self.ref.golden)
        self.drive.cut()
        self.command=STOP

    def control_step(self,forward=0.,left=0.,turn=0.):
        if self.paused or self.ref.result:
            return False
        manual=forward,left,turn
        if not all(map(math.isfinite,manual)):
            self.stop()
            raise ValueError('非有限速度指令')
        if any(manual) and self.auto:
            self.auto=False
            self.stop(True)
        if self.tick%self.stride==0 and not self.ref.settling:
            obs=self.observe()
            self.command=self.race.update(obs,self.ref.remaining,self.drive.sent) if self.auto else manual
            if self.command==STOP:
                self.drive.cut()
            else:
                self.drive.update(self.command,self.stride*self.model.opt.timestep,obs.yaw)
        return True

    def step(self,forward=0.,left=0.,turn=0.):
        if not self.control_step(forward,left,turn):
            return
        step(self.model,self.data,*self.drive.servo(self.data.qpos[2]))
        self.tick+=1
        self.ref.update(self.data,self.model.opt.timestep)
        self.finish_tick()

    def finish_tick(self):
        if self.ref.result or self.ref.settling:
            self.stop()

def camera():
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.azimuth, cam.elevation, cam.distance = 90, -90, 3.05
    return cam



def play(game):
    import glfw
    m,d=game.model,game.data
    if not glfw.init():
        raise RuntimeError('GLFW initialization failed')
    try:
        window=glfw.create_window(1080,720,'ChessCar',None,None)
        if window is None:raise RuntimeError('window creation failed')
        glfw.make_context_current(window);glfw.swap_interval(1)
        scene=mj.MjvScene(m,maxgeom=1200);ctx=mj.MjrContext(m,mj.mjtFontScale.mjFONTSCALE_150)
        cam,opt=camera(),mj.MjvOption()
        def pressed(k):return glfw.get_key(window,k)==glfw.PRESS
        def on_key(_,code,scan,action,mods):
            if action!=glfw.PRESS:return
            if code==glfw.KEY_TAB:game.auto=not game.auto;game.stop(True)
            if code==glfw.KEY_R:game.reset(game.seed,game.ref.golden)
            if code==glfw.KEY_G:game.reset(game.seed+1,True)
            if code==glfw.KEY_N:game.reset(game.seed+1,False)
            if code==glfw.KEY_SPACE:game.paused=not game.paused;game.stop()
            if code==glfw.KEY_X:game.auto=False;game.stop(True)
        glfw.set_key_callback(window,on_key)
        prev=time.monotonic();budget=0.
        while not glfw.window_should_close(window) and not pressed(glfw.KEY_ESCAPE):
            glfw.poll_events()
            now=time.monotonic();budget+=min(.05,now-prev);prev=now
            f=pressed(glfw.KEY_W)-pressed(glfw.KEY_S)
            l=pressed(glfw.KEY_A)-pressed(glfw.KEY_D)
            w=pressed(glfw.KEY_Q)-pressed(glfw.KEY_E)
            speed=cfg.MAX_SPEED/max(1,math.hypot(f,l))
            while budget>=m.opt.timestep:
                game.step(f*speed,l*speed,cfg.MAX_TURN*w);budget-=m.opt.timestep
            mj.mjv_updateScene(m,d,opt,None,cam,mj.mjtCatBit.mjCAT_ALL,scene)
            mj.mjr_render(mj.MjrRect(0,0,*glfw.get_framebuffer_size(window)),scene,ctx)
            ref=game.ref
            glfw.set_window_title(window,f'ChessCar | {ref.remaining:.1f}s | Red {ref.score.red} : {ref.score.white} White | {game.race.phase} | {"AUTO" if game.auto else "MANUAL"} | seed {game.seed}')
            glfw.swap_buffers(window)
    finally:
        glfw.terminate()

if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('--seed',type=int,default=42)
    a.add_argument('--white',action='store_true')
    a.add_argument('--golden',action='store_true')
    a.add_argument('--manual',action='store_true')
    a.add_argument('--headless',action='store_true')
    args=a.parse_args()
    m=model();g=Match(m,mj.MjData(m),args.seed,args.white,args.golden,auto=not args.manual)
    if args.headless:
        while not g.ref.result:g.step()
        print(json.dumps(dict(seed=args.seed,red=g.ref.score.red,white=g.ref.score.white,seconds=g.data.time,result=g.ref.result)))
    else:play(g)
