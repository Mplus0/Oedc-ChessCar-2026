"""Two independent official policies share only the physical board and referee."""
import math
import numpy as np
import mujoco as mj
from arena import Match,model
from dcar import Drive
from referee import Referee
from perception import deal
import config as cfg
QP=3+32*7
QV=3+32*6
class SideState:
    """Read-only observation arrangement compatible with the existing single-car pilot."""
    def __init__(self,d,side):
        self._d=d;self.side=side
    @property
    def time(self):return self._d.time
    @property
    def qpos(self):
        d=self._d
        return d.qpos[:QP] if self.side==0 else np.concatenate((d.qpos[QP:QP+3],d.qpos[3:QP]))
    @property
    def qvel(self):
        d=self._d
        return d.qvel[:QV] if self.side==0 else np.concatenate((d.qvel[QV:QV+3],d.qvel[3:QV]))

class SharedJudgeState(SideState):
    """Only judge: all piece and both car velocities must settle. No changed score geometry."""
    @property
    def qvel(self):
        d=self._d
        return np.concatenate((np.maximum(abs(d.qvel[:3]),abs(d.qvel[QV:QV+3])),d.qvel[3:QV]))

def apply_drive(d,offset,pose_idx,command):
    a=d.qpos[pose_idx+2];forward,left,turn=command;c,s=math.cos(a),math.sin(a)
    vx,vy=c*forward-s*left,s*forward+c*left
    u=d.qvel[offset:offset+3];fx,fy=cfg.VELOCITY_GAIN*(vx-u[0]),cfg.VELOCITY_GAIN*(vy-u[1])
    scale=max(1.,math.hypot(fx,fy)/cfg.FORCE_LIMIT)
    d.qfrc_applied[offset:offset+3]=fx/scale,fy/scale,np.clip(cfg.RATE_GAIN*(turn-u[2]),-cfg.TORQUE_LIMIT,cfg.TORQUE_LIMIT)


class Duel:
    def __init__(self,seed=42,golden=False):
        self.seed=seed;self.model=m=model(rival=True);self.data=d=mj.MjData(m)
        native=model()
        self.pilots=tuple(Match(native,mj.MjData(native),seed,bool(i),golden,auto=True) for i in range(2))
        d.qpos[:QP]=self.pilots[0].data.qpos
        d.qpos[QP:QP+3]=self.pilots[1].data.qpos[:3]
        self.ref=Referee(deal(seed),golden);self._judge=SharedJudgeState(d,0)
        for i,g in enumerate(self.pilots):
            g.model=m;g.data=SideState(d,i);g.ref=self.ref;g.drive=Drive(g.data.qpos[2])
        self.tick=0;self.stride=self.pilots[0].stride
        mj.mj_forward(m,d)
    def step(self,commands=None):
        if self.ref.result:return
        commands=commands or (None,None)
        for i,g in enumerate(self.pilots):
            if commands[i] is None:g.control_step()
            else:
                g.auto=False
                g.control_step(*commands[i])
        for i,g in enumerate(self.pilots):
            cmd=g.drive.servo(g.data.qpos[2])
            apply_drive(self.data,QV*i,QP*i,cmd)
        mj.mj_step(self.model,self.data);self.tick+=1
        self.ref.update(self._judge,self.model.opt.timestep)
        for g in self.pilots:
            g.tick=self.tick;g.finish_tick()
