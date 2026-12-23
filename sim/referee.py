"""独立于策略观测的单局裁判。时间由仿真步推进。"""
from dataclasses import dataclass
import numpy as np
from perception import VALUES


@dataclass(frozen=True)
class Score:
    red: int
    white: int
    valid_ids: tuple[int, ...]


def valid_ids(data):
    return inside_ids(data)


def inside_ids(data, *, white=None):
    """不指定球门时按各棋所属球门判分。指定球门仅用于统计两色棋实际占位。"""
    # 用当前 qpos 计算圆柱在 XYZ 上的半投影，避免 mj_step 后读取上一帧接触。
    pose = data.qpos[3:].reshape(32, 7)
    x, y, z = pose[:, :3].T
    depth = np.r_[-x[:16], x[16:]] if white is None else (x if white else -x)
    ids = np.flatnonzero((depth > 1.1) & (abs(y) < .3))
    if not ids.size:
        return ()
    w, a, b, c = pose[ids, 3:].T
    axis = np.array([2*(a*c+w*b), 2*(b*c-w*a), 1-2*(a*a+b*b)])
    dx, dy, dz = .0335*np.sqrt(np.maximum(0, 1-axis**2)) + .0085*abs(axis)
    # 场地平面 z=0，允许 0.05 mm 接触间隙。压线时严格不计。
    inside = ((depth[ids]-dx > 1.1+1e-9) & (depth[ids]+dx < 1.5-1e-9)
              & (abs(y[ids])+dy < .3-1e-9) & (z[ids]-dz <= .00005))
    return tuple(map(int, ids[inside]))


class Referee:
    def __init__(self, kinds, golden=False):
        self.kinds = kinds
        self.golden = golden
        self.remaining = self.duration = 60 if golden else 120
        self.score = Score(0, 0, ())
        self.result = None
        self.settling = False
        self.still = 0.

    def update(self, data, dt):
        if self.result:
            return
        ids = valid_ids(data)
        if ids != self.score.valid_ids:
            red = sum(VALUES[self.kinds[i]] for i in ids if i < 16)
            white = sum(VALUES[self.kinds[i]] for i in ids if i >= 16)
            self.score = Score(red, white, ids)
        self.remaining = max(0., self.duration - data.time)
        if self.remaining < 1e-8:
            self.remaining = 0.
        r, w = self.score.red, self.score.white
        if self.golden:
            if r or w or not self.remaining:
                self.result = ("weigh" if bool(r) == bool(w)
                               else "red" if r else "white")
        elif not self.remaining:
            self.settling = True
            # 以棋心速度及外缘转动速度估计静止，最长等待 3 s。
            v = data.qvel[3:].reshape(32, 6)
            quiet = (np.max(abs(v[:, :3])) < .002 and np.max(abs(v[:, 3:])) < .06
                     and np.max(abs(data.qvel[:3])) < .002)
            self.still = self.still + dt if quiet else 0.
            if self.still >= .1 or data.time >= self.duration+3:
                self.settling = False
                self.result = ("review" if self.still < .1 else "golden_required"
                               if r == w else "red" if r > w else "white")


def resolve_weight(red_grams, white_grams):
    """仅在金球裁判返回 weigh 后，用两队检录读数决定胜负。"""
    if not (0 < red_grams < 2500 and 0 < white_grams < 2500):
        raise ValueError("请输入符合检录限制的整车克数")
    if red_grams == white_grams:
        return "golden_required"
    return "red" if red_grams < white_grams else "white"
