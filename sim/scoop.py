"""P10.1 仅从当前观测识别铲槽与前方连成一团的受推棋。"""
from dataclasses import dataclass
import math

from geometry import RADIUS, rotate


@dataclass(frozen=True)
class Scoop:
    inside: frozenset
    loaded: frozenset
    own: frozenset
    value: int
    depth: float
    slipped: frozenset


def inspect_scoop(obs, previous=frozenset()):
    # 忽略悬在上层的棋。铲槽内用棋心判定，受推集合还要求贴近推面或前排。
    xy = {p.id:rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
          for p in obs.pieces if p.z < .016}
    inside = frozenset(i for i,(x,y) in xy.items()
                       if .09 < x <= .19 and abs(y) < .142)
    loaded = {i for i in inside if xy[i][0] <= .09+RADIUS+.009}
    front = list(loaded)
    while front:
        point = xy[front.pop()]
        for i,(x,y) in xy.items():
            if (i not in loaded and x >= point[0]-.012 and abs(y) < .142
                    and math.dist((x,y),point) <= 2*RADIUS+.005):
                loaded.add(i)
                front.append(i)
    own = frozenset(p.id for p in obs.pieces if p.id in loaded and p.team==obs.team)
    depth = max((xy[i][0]+RADIUS-.09 for i in loaded),default=0.)
    return Scoop(inside,frozenset(loaded),own,sum(p.value for p in obs.pieces if p.id in own),
                 depth, frozenset(previous)-loaded)
