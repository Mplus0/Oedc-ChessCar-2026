"""仅在常规入口耗尽后，沿端墙偏置入铲并用侧翼向场内拨棋。"""
import math
from geometry import RADIUS, fits, rotate, wrap

HALF=.142-RADIUS

def center(node,offset):
    dx,dy=rotate((.090+RADIUS,offset),node[3])
    return node[1]-dx,node[2]-dy

from race import Route, point, clamp


class Rescue:
    def __init__(self):
        self.tried = {}
        self.next_check = 0.

    def choose(self, o, remaining, golden):
        if o.time < self.next_check:
            return None
        self.next_check = o.time + 1.
        wall = 1 if o.team == 'red' else -1
        group = [p for p in o.pieces if p.team == o.team and wall*p.x > 1.12]
        choices = []
        for p in sorted(group, key=lambda q: 0 if golden else -q.value)[:6]:
            # 用同一簇的位移解锁入口，不因识别抖动重复撞同一排。
            for sign in (-1, 1):
                key = p.id, sign
                prev = self.tried.get(key)
                if prev and (o.time-prev[0]<6 or math.dist(prev[1],point(p))<.09):
                    continue
                yaw = sign*math.pi/2
                offset = clamp((1.303*wall-p.x)*sign, HALF-.012)
                x,y = center((0,p.x,p.y,yaw),offset)
                x = clamp(x,1.324)
                entry = x,y-sign*.138
                end = x,y+sign*.045
                if abs(entry[1])>.77 or abs(end[1])>.755:
                    continue
                if not all(fits(*q,yaw,.016) for q in (entry,end)):
                    continue
                via = (wall*.98,entry[1])
                direct = abs(wrap(o.yaw-yaw))<.05 and abs(o.y-entry[1])<.085
                dist = math.dist(point(o),entry) if direct else math.dist(point(o),via)+math.dist(via,entry)
                if remaining < 3+dist/.55:
                    continue
                ids = tuple(q.id for q in group if abs(q.x-x)<.125 and abs(q.y-p.y)<.18)
                value = sum(1 if golden else q.value for q in group if q.id in ids)
                rate = value/(3+dist+abs(y))
                choices.append((rate,sign,Route(p.id,point(p),ids,entry,yaw,end,() if direct else (via,),.245,rate,True,True)))
        if not choices:
            return None
        _,sign,r = max(choices,key=lambda item:item[0])
        for q in group:
            if math.dist(point(q),r.anchor)<.26:
                self.tried[q.id,sign] = o.time,point(q)
        self.next_check = o.time+5
        return r
