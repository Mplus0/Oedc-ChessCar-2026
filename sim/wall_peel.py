"""Use the R81 end-wall rake in wall-local coordinates, only after normal search fails."""
from dataclasses import replace
import math
from geometry import fits, rotate
from race import point
from rescue import Rescue


class FourWalls:
    def __init__(self):
        self.walls=[Rescue() for _ in range(4)]
        self.next_check=0.
        self.index=0
        self.angle=0.
        self.offset=0.

    def choose(self,o,remaining,golden):
        if o.time<self.next_check:
            return None
        self.next_check=o.time+1
        enemy=0. if o.team=='red' else math.pi
        # Rotate outward normal to +x. Shift side wall from 1.0 to 1.5.
        for _ in range(4):
            i=self.index
            self.index=(i+1)%4
            angle=enemy+i*math.pi/2
            offset=.5 if i%2 else 0.
            def local(p):
                x,y=rotate(point(p),-angle)
                return replace(p,x=x+offset,y=y,team='red')
            pieces=tuple(local(p) for p in o.pieces if p.team==o.team and
                         (i!=2 or abs(p.y)>.49) and (not i%2 or abs(p.y)>.72))
            if not any(p.x>1.12 for p in pieces):
                continue
            obs=replace(local(o),pieces=pieces,yaw=o.yaw-angle)
            r=self.walls[i].choose(obs,remaining,golden)
            if not r:
                return None
            def world(q):
                return rotate((q[0]-offset,q[1]),angle)
            if i==2:
                # Only advance away from our own goal. 86 mm tail + 35 mm margin.
                sign=math.copysign(1.,r.anchor[1])
                if sign*math.sin(r.yaw)<0:
                    return None
                start=max(.421,abs(r.entry[1]))
                if abs(r.anchor[1])-start < .226:
                    return None
                r=replace(r,entry=(r.entry[0],sign*start),
                          via=tuple((q[0],sign*start) for q in r.via))
            yaw=r.yaw+angle
            if not all(fits(*world(q),yaw,.016) for q in (r.entry,r.end,*r.via)):
                return None
            self.next_check=o.time+5
            self.angle,self.offset=angle,offset
            return replace(r,anchor=world(r.anchor),entry=world(r.entry),end=world(r.end),
                           via=tuple(map(world,r.via)),yaw=yaw)
        return None
