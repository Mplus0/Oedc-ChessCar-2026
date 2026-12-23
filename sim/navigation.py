"""事件触发的航线检查。按剩余路程裁剪已走过的路径。"""
from bisect import bisect_right
import math

from geometry import wrap


def changed(old, new):
    return len(old.centers) != len(new.centers) or any(
        math.dist(a,b) > .001 for a,b in zip(old.centers,new.centers))


def off_track(motion, p):
    if motion.local:
        local = motion.local
        return local.profile.project(p, local.progress)[1] > .055
    a, b = motion.route.path
    dx,dy = b[0]-a[0], b[1]-a[1]
    t = ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/max(1e-12, dx*dx+dy*dy)
    t = max(0., min(1.,t))
    return math.dist(p,(a[0]+dx*t,a[1]+dy*t)) > .055


def invalidated(motion, pose, world):
    x,y,yaw = map(float,pose)
    p = x,y
    local = motion.local
    joint = local and local.turn and motion.status == "moving"
    reference = motion.heading
    if joint:
        progress, _ = local.profile.project(p,local.progress)
        reference = local.turn.sample(progress)[0]
    if motion.status == "moving" and abs(wrap(yaw-reference)) > math.radians(5 if joint else 3):
        return "heading deviation"
    if off_track(motion,p):
        return "deviation"
    if motion.snapshot is not None and not changed(motion.snapshot,world):
        return None
    motion.snapshot = world
    # 只检查尚未走完的平滑段。转向中仅检查余下转角。
    if joint:
        if not local.turn.clear(world,local.profile,progress,p,yaw):
            return "route blocked"
        return None
    remaining = []
    if motion.status == "moving":
        if local:
            ref = local.profile
            progress, _ = ref.project(p, local.progress)
            remaining.extend(ref.points[bisect_right(ref.s, progress):])
        else:
            remaining.append(motion.route.path[-1])
    if local:
        for section in local.parts[local.part+1:]:
            remaining.extend(section.points[1:])
    for q in remaining:
        if world.sweep(p,q,yaw) is not None:
            return "route blocked"
        p = q
    if world.spin(p,yaw,motion.leg.final) is not None:
        return "turn blocked"
    for leg in motion.future:
        for a,b in zip(leg.route.path,leg.route.path[1:]):
            if world.sweep(a,b,leg.heading) is not None:
                return "exit blocked"
    return None


def stalled(motion, pose, sent, time):
    p = tuple(map(float,pose))
    if motion.monitor is None:
        motion.monitor = time,p
    t, start = motion.monitor
    moving = math.hypot(*sent[:2]) > .12
    spinning = abs(sent[2]) > .2
    if (not (moving or spinning) or (moving and math.dist(start[:2],p[:2]) > .012)
            or (spinning and abs(wrap(p[2]-start[2])) > .04)):
        motion.monitor = time,p
        return False
    return time-t >= .5
