"""P10.5/P10.6 指定目标单趟任务（支持五种收集动作）。决策仅读取观测，验收由 Match 独立读取裁判。"""
import math

from collection import ApproachBoard, approach
from contact import gate
from delivery import Lane
from geometry import RADIUS, World, fits, rotate, wrap
from motion import STOP
from push import front_depth, in_goal_mouth, pickup_lateral, push_command, retreat_command, wing_push_command
from scoop import inspect_scoop


class Trip:
    def __init__(self, obs, targets, golden, contact, mode="rear", pickup=False):
        self.targets = frozenset(targets)
        self.golden, self.contact = golden, contact
        self.mode = "rear" if mode == "pickup" else mode
        self.pickup = bool(pickup or mode == "pickup")
        self.started = self.since = obs.time
        self.phase = "brake"
        self.active = True
        self.lane = None
        self.scoop = inspect_scoop(obs)
        self.captured = set()
        self.slipped = set()
        self.picked_up = set()
        self.delivered = frozenset()
        self.scored = frozenset()
        self.lost = frozenset()
        self.delta = 0
        self.reason = ""
        self.history = []
        self.blocked_since = None
        self.missing_since = None
        self.peak_depth = 0.
        self.initial = {p.id:(p.x,p.y) for p in obs.pieces if p.id in self.targets}
        self.protected = frozenset(p.id for p in obs.pieces
                                   if p.team==obs.team and p.id not in self.targets
                                   and gate(p,obs.team)=="inside")
        self.protected_pos = {p.id:(p.x,p.y) for p in obs.pieces if p.id in self.protected}
        group = [p for p in obs.pieces if p.id in self.targets]
        if (not group or len(group)!=len(self.targets) or not any(p.team==obs.team for p in group)
                or any(gate(p,obs.team)=="inside" or p.z>.016 for p in group)):
            self.finish("invalid targets")

    def finish(self, status):
        self.active = False
        self.phase = status
        return STOP

    def enter(self, phase, obs):
        self.phase = phase
        self.since = obs.time
        self.monitor = (obs.time,obs.x,obs.y)
        self.blocked_since = None
        self.missing_since = None
        self.history.append(phase)

    def verify(self, score, initial_ids, obs):
        own = {p.id:p.value for p in obs.pieces if p.team==obs.team}
        valid = set(score.valid_ids) & own.keys()
        self.scored = frozenset(valid - initial_ids)
        self.lost = frozenset(initial_ids - valid)
        self.delivered = frozenset(valid & self.targets - initial_ids)
        self.delta = sum(own[i] for i in self.scored)-sum(own[i] for i in self.lost)
        expected = self.targets & own.keys()
        if self.golden:
            return self.finish("success" if self.scored else "missed")
        return self.finish("success" if self.delivered==expected and self.delta>0 else
                           "partial" if self.delivered else "missed")

    def _effective_depth(self, obs, lane):
        # 进门末段防止单帧几何邻接断开导致受推深度骤降而冲撞底墙。
        depth = self.scoop.depth
        if front_depth(obs, lane.home) > .85:
            reach = max(.19, .09 + self.peak_depth + .025)
            for p in obs.pieces:
                if p.z >= .016:
                    continue
                bx, by = rotate((p.x-obs.x,p.y-obs.y),-obs.yaw)
                if .09 < bx <= reach and abs(by) < .142:
                    depth = max(depth, bx + RADIUS - .09)
            self.peak_depth = max(depth, self.peak_depth - .002)
            return max(depth, self.peak_depth)
        self.peak_depth = depth
        return depth

    def _reanchor_lane(self, obs, lane, *, yaw=None):
        # 斜向切入回正或顺路补兜横移后，按当前车位重建同向直推走廊。
        heading = lane.yaw if yaw is None else yaw
        c = math.cos(heading)
        dist = max(.05, (lane.end[0] - obs.x) / c) if abs(c) > .1 else .1
        dx, dy = rotate((dist, 0.), heading)
        end = (obs.x + dx, obs.y + dy)
        return Lane((obs.x, obs.y), end, heading, lane.home, lane.cargo, lane.mode, compact=lane.compact)

    def command(self, obs, motion, velocity, sent, dt):
        self.scoop = inspect_scoop(obs,self.scoop.loaded)
        elapsed = obs.time-self.since
        slow = math.hypot(*velocity[:2]) < .005 and abs(velocity[2]) < .02
        if self.phase=="brake":
            if not slow:
                return self.finish("brake timeout") if elapsed>2 else STOP
            self.lane,self.relaxed = approach(obs,self.targets,motion,self.golden,self.contact,self.mode)
            if not self.lane:
                return self.finish("no approach")
            self.enter("approach",obs)
        lane = self.lane
        if self.phase=="approach":
            if any(math.dist(self.initial[p.id],(p.x,p.y))>.025 for p in obs.pieces
                   if p.id in self.targets):
                return self.finish("target moved")
            world = (ApproachBoard(obs,self.golden,self.targets) if self.relaxed
                     else World((p.x,p.y) for p in obs.pieces))
            cmd = motion.command((obs.x,obs.y,obs.yaw),velocity,obs.time,sent,dt,world)
            if motion.target is not None:
                return cmd
            if motion.status!="arrived":
                return self.finish(motion.status)
            self.enter("scoop",obs)
            return STOP
        if self.phase=="verify":
            return STOP
        ref_yaw = lane.approach_yaw if (self.phase=="scoop" and lane.mode=="oblique") else lane.yaw
        if self.phase!="align" and abs(wrap(obs.yaw-ref_yaw))>math.radians(8):
            return self.finish("heading error")
        if self.phase=="settle":
            if elapsed>2:
                return self.finish("settle timeout")
            if math.hypot(*velocity[:2]) < .035 and abs(velocity[2]) < .05:
                self.enter("retreat",obs)
            return STOP
        if self.phase=="retreat":
            speed = retreat_command(obs,lane)
            if speed is None:
                # 退路临时受阻时必须纯停车等待，禁止横移或原地转向。
                if self.blocked_since is None:
                    self.blocked_since = obs.time
                elif obs.time - self.blocked_since >= 1.0:
                    return self.finish("retreat blocked")
                self.monitor = obs.time, obs.x, obs.y
                return STOP
            self.blocked_since = None
            if speed==0:
                if slow:
                    self.enter("verify",obs)
                return STOP
            out_cmd = (0., speed, 0.) if lane.mode=="wing" else (speed, 0., 0.)
        elif lane.mode=="wing":
            fdepth = front_depth(obs,lane.home)
            if not fits(obs.x,obs.y,obs.yaw,.012):
                self.reason = "wall margin"
                if fdepth >= 1.1:
                    self.enter("settle",obs)
                    return STOP
                return self.finish("wall margin")
            if any(p.id in self.protected and (
                    gate(p,obs.team)!="inside"
                    or math.dist(self.protected_pos[p.id],(p.x,p.y))>.015)
                   for p in obs.pieces):
                self.reason = "protected disturbed"
                if fdepth >= 1.1:
                    self.enter("settle",obs)
                    return STOP
                return self.finish("protected disturbed")
            pieces = {p.id:p for p in obs.pieces}
            in_wing = set()
            for i in self.targets:
                if i not in pieces or pieces[i].z >= .016:
                    continue
                bx, by = rotate((pieces[i].x-obs.x,pieces[i].y-obs.y),-obs.yaw)
                if .04 < bx < .24 and .13 < by*lane.push_side < .32:
                    in_wing.add(i)
            self.captured.update(i for i in in_wing
                                 if math.dist(self.initial[i],(pieces[i].x,pieces[i].y))>.005)
            if self.phase=="scoop" and self.captured:
                self.enter("push",obs)
            if self.phase=="push":
                if in_wing or any(gate(pieces[i],obs.team)=="inside" for i in self.targets if i in pieces):
                    self.missing_since = None
                else:
                    self.slipped.update(self.captured)
                    if fdepth >= 1.1:
                        self.enter("settle",obs)
                        return STOP
                    if self.missing_since is None:
                        self.missing_since = obs.time
                    if obs.time - self.missing_since >= .16:
                        return self.finish("lost cargo")
            if abs(obs.y - lane.entry[1]) > .045:
                return self.finish("off lane")
            vy = wing_push_command(obs, lane, self.protected)
            if vy == 0.:
                self.enter("settle",obs)
                return STOP
            out_cmd = (0., vy, 0.)
        elif self.phase=="align":
            # 斜向切入入铲后，低速前推同时平缓回正航向，保持棋子贴合推面与内侧翼。
            fdepth = front_depth(obs,lane.home)
            if not fits(obs.x,obs.y,obs.yaw,.015):
                self.reason = "wall margin"
                return self.finish("wall margin")
            if any(p.id in self.protected and (
                    gate(p,obs.team)!="inside"
                    or math.dist(self.protected_pos[p.id],(p.x,p.y))>.015)
                   for p in obs.pieces):
                return self.finish("protected disturbed")
            err = wrap(lane.yaw - obs.yaw)
            if abs(err) <= math.radians(1.0) and abs(velocity[2]) < .08:
                self.lane = self._reanchor_lane(obs, lane, yaw=obs.yaw)
                self.enter("push",obs)
                return STOP
            held = (self.scoop.loaded | self.scoop.inside) & self.targets
            if held:
                self.missing_since = None
            else:
                if self.missing_since is None:
                    self.missing_since = obs.time
                if obs.time - self.missing_since >= .20:
                    self.slipped.update(self.captured)
                    return self.finish("lost cargo")
            if elapsed > 4.0:
                return self.finish("align timeout")
            wz = max(-.65, min(.65, 4.5*err))
            out_cmd = (.12 if abs(err) > .10 else .06, 0., wz)
        else:
            in_mouth = in_goal_mouth(obs, lane)
            if not fits(obs.x,obs.y,obs.yaw,.012):
                self.reason = "wall margin"
                if in_mouth:
                    self.enter("settle",obs)
                    return STOP
                return self.finish("wall margin")
            # 动态保护已有门内有效己棋：非压实通道严格保护；压实/侧线通道放行向门内轻推，仅在明显挤出≥2枚或翻叠时停机。
            if not lane.compact:
                if any(p.id in self.protected and (
                        gate(p,obs.team)!="inside"
                        or math.dist(self.protected_pos[p.id],(p.x,p.y))>.015)
                       for p in obs.pieces):
                    self.reason = "protected disturbed"
                    if in_mouth:
                        self.enter("settle",obs)
                        return STOP
                    return self.finish("protected disturbed")
            else:
                if any(p.id in self.protected and p.z > .016 for p in obs.pieces):
                    self.reason = "protected disturbed"
                    if in_mouth:
                        self.enter("settle",obs)
                        return STOP
                    return self.finish("protected disturbed")
            eff_depth = self._effective_depth(obs, lane)
            pieces = {p.id:p for p in obs.pieces}
            body = {i:rotate((pieces[i].x-obs.x,pieces[i].y-obs.y),-obs.yaw)
                    for i in self.targets if i in pieces and pieces[i].z<.016}
            engaged = {i for i in self.targets if i in self.scoop.inside or (
                i in self.scoop.loaded and i in body and (
                    body[i][0] <= .19+2*RADIUS
                    or math.dist(self.initial[i],(pieces[i].x,pieces[i].y))>.006))}
            self.captured.update(engaged)
            held = (self.scoop.loaded | self.scoop.inside) & self.targets
            ahead = {i for i,(bx,by) in body.items()
                     if .09 < bx < max(.34, eff_depth+.20) and abs(by) < .142-RADIUS+.012}
            self.slipped.update(i for i in (self.captured - held) if i not in ahead)
            if self.phase=="scoop" and self.captured:
                if lane.mode=="oblique":
                    if self.targets <= self.captured:
                        if abs(wrap(lane.yaw-obs.yaw)) > math.radians(3):
                            self.enter("align",obs)
                            return STOP
                        self.enter("push",obs)
                else:
                    self.enter("push",obs)
            if self.phase=="push":
                if held:
                    self.missing_since = None
                else:
                    if in_mouth:
                        self.enter("settle",obs)
                        return STOP
                    if self.missing_since is None:
                        self.missing_since = obs.time
                    grace = .35 if ahead else .12
                    if obs.time - self.missing_since >= grace:
                        return self.finish("lost cargo")
            if self.phase!="scoop" or lane.mode!="oblique":
                if abs(lane.along((obs.x,obs.y))[1])>.065:
                    return self.finish("off lane")
            speed = push_command(obs,lane,self.scoop,self.phase=="scoop",
                                 depth=eff_depth,protected=self.protected)
            if speed==0:
                self.enter("settle",obs)
                return STOP
            vy = 0.
            if self.phase=="push" and self.pickup:
                vy, pid = pickup_lateral(obs, lane, self.scoop, self.protected)
                if pid is not None:
                    self.picked_up.add(pid)
                    speed = min(speed, .30)
                    self.lane = self._reanchor_lane(obs, lane)
            out_cmd = (speed, vy, 0.)
        t,x,y = self.monitor
        if math.hypot(x-obs.x,y-obs.y)>.006 or (self.phase=="align" and abs(velocity[2])>.05):
            self.monitor = obs.time,obs.x,obs.y
        elif obs.time-t>.5:
            if self.phase!="retreat" and (in_goal_mouth(obs, lane) or (lane.compact and front_depth(obs,lane.home)>1.02)):
                self.reason = "push stalled"
                self.enter("settle",obs)
                return STOP
            return self.finish("stalled")
        if obs.time-self.since>18:
            return self.finish("phase timeout")
        return out_cmd
