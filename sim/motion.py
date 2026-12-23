"""麦轮底盘定点控制。输入场地坐标 m、rad，输出车体系 m/s、rad/s。"""
import math
from dataclasses import replace

import config as cfg

from geometry import World, wrap
from contact import Board, evaluate, speed_limit
from planning import Leg, Plan, plan_pose
from joint import schedule
from navigation import invalidated, stalled
from local_planner import LocalPlanner

STOP = (0., 0., 0.)


def joint_route(world, pose, goal, legs):
    """先试连续转向直达，再试把 P5 各段拼成一条可平滑的路线。"""
    start = tuple(map(float, pose[:2]))
    yaw = float(pose[2])
    if (math.dist(start, goal[:2]) < .18 or abs(wrap(goal[2]-yaw)) < math.radians(1)
            or world.at(start, yaw) is not None or world.at(goal[:2], goal[2]) is not None):
        return None, None
    routes = [Plan((start, goal[:2]))]
    path = [start]
    for leg in legs:
        for point in leg.route.path[1:]:
            if point != path[-1]:
                path.append(point)
    if len(path) > 2:
        routes.append(Plan(tuple(path), tuple(p for leg in legs for p in leg.route.nodes)))
    for route in routes:
        local = LocalPlanner(route.path, world, yaw)
        if len(local.parts) == 1:
            local.turn = schedule(world, local.profile, yaw, goal[2])
            if local.turn:
                return route, local
    return None, None


class Motion:
    def __init__(self):
        self.replans, self.reason = 0, ""
        self.cancel()

    def cancel(self, status="idle"):
        self.status = status
        self.target = None

        self.touches = ()
        self.allowed = frozenset()
        self.cost = None
        self.future = ()
        self.route = Plan(())
        self.local = None

    def start(self, pose, time, x, y, yaw=None, *, world=None):
        self.replans, self.reason = 0, ""
        goal = (x, y, pose[2] if yaw is None else yaw)
        return self._plan(pose, time, goal, world or World(()))

    def _candidate(self, pose, goal, world):
        legs = plan_pose(world, pose, goal)
        local = None
        # 跟踪连续转向失败时保留 P5 停稳转向作为恢复路线。
        if not (self.replans and self.reason in ("heading deviation", "blocked ahead", "stalled")):
            route, local = joint_route(world, pose, goal, legs)
            if local:
                legs = (Leg(route,float(pose[2]),goal[2]),)
        if local is None and len(legs[0].route.path)>2:
            local = LocalPlanner(legs[0].route.path,world,legs[0].heading)
        return legs, local

    def _plan(self, pose, time, goal, world):
        board = world if isinstance(world, Board) else None
        choices = board.candidates(pose,goal) if board else [frozenset()]
        best = None
        for allowed in choices:
            obstacles = board.without(allowed) if board else world
            legs, local = self._candidate(pose,goal,obstacles)
            if not allowed:
                original = legs[0].route
            if not legs[0].route.path:
                continue
            cost,touches = evaluate(board,legs,local,obstacles,allowed) if board else (0.,())
            if board and allowed:
                # 过滤棋子后局部障碍编号改变，调试标记仍使用原棋子 ID。
                legs = tuple(replace(l,route=replace(l.route,blocker=obstacles.ids[l.route.blocker]))
                             if l.route.blocker is not None and l.route.blocker>=0 else l for l in legs)
            if best is None or cost < best[0]:
                best = cost,touches,legs,local
            if not allowed and len(legs)==1 and len(original.path)==2 and not (board and board.targets):
                break
        if not best:
            self.cancel(original.reason)
            self.route = original
            return False
        self.cancel()
        self.cost,self.touches,legs,local = best
        self.allowed = frozenset(t.id for t in self.touches)
        self.board = board
        self.target = (*goal[:2], wrap(goal[2]))
        self._activate(legs,time,board.without(self.allowed) if board else world,local)
        return True

    def _activate(self, legs, time, world, local=None):
        self.leg, self.future = legs[0], legs[1:]
        self.status = "moving"
        self.world = self.snapshot = world
        self.monitor = None
        self.push_bias = 0.
        self.route = route = self.leg.route
        self.heading = heading = self.leg.heading
        self.local = local
        length = sum(math.dist(a,b) for a,b in zip(route.path,route.path[1:]))
        if not local and len(route.path) > 2:
            self.local = LocalPlanner(route.path, world, heading)
        self.deadline = time + 5 + length/.32 + len(route.path)-2
        self.stable_since = None

    def _interrupt(self, reason, time):
        goal = self.target
        self.reason = reason
        if self.replans >= 3:
            self.cancel("replan limit")
        else:
            self.cancel("replanning")
            self.target = goal
            self.deadline = time + 2.
        return STOP

    def command(self, pose, velocity, time, sent=STOP, dt=1/cfg.CONTROL_HZ, world=None):
        if self.target is None:
            return STOP
        if time >= self.deadline:
            self.cancel("timeout")
            return STOP
        x, y, yaw = map(float, pose)
        world = world or self.board or self.world
        if self.status == "replanning":
            if math.hypot(*velocity[:2]) <= .005 and abs(velocity[2]) <= .02:
                self.replans += 1
                self._plan(pose, time, self.target, world)
            return STOP
        cap = cfg.MAX_SPEED
        if isinstance(world, Board):
            if self.allowed:
                self.allowed -= self.board.released(world,self.allowed,pose)
                reason = self.board.danger(world,self.allowed,pose,self.target)
                if reason:
                    return self._interrupt(reason,time)
                cap = speed_limit(world,self.allowed,pose)
            world = world.without(self.allowed)
        self.world = world
        reason = invalidated(self, pose, world)
        if reason or stalled(self, pose, sent, time):
            return self._interrupt(reason or "stalled", time)
        local = self.local
        if local:
            local.world = world
            local.speed_limit = cap
        tx, ty = local.profile.points[-1] if local else self.route.path[-1]
        last = not local or local.part == len(local.parts)-1
        final = self.leg.final if last else self.heading
        dx, dy = tx - x, ty - y
        distance = math.hypot(dx, dy)
        speed = math.hypot(*velocity[:2])
        if local and self.status == "moving":
            if distance > .08 or local.profile.length-local.progress > .1 or (
                    local.turn and distance > .008):
                cmd = local.command((x,y), tuple(map(float, velocity[:2])), sent, yaw, dt, float(velocity[2]))
                if cmd is None:
                    return self._interrupt("blocked ahead", time)
                return cmd
            local.preview = ()
        turning_needed = abs(wrap(final-yaw)) > math.radians(.15)
        settled = distance < .001 and speed < .005 if turning_needed else distance < .003 and speed < .015
        if self.status == "moving" and settled:
            if last and world.spin((x,y), yaw, final) is not None:
                return self._interrupt("turn blocked", time)
            self.status = "turning"
        error = wrap((self.heading if self.status == "moving" else final) - yaw)
        if (self.status == "turning" and distance < .002 and abs(error) < math.radians(.5)
                and speed < .005 and abs(velocity[2]) < .02):
            if self.stable_since is None:
                self.stable_since = time
            if time - self.stable_since >= .1:
                if not last:
                    local.part += 1
                    local.progress = 0.
                    self.status = "moving"
                    self.stable_since = None
                elif self.future:
                    self._activate(self.future, time, world)
                    # 按实际锁头角和停车点复核下一段，避免沿用理想转向终态。
                    self.snapshot = None
                else:
                    self.cancel("arrived")
                return STOP
        else:
            self.stable_since = None

        # 平移的抗偏载交给板端。转向接近终点时发精确零，重新锁头。
        if self.status == "turning" and turning_needed:
            return 0., 0., max(-cfg.MAX_TURN, min(cfg.MAX_TURN, 6*error))
        # v²/(2a) + v·延迟 ≤ 剩余距离。给底盘一阶响应和指令周期留出制动距离。
        lag = cfg.BRAKE * (cfg.BODY_MASS / cfg.VELOCITY_GAIN + 1 / cfg.CONTROL_HZ)
        brake_speed = math.sqrt(lag*lag + 2*cfg.BRAKE*distance) - lag
        # 多枚棋子的静摩擦会使低速收尾产生毫米级稳态误差。
        gain = min(8. if self.allowed and distance < .012 else 4.,
                   min(cap, brake_speed)/max(distance, 1e-9))
        # 仅在带载收尾时补偿持续阻力。运动恢复、离开接触或越过目标时撤销。
        if (self.allowed and .0005 < distance < .025 and speed < .025
                and not any(math.dist((x,y),self.board.positions[i]) < .35
                            for i in self.board.protected)):
            if dx*velocity[0]+dy*velocity[1] >= 0.:
                self.push_bias = min(.065, self.push_bias + dt*min(.08,12*distance))
            else:
                self.push_bias = max(0.,self.push_bias-.1*dt)
            gain += self.push_bias/distance
        else:
            self.push_bias = 0.
        c, s = math.cos(yaw), math.sin(yaw)
        return (gain*(c*dx+s*dy), gain*(-s*dx+c*dy), 0.)
