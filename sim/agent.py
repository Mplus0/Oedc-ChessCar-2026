"""P10.8 整场自主循环控制器（支持 120 s 常规赛与 60 s 金球加赛）。"""
import math

from decision import select
from geometry import World, fits, rotate
from motion import STOP
from push import front_depth, retreat_command


class Agent:
    """仅读取观测与比赛时钟驱动 Match.collect，不访问裁判分数真值。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.failed = {}
        self.trips = []
        self.last_trip = None
        self.next_plan = 0.
        self.escape_until = 0.
        self.escape_cmd = STOP

    def _record_finished(self, game):
        trip = game.trip
        if trip is None or trip.active or trip is self.last_trip:
            return
        self.last_trip = trip
        self.trips.append({
            "targets": tuple(sorted(trip.targets)),
            "mode": trip.mode,
            "pickup": trip.pickup,
            "phase": trip.phase,
            "reason": trip.reason,
            "delivered": tuple(sorted(trip.delivered)),
            "scored": tuple(sorted(trip.scored)),
            "lost": tuple(sorted(trip.lost)),
            "delta": trip.delta,
            "duration": max(0., game.data.time - trip.started),
        })
        now = game.data.time
        if trip.phase != "success":
            self.failed[(trip.targets, trip.mode)] = now + 14.
            if trip.phase in ("no approach", "retreat blocked", "stalled", "lost cargo"):
                self.failed[trip.targets] = now + 9.

    def _in_goal_zone(self, obs, home):
        return front_depth(obs, home) >= 1.1 and abs(obs.y) < .46

    def _safe_escape(self, obs, home):
        # 门内严禁侧移或转向，只允许纯负纵移直退（若后方通畅）。
        if self._in_goal_zone(obs, home):
            dx, dy = rotate((-.25, 0.), obs.yaw)
            blockers = []
            for p in obs.pieces:
                bx, by = rotate((p.x - obs.x, p.y - obs.y), -obs.yaw)
                if bx >= .09:
                    continue
                if abs(by) < .146 + .0335 - .001 or (home * p.x > 1.1335 and abs(p.y) < .267):
                    blockers.append((p.x, p.y))
            rear = World(blockers, gap=.005)
            if rear.sweep((obs.x, obs.y), (obs.x + dx, obs.y + dy), obs.yaw) is None:
                return (-.22, 0., 0.)
            return STOP
        # 门外卡滞：向场心方向短距缓移脱离贴障状态。
        vx_w = -obs.x
        vy_w = -obs.y
        norm = max(1e-6, math.hypot(vx_w, vy_w))
        ux, uy = vx_w / norm * .20, vy_w / norm * .20
        bx, by = rotate((ux, uy), -obs.yaw)
        if fits(obs.x + ux * .35, obs.y + uy * .35, obs.yaw, .02):
            return (bx, by, 0.)
        return STOP

    def update(self, game):
        """在每个控制周期调用，返回给 Match.step 的额外脱困指令（正常返回 None）。"""
        if game.paused or game.ref.result or game.ref.settling:
            return None
        self._record_finished(game)
        if game.trip and game.trip.active:
            return None
        obs = game.observe()
        home = 1 if obs.team == "white" else -1
        if obs.time < self.escape_until:
            return self.escape_cmd
        if math.hypot(*game.data.qvel[:2]) > .04 or abs(game.data.qvel[2]) > .06:
            return STOP
        if obs.time < self.next_plan:
            return STOP
        # 若因异常停在门内，优先纯直线退至门外再重新选棋。
        if self._in_goal_zone(obs, home):
            cmd = self._safe_escape(obs, home)
            if cmd != STOP:
                self.escape_cmd = cmd
                self.escape_until = obs.time + .45
                return cmd
            self.next_plan = obs.time + .3
            return STOP
        choice = select(
            obs,
            golden=game.ref.golden,
            remaining=game.ref.remaining,
            contact=game.contact,
            failed=self.failed,
        )
        if choice is None and self.failed:
            # 清理冷却再试一次，避免后期仍有可收散棋却因历史冷却闲置。
            self.failed.clear()
            choice = select(
                obs,
                golden=game.ref.golden,
                remaining=game.ref.remaining,
                contact=game.contact,
            )
        if choice is not None:
            if game.collect(choice.targets, mode=choice.mode, pickup=choice.pickup):
                return None
        # 若车辆贴近棋子/围墙导致当前无可行绕背，短距向场心脱困后重试。
        strict = World((p.x, p.y) for p in obs.pieces)
        if strict.at((obs.x, obs.y), obs.yaw) is not None:
            cmd = self._safe_escape(obs, home)
            if cmd != STOP:
                self.escape_cmd = cmd
                self.escape_until = obs.time + .40
                return cmd
        self.next_plan = obs.time + .25
        return STOP
