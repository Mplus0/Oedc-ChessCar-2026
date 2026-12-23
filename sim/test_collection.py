"""P10.1～P10.5 专项回归：铲内统计、走廊与退路预检、执行保护、异常中断及金球验收。"""
import math
import unittest

import mujoco as mj
import numpy as np

from arena import Match, model
from benchmark_collection import scene
from delivery import Lane, lanes
from geometry import RADIUS, rotate
from motion import STOP
from overlay import Overlay
from perception import Observation, Piece
from push import front_depth, push_command, retreat_command
from referee import valid_ids
from scoop import inspect_scoop
from strategy import Trip


def make_obs(pieces, team="red", pose=(0., 0., 0.), t=0.):
    return Observation(t, team, *pose, tuple(pieces))


def run_trip(game, max_time=35., *, check_wall=True, check_retreat=True):
    trip = game.trip
    car = game.model.body("car").id
    d = game.data
    m = game.model
    while trip.active and d.time < max_time:
        game.step()
        if check_retreat and trip.phase == "retreat":
            vx, vy, w = game.drive.sent
            if vx > 0 or vy != 0. or w != 0.:
                raise AssertionError(f"退门出现非法指令: {game.drive.sent}")
        if check_wall:
            pairs = m.geom_bodyid[d.contact.geom]
            if np.any(((pairs[:, 0] == car) & (pairs[:, 1] == 0))
                      | ((pairs[:, 1] == car) & (pairs[:, 0] == 0))):
                raise AssertionError("车身触墙")
    return trip


class ScoopAndLaneTests(unittest.TestCase):
    def test_scoop_inside_multirow_stack_and_slip(self):
        # 4-3-2 多排推拥：推面前两枚（含1枚敌棋）连带前方第2、3排，另加1枚叠放上层棋与1枚远棋。
        pieces = (
            Piece(0, "red", "车", 5, .124, -.035, .0085),
            Piece(16, "white", "卒", 1, .124, .035, .0085),
            Piece(1, "red", "马", 3, .184, .0, .0085),
            Piece(2, "red", "兵", 1, .248, .0, .0085),
            Piece(3, "red", "帅", 10, .124, -.035, .0255),  # 叠放上层应忽略
            Piece(4, "red", "炮", 3, .50, .0, .0085),
        )
        obs = make_obs(pieces, "red", (0., 0., 0.))
        sc = inspect_scoop(obs)
        self.assertEqual(sc.inside, frozenset({0, 16, 1}))
        self.assertEqual(sc.loaded, frozenset({0, 16, 1, 2}))
        self.assertEqual(sc.own, frozenset({0, 1, 2}))
        self.assertEqual(sc.value, 9)
        self.assertAlmostEqual(sc.depth, .248 + RADIUS - .09, places=4)
        self.assertEqual(sc.slipped, frozenset())

        # 第 2 号棋脱离后应计入 slipped
        moved = pieces[:3] + (Piece(2, "red", "兵", 1, .248, .22, .0085),) + pieces[4:]
        sc2 = inspect_scoop(make_obs(moved, "red", (0., 0., 0.)), sc.loaded)
        self.assertEqual(sc2.slipped, frozenset({2}))
        self.assertNotIn(2, sc2.loaded)

    def test_lanes_bounds_occupied_wall_and_retreat_precheck(self):
        # 1. 墙角目标无可行走廊
        wall_obs = make_obs([Piece(0, "red", "车", 5, -1.46, .96, .0085)], "red", (-1., -.5, 0.))
        self.assertEqual(lanes(wall_obs, frozenset({0})), [])

        # 2. 侧边多棋不能把铲槽一半移出门侧线 |y|=0.30
        side_pieces = [
            Piece(0, "red", "车", 5, 0., .23, .0085),
            Piece(1, "red", "马", 3, -.07, .20, .0085),
        ]
        cands = lanes(make_obs(side_pieces, "red", (-1.4, -.85, 0.)), frozenset({0}))
        self.assertTrue(cands)
        best = cands[0]
        front = best.point(best.along(best.end)[0] + .1235)
        self.assertLessEqual(abs(front[1]) + (.142 - RADIUS) * abs(math.cos(best.yaw)), .262 + 1e-6)

        # 3. 退路预检：压线目标斜入时退门末端位于切入位后方，后方放阻挡棋应剔除被堵通道
        edge_clear = make_obs([Piece(0, "red", "车", 5, -1.13, .0, .0085)], "red", (-.5, -.6, 0.))
        clear_lanes = lanes(edge_clear, frozenset({0}))
        self.assertTrue(clear_lanes)
        # 在斜向退门通道后方放置阻挡棋（位于切入位之外，仅挡住退门段）
        angled = next(l for l in clear_lanes if abs(math.sin(l.yaw)) > .2)
        dx, dy = rotate((-.36, 0.), angled.yaw)
        bx, by = angled.end[0] + dx, angled.end[1] + dy
        blocked_obs = make_obs([
            Piece(0, "red", "车", 5, -1.13, .0, .0085),
            Piece(1, "white", "卒", 1, bx, by, .0085),
        ], "red", (-.5, -.6, 0.))
        blocked_lanes = lanes(blocked_obs, frozenset({0}))
        self.assertNotIn((angled.entry, angled.end, angled.yaw),
                         [(l.entry, l.end, l.yaw) for l in blocked_lanes])

        # 4. 已有门内占位棋保护：若上通道已有占位棋，候选走廊不得扫及占位棋
        occ = [
            Piece(0, "red", "车", 5, -.5, -.12, .0085),
            Piece(1, "red", "兵", 1, -1.28, .12, .0085),
            Piece(2, "red", "兵", 1, -1.36, .12, .0085),
        ]
        occ_lanes = lanes(make_obs(occ, "red", (-1.4, -.85, 0.)), frozenset({0}))
        self.assertTrue(occ_lanes)
        self.assertLess(occ_lanes[0].end[1], 0.)

        # 5. Lane.limit 随受推深度增大而收紧，防止多排撞底墙
        lane = clear_lanes[0]
        self.assertLess(lane.limit(.28), lane.limit(.07))

    def test_invalid_targets_and_depth_peak_hold(self):
        # 空目标、纯敌棋、已在门内有效棋、叠放上层棋、不存在 ID 均被拒绝
        obs = make_obs([
            Piece(0, "red", "车", 5, -1.25, 0., .0085),   # 已有效入红门
            Piece(1, "red", "马", 3, 0., 0., .0255),      # 叠放上层
            Piece(16, "white", "车", 5, 0., .2, .0085),   # 敌棋
            Piece(2, "red", "兵", 1, 0., -.2, .0085),
        ], "red", (-1.4, -.85, 0.))
        for bad in ([], [16], [0], [1], [2, 0], [99]):
            trip = Trip(obs, bad, False, True)
            self.assertFalse(trip.active)
            self.assertEqual(trip.phase, "invalid targets")

        # 进门末段单帧深度骤降时，_effective_depth 应保持包络防止冲撞底墙
        lane = Lane((0., 0.), (-1.16, 0.), math.pi, -1, frozenset({2}))
        near_obs = make_obs([
            Piece(2, "red", "车", 5, -1.12, 0., .0085),
            Piece(3, "red", "马", 3, -1.20, 0., .0085),  # 略微分离 13 mm
        ], "red", (-1.0, 0., math.pi))
        trip = Trip(obs, [2], False, True)
        trip.peak_depth = .24
        eff = trip._effective_depth(near_obs, lane)
        self.assertGreater(eff, .22)
        # 推门受阻测试：保护门内已有己棋时 push_command 应提前停稳
        prot_obs = make_obs([
            Piece(2, "red", "车", 5, -1.07, 0., .0085),
            Piece(5, "red", "帅", 10, -1.18, 0., .0085),
        ], "red", (-.95, 0., math.pi))
        sc = inspect_scoop(prot_obs)
        self.assertEqual(push_command(prot_obs, lane, sc, False, protected=frozenset({5})), 0.)


class CollectionPhysicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = model()

    def _game(self, seed=0, white=False, golden=False, contact=True):
        return Match(self.m, mj.MjData(self.m), seed=seed, white=white, golden=golden, contact=contact)

    def test_single_mirror_and_valid_ids(self):
        for white in (False, True):
            g = self._game(seed=0, white=white)
            ids = scene(g, "single")
            before = set(valid_ids(g.data))
            self.assertTrue(g.collect(ids))
            trip = run_trip(g)
            after = set(valid_ids(g.data))
            self.assertEqual(trip.phase, "success")
            self.assertEqual(trip.delivered, frozenset(ids))
            self.assertEqual(trip.lost, frozenset())
            self.assertGreater(trip.delta, 0)
            self.assertTrue(set(ids) <= (after - before))
            self.assertLess(front_depth(g.observe(), trip.lane.home), 1.1)

    def test_multirow_mixed_and_edge(self):
        for case, expected_own in (("rows", {0, 1, 2, 3, 4}), ("mixed", {0, 1}), ("edge", {0})):
            g = self._game(seed=0, white=False)
            ids = scene(g, case)
            before = set(valid_ids(g.data))
            if case == "edge":
                self.assertNotIn(0, before)  # 压线棋初始不计分
            self.assertTrue(g.collect(ids))
            trip = run_trip(g)
            after = set(valid_ids(g.data))
            self.assertEqual(trip.phase, "success", f"{case}: {trip.phase} {trip.reason}")
            self.assertEqual(trip.delivered, frozenset(expected_own))
            self.assertEqual(trip.lost, frozenset())
            self.assertTrue(expected_own <= after)
            if case == "mixed":
                self.assertNotIn(16, trip.delivered)  # 敌棋不计入己方得分

    def test_occupied_goal_and_dynamic_corridor_protection(self):
        # 1. 红白两队门内已有 6 枚有效己棋，送入第 7 枚时全部原有得分应完整保留
        for white in (False, True):
            g = self._game(seed=0, white=white)
            ids = scene(g, "occupied")
            before = set(valid_ids(g.data))
            self.assertEqual(len(before), 6)
            self.assertTrue(g.collect(ids))
            trip = run_trip(g)
            after = set(valid_ids(g.data))
            self.assertEqual(trip.phase, "success")
            self.assertEqual(trip.delivered, frozenset(ids))
            self.assertEqual(trip.lost, frozenset())
            self.assertTrue(before <= after)

        # 2. 动态走廊保护：push 途中在前方门内突然出现受保护己棋，不得将其撞出球门
        g = self._game(seed=0, white=False)
        ids = scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        xy[1, :3] = (-1.35, .15, .0085)  # 初始在门内有效区
        mj.mj_forward(g.model, g.data)
        self.assertIn(1, valid_ids(g.data))
        self.assertTrue(g.collect(ids))
        injected = False
        while g.trip.active and g.data.time < 30.:
            g.step()
            if g.trip.phase == "push" and not injected and g.observe().x < -.4:
                # 模拟受保护棋挡在推运正前方
                xy[1, :2] = (-1.32, g.observe().y)
                g.data.qvel[3 + 1 * 6:3 + 2 * 6] = 0
                mj.mj_forward(g.model, g.data)
                injected = True
        self.assertTrue(injected)
        self.assertIn(1, valid_ids(g.data))
        self.assertLess(front_depth(g.observe(), g.trip.lane.home), 1.1)

    def test_wall_unsolvable_and_target_moved(self):
        # 1. 墙角无解
        g = self._game(seed=0, white=False)
        scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        xy[0, :2] = (-1.46, .96)
        mj.mj_forward(g.model, g.data)
        self.assertTrue(g.collect(0))
        trip = run_trip(g, max_time=5.)
        self.assertEqual(trip.phase, "no approach")
        self.assertEqual(g.drive.sent, STOP)

        # 2. 接近途中目标移动 > 25 mm 应立即中止
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        for _ in range(500):
            g.step()
            if g.trip.phase == "approach" and g.data.time > .5:
                break
        g.data.qpos[3] += .08
        mj.mj_forward(g.model, g.data)
        for _ in range(20):
            g.step()
        self.assertFalse(g.trip.active)
        self.assertEqual(g.trip.phase, "target moved")
        self.assertEqual(g.drive.sent, STOP)

    def test_slip_and_transient_separation(self):
        # 1. 真实滑脱：push 途中把目标移出铲口侧方，应终止为 lost cargo 并记录 slipped
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        ejected = False
        while g.trip.active and g.data.time < 25.:
            g.step()
            if g.trip.phase == "push" and not ejected and g.observe().x < -.2:
                g.data.qpos[4] += .35
                g.data.qvel[3:9] = 0
                mj.mj_forward(g.model, g.data)
                ejected = True
        self.assertTrue(ejected)
        self.assertEqual(g.trip.phase, "lost cargo")
        self.assertIn(0, g.trip.slipped)

        # 2. 瞬时微脱离：push 途中目标向前弹开 18 mm（仍在铲口走廊内），不得误判 lost cargo
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        nudged = False
        while g.trip.active and g.data.time < 30.:
            g.step()
            if g.trip.phase == "push" and not nudged and g.observe().x < -.2:
                g.data.qpos[3] -= .018
                mj.mj_forward(g.model, g.data)
                nudged = True
        self.assertTrue(nudged)
        self.assertEqual(g.trip.phase, "success")
        self.assertEqual(g.trip.delivered, frozenset({0}))

    def test_retreat_temporary_and_permanent_block(self):
        # 1. 退路临时阻塞：阻塞期间必须纯停车（零横移、零转向），解除后直线退门成功
        g = self._game(seed=0, white=False)
        scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        self.assertTrue(g.collect(0))
        blocked_at = None
        cleared = False
        stopped_frames = 0
        while g.trip.active and g.data.time < 35.:
            g.step()
            if g.trip.phase == "retreat":
                vx, vy, w = g.drive.sent
                self.assertLessEqual(vx, 0.)
                self.assertEqual(vy, 0.)
                self.assertEqual(w, 0.)
                if blocked_at is None:
                    obs = g.observe()
                    dx, dy = rotate((-.22, 0.), obs.yaw)
                    xy[16, :2] = (obs.x + dx, obs.y + dy)
                    g.data.qvel[3 + 16 * 6:3 + 17 * 6] = 0
                    mj.mj_forward(g.model, g.data)
                    blocked_at = obs.time
                elif not cleared:
                    if g.drive.sent == STOP:
                        stopped_frames += 1
                    if g.data.time - blocked_at >= .35:
                        xy[16, :2] = (0., .75)
                        mj.mj_forward(g.model, g.data)
                        cleared = True
        self.assertIsNotNone(blocked_at)
        self.assertTrue(cleared)
        self.assertGreater(stopped_frames, 50)
        self.assertEqual(g.trip.phase, "success")
        self.assertLess(front_depth(g.observe(), g.trip.lane.home), 1.1)

        # 2. 退路持续阻塞：持续停车并最终报 retreat blocked，严禁横移或转向
        g = self._game(seed=0, white=False)
        scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        self.assertTrue(g.collect(0))
        placed = False
        while g.trip.active and g.data.time < 35.:
            g.step()
            if g.trip.phase == "retreat":
                vx, vy, w = g.drive.sent
                self.assertLessEqual(vx, 0.)
                self.assertEqual(vy, 0.)
                self.assertEqual(w, 0.)
                if not placed:
                    obs = g.observe()
                    dx, dy = rotate((-.22, 0.), obs.yaw)
                    xy[16, :2] = (obs.x + dx, obs.y + dy)
                    g.data.qvel[3 + 16 * 6:3 + 17 * 6] = 0
                    mj.mj_forward(g.model, g.data)
                    placed = True
        self.assertTrue(placed)
        self.assertEqual(g.trip.phase, "retreat blocked")
        self.assertEqual(g.drive.sent, STOP)

    def test_push_stall_inside_and_outside_goal(self):
        # 1. 门内推运堵转 -> 标记 push stalled 并安全退门，不停在门内
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        pin_pose = None
        while g.trip.active and g.data.time < 30.:
            if g.trip.phase == "push" and front_depth(g.observe(), g.trip.lane.home) > 1.15:
                if pin_pose is None:
                    pin_pose = tuple(g.data.qpos[:3])
                g.data.qpos[:3] = pin_pose
                g.data.qvel[:3] = 0
                mj.mj_forward(g.model, g.data)
            g.step()
            if g.trip.phase == "retreat":
                vx, vy, w = g.drive.sent
                self.assertLessEqual(vx, 0.)
                self.assertEqual(vy, 0.)
                self.assertEqual(w, 0.)
        self.assertEqual(g.trip.reason, "push stalled")
        self.assertIn("retreat", g.trip.history)
        self.assertLess(front_depth(g.observe(), g.trip.lane.home), 1.1)

        # 2. 门外堵转 -> 终止为 stalled
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        pin_pose = None
        while g.trip.active and g.data.time < 25.:
            if g.trip.phase == "push" and front_depth(g.observe(), g.trip.lane.home) < .6:
                if pin_pose is None:
                    pin_pose = tuple(g.data.qpos[:3])
                g.data.qpos[:3] = pin_pose
                g.data.qvel[:3] = 0
                mj.mj_forward(g.model, g.data)
            g.step()
        self.assertEqual(g.trip.phase, "stalled")
        self.assertEqual(g.drive.sent, STOP)

    def test_pause_resume_reposition_manual_and_switch(self):
        # 1. 空格暂停保留任务，恢复后继续完成
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        for _ in range(1200):
            g.step()
            if g.trip.phase == "push":
                break
        g.pause()
        frozen = g.observe()
        for _ in range(100):
            g.step()
        self.assertEqual(frozen, g.observe())
        self.assertEqual(g.drive.sent, STOP)
        self.assertTrue(g.trip.active)
        g.resume()
        trip = run_trip(g)
        self.assertEqual(trip.phase, "success")

        # 2. P 复位取消任务并回发车区
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        for _ in range(600):
            g.step()
        g.pause(reposition=True)
        self.assertFalse(g.trip.active)
        self.assertEqual(g.trip.phase, "cancelled")
        self.assertAlmostEqual(g.data.qpos[0], -1.404, places=3)
        self.assertAlmostEqual(g.data.qpos[1], -.85, places=3)
        self.assertEqual(g.drive.sent, STOP)

        # 3. 人工接管立即取消任务并执行手动速度
        g = self._game(seed=0, white=False)
        scene(g, "single")
        self.assertTrue(g.collect(0))
        for _ in range(400):
            g.step()
        self.assertTrue(g.trip.active)
        for _ in range(30):
            g.step(.3, 0., 0.)
        self.assertFalse(g.trip.active)
        self.assertEqual(g.trip.phase, "cancelled")
        self.assertGreater(g.drive.sent[0], 0.)

        # 4. 运行中切换任务（模拟重选并按 Enter）：先制动再执行新目标
        g = self._game(seed=0, white=False)
        scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        xy[1, :2] = (-.15, -.22)
        mj.mj_forward(g.model, g.data)
        self.assertTrue(g.collect(0))
        first = g.trip
        for _ in range(800):
            g.step()
            if math.hypot(*g.data.qvel[:2]) > .2:
                break
        self.assertTrue(g.collect(1))
        self.assertEqual(first.phase, "cancelled")
        self.assertEqual(g.trip.phase, "brake")
        trip2 = run_trip(g)
        self.assertEqual(trip2.phase, "success")
        self.assertEqual(trip2.delivered, frozenset({1}))

    def test_match_end_and_golden_goal(self):
        # 1. 常规赛终场到达时自动中止任务并停机
        g = self._game(seed=0, white=False)
        scene(g, "single")
        g.data.time = 119.5
        self.assertTrue(g.collect(0))
        for _ in range(300):
            g.step()
            if not g.trip.active:
                break
        self.assertFalse(g.trip.active)
        self.assertEqual(g.trip.phase, "match ended")
        self.assertEqual(g.drive.sent, STOP)

        # 2. 金球加赛：红白两队均在首球有效入框瞬间判胜结束，不执行退门
        for white in (False, True):
            g = self._game(seed=0, white=white, golden=True)
            ids = scene(g, "golden")
            self.assertTrue(g.collect(ids))
            trip = run_trip(g)
            self.assertEqual(g.ref.result, g.team)
            self.assertEqual(trip.phase, "success")
            self.assertNotIn("retreat", trip.history)
            self.assertIn(ids[0], valid_ids(g.data))
            self.assertEqual(g.drive.sent, STOP)

    def test_consecutive_two_trips(self):
        # 连续两趟收集：首趟占满球门中部后，第二趟应自动改走空闲边带且不带出首趟得分
        for seed in (42, 0):
            g = self._game(seed=seed, white=False)
            self.assertTrue(g.collect(0))
            trip1 = run_trip(g)
            self.assertEqual(trip1.phase, "success")
            after1 = set(valid_ids(g.data))
            self.assertIn(0, after1)
            # 重复传入已入区棋应被拒绝
            self.assertFalse(g.collect([0]))
            self.assertEqual(g.trip.phase, "invalid targets")
            # 选取一枚仍在场内的己方棋执行第二趟
            obs1 = g.observe()
            nxt = next(p.id for p in obs1.pieces if p.team == "red" and p.id not in after1)
            self.assertTrue(g.collect(nxt))
            trip2 = run_trip(g, max_time=g.data.time + 35.)
            after2 = set(valid_ids(g.data))
            self.assertEqual(trip2.phase, "success", f"seed={seed} target={nxt}: {trip2.phase} {trip2.reason}")
            self.assertEqual(trip2.delivered, frozenset({nxt}))
            self.assertGreater(trip2.delta, 0)
            if not trip2.lane.compact:
                self.assertEqual(trip2.lost, frozenset())
                self.assertTrue(after1 <= after2)

    def test_goal_compaction_when_width_occupied(self):
        # 球门横向全幅已有零散得分棋（无空通道）时，允许小角度直推向底墙压实且不挤出已有得分棋
        g = self._game(seed=0, white=False)
        scene(g, "single")
        xy = g.data.qpos[3:].reshape(32, 7)
        # 在门内前排横向放 3 枚己方棋占据上/中/下，后排底墙前仍留空间
        xy[1, :3] = (-1.20, -.18, .0085)
        xy[2, :3] = (-1.20, .0, .0085)
        xy[3, :3] = (-1.20, .18, .0085)
        xy[0, :3] = (-.35, .0, .0085)
        mj.mj_forward(g.model, g.data)
        before = set(valid_ids(g.data))
        self.assertEqual(before, {1, 2, 3})
        self.assertTrue(g.collect(0))
        trip = run_trip(g)
        after = set(valid_ids(g.data))
        self.assertEqual(trip.phase, "success")
        self.assertTrue(trip.lane.compact)
        self.assertEqual(trip.delivered, frozenset({0}))
        self.assertEqual(trip.lost, frozenset())
        self.assertTrue(before <= after)

    def test_sideline_straddling_piece(self):
        # 压在球门上/下侧线外缘的己方棋，应能由侧线向门内直推入框并纯直线撤离
        for white in (False, True):
            g = self._game(seed=0, white=white)
            scene(g, "single")
            tid = 16 if white else 0
            home = 1 if white else -1
            xy = g.data.qpos[3:].reshape(32, 7)
            xy[tid, :3] = (home * 1.24, home * -.32, .0085)
            mj.mj_forward(g.model, g.data)
            self.assertNotIn(tid, valid_ids(g.data))
            self.assertTrue(g.collect(tid, mode="sideline"))
            trip = run_trip(g)
            self.assertEqual(trip.phase, "success")
            self.assertEqual(trip.lane.mode, "sideline")
            self.assertEqual(trip.delivered, frozenset({tid}))
            self.assertIn(tid, valid_ids(g.data))

    def test_gui_selection_and_overlay(self):
        # 验证选择集合、Overlay 离屏渲染及取消/清空状态流转
        g = self._game(seed=42, white=False)
        overlay = Overlay()
        scn = mj.MjvScene(self.m, maxgeom=1200)
        opt = mj.MjvOption()
        cam = mj.MjvCamera()
        mj.mjv_defaultCamera(cam)
        g.selected.symmetric_difference_update([0])
        g.selected.symmetric_difference_update([1])
        self.assertEqual(g.selected, {0, 1})
        self.assertTrue(g.collect(g.selected))
        for _ in range(50):
            g.step()
        mj.mjv_updateScene(self.m, g.data, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scn)
        overlay.draw(scn, g)
        self.assertGreater(scn.ngeom, 0)
        g.stop()
        self.assertEqual(g.trip.phase, "cancelled")
        g.selected.clear()
        self.assertEqual(g.selected, set())


if __name__ == "__main__":
    unittest.main()
