"""V3 手动推棋试验场。SI 单位，质量、驱动力和摩擦为试验初值。"""
import argparse
import math
import time

import mujoco as mj
import numpy as np

import config as cfg
from dcar import Drive
from config import CONTROL_HZ, PHYSICS_HZ, control_stride
from geometry import World
from contact import Board
from motion import Motion, STOP
from agent import Agent
from perception import deal, observe
from referee import Referee, valid_ids
from strategy import Trip


def layout(seed):
    rng = np.random.default_rng(seed)
    points = []
    for _ in range(5000):
        p = rng.uniform(-.266, .266, 2)
        if all(math.dist(p, q) > .069 for q in points):
            points.append(p)
            if len(points) == 32:
                return np.array(points)
    raise RuntimeError("布棋失败，请更换随机种子")


def model():
    xml = [f'''<mujoco>
    <option timestep="{1 / PHYSICS_HZ}" cone="elliptic"/>
    <visual><global offwidth="900" offheight="600"/></visual>
    <worldbody>
    <light pos="0 0 4" directional="true"/>
    <geom type="box" pos="0 0 -.025" size="1.52 1.02 .025" rgba=".18 .28 .31 1"/>
    ''']
    for sign, color in [(-1, ".64 .25 .22"), (1, ".5 .61 .67")]:
        xml.append(f'''
        <geom type="box" pos="{1.51*sign} 0 .15" size=".01 1 .15"/>
        <geom type="box" pos="0 {1.01*sign} .15" size="1.52 .01 .15"/>
        <geom type="box" pos="{1.3*sign} 0 0" size=".2 .3 .0001"
              contype="0" conaffinity="0" rgba="{color} 1"/>''')
    xml.append(f'''
    <body name="car">
      <inertial pos="0 0 .06" mass="{cfg.BODY_MASS}" diaginertia=".013 .013 {cfg.YAW_INERTIA}"/>
      <joint type="slide" axis="1 0 0"/>
      <joint type="slide" axis="0 1 0"/>
      <joint type="hinge" axis="0 0 1"/>
      <geom type="box" size=".086 .124 .05" pos="0 0 .055" rgba=".09 .14 .19 1"/>
      <geom type="box" size=".002 .146 .008" pos=".088 0 .012" rgba="1 .62 .12 1"/>
      <geom type="box" size=".05 .002 .007" pos=".14 .144 .011" rgba="1 .62 .12 1"/>
      <geom type="box" size=".05 .002 .007" pos=".14 -.144 .011" rgba="1 .62 .12 1"/>
      <geom type="box" size=".012 .1 .002" pos=".065 0 .106" rgba="1 .62 .12 1"/>
    </body>''')
    for i in range(32):
        color = ".98 .16 .1" if i < 16 else ".93 .95 .98"
        xml.append(f'''<body name="piece{i}"><freejoint/>
            <geom type="cylinder" size=".0335 .0085" mass=".045"
                  friction=".36 .002 .0001" priority="1" rgba="{color} 1"/>
            </body>''')
    return mj.MjModel.from_xml_string(''.join(xml) + '</worldbody></mujoco>')


def reset(m, d, seed, white=False):
    mj.mj_resetData(m, d)
    d.qpos[:3] = (1.404, .85, math.pi) if white else (-1.404, -.85, 0)
    pieces = d.qpos[3:].reshape(32, 7)
    pieces[:, :2] = layout(seed)
    pieces[:, 2] = .00851
    mj.mj_forward(m, d)


def step(m, d, forward, left, turn):
    # 车体系速度目标转到场地系，限制推力以保留碰撞反馈。
    c, s = math.cos(d.qpos[2]), math.sin(d.qpos[2])
    vx, vy = c*forward-s*left, s*forward+c*left
    fx, fy = cfg.VELOCITY_GAIN*(vx-d.qvel[0]), cfg.VELOCITY_GAIN*(vy-d.qvel[1])
    scale = max(1, math.hypot(fx, fy)/cfg.FORCE_LIMIT)
    d.qfrc_applied[:3] = fx/scale, fy/scale, np.clip(cfg.RATE_GAIN*(turn-d.qvel[2]), -cfg.TORQUE_LIMIT, cfg.TORQUE_LIMIT)
    mj.mj_step(m, d)


class Match:
    def __init__(self, model, data, seed=42, white=False, golden=False, *, control_hz=CONTROL_HZ, contact=False, auto=False):
        self.contact = contact
        self.auto = auto
        self.agent = Agent()
        self.stride = control_stride(model.opt.timestep, control_hz)
        self.model, self.data = model, data
        self.white = white
        self.team = "white" if white else "red"
        self.reset(seed, golden)

    def reset(self, seed, golden=False):
        self.targets = frozenset()
        self.selected = set()
        self.trip = None
        self.agent.reset()
        self.tick = 0
        self.command = STOP
        self.motion = Motion()
        self.seed = seed
        reset(self.model, self.data, seed, self.white)
        self.drive = Drive(float(self.data.qpos[2]))
        self.ref = Referee(deal(seed), golden)
        self.paused = False

    def observe(self):
        return observe(self.data, self.ref.kinds, self.team)

    def pause(self, reposition=False):
        if self.ref.result or self.ref.settling:
            return
        self.paused = True
        self.drive.cut()
        self.command = STOP
        if reposition:
            self.stop()
            self.agent.reset()
            self.data.qpos[:3] = (1.404, .85, math.pi) if self.white else (-1.404, -.85, 0)
            self.data.qvel[:3] = self.data.qfrc_applied[:3] = 0
            mj.mj_forward(self.model, self.data)

    def resume(self):
        self.paused = False

    def obstacles(self):
        obs = self.observe()
        if self.contact:
            return Board(obs,self.ref.golden,self.targets)
        return World((p.x,p.y) for p in obs.pieces)

    def collect(self, targets, *, mode="rear", pickup=False):
        """指定一枚或一组棋子 ID 及收集模式（rear/oblique/strafe/wing/pickup）。"""
        if self.paused or self.ref.result or self.ref.settling:
            return False
        self.stop()
        obs = self.observe()
        self.trip = Trip(obs, [int(targets)] if isinstance(targets,(int,np.integer)) else targets,
                         self.ref.golden,self.contact,mode=mode,pickup=pickup)
        self.initial_ids = set(valid_ids(self.data)) & {p.id for p in obs.pieces if p.team==self.team}
        return self.trip.active

    def go_to(self, x, y, yaw=None, *, targets=()):
        if self.paused or self.ref.result or self.ref.settling:
            return False
        if self.trip and self.trip.active:
            self.stop()
        # 改点时车辆可能仍在滑行，先制动，停稳后从实际位置重新计算路径。
        if not all(math.isfinite(v) for v in (x, y, yaw if yaw is not None else 0.)):
            self.stop()
            raise ValueError("目标必须为有限值")
        self.targets = frozenset(targets)
        if math.hypot(*self.data.qvel[:2]) > .005 or abs(self.data.qvel[2]) > .02:
            self.stop()
            self.motion.status = "braking"
            self.motion.target = (x, y, float(self.data.qpos[2]) if yaw is None else yaw)
            self.motion.deadline = self.data.time + 2.
            return True
        world = self.obstacles()
        accepted = self.motion.start(self.data.qpos[:3], self.data.time, x, y, yaw, world=world)
        if not accepted:
            self.drive.cut()
            self.command = STOP
        return accepted

    def turn_to(self, yaw):
        return self.go_to(*self.data.qpos[:2], yaw)

    def stop(self):
        if self.trip and self.trip.active:
            self.trip.finish("cancelled")
        self.motion.cancel()
        self.drive.cut()
        self.command = STOP

    def step(self, forward=0., left=0., turn=0.):
        """每次推进一个物理步。普通指令采样保持，停止和裁判抢占逐步生效。"""
        if self.paused or self.ref.result:
            return
        manual = (forward, left, turn)
        if not all(map(math.isfinite, manual)):
            self.stop()
            raise ValueError("速度指令必须为有限值")
        if any(manual):
            self.auto = False
            if self.trip and self.trip.active:
                self.stop()
        escape = None
        if self.auto and not self.ref.settling and self.tick % self.stride == 0:
            escape = self.agent.update(self)
        if self.ref.settling:
            self.stop()
        elif self.trip and self.trip.active:
            if self.tick % self.stride == 0:
                obs = self.observe()
                dt = self.stride*self.model.opt.timestep
                self.command = self.trip.command(obs,self.motion,self.data.qvel[:3],self.drive.sent,dt)
                if self.trip.phase=="verify" and obs.time-self.trip.since>=.35:
                    self.trip.verify(self.ref.score,self.initial_ids,obs)
                if not self.trip.active:
                    self.stop()
                elif self.command==STOP and (self.trip.phase!="approach" or self.motion.status=="replanning"):
                    self.drive.cut()
                else:
                    self.drive.update(self.command,dt,obs.yaw)
        else:
            if any(manual) and self.motion.target is not None:
                self.motion.cancel()
                self.command = STOP
            if self.motion.target is None and not any(manual):
                self.command = STOP
            if self.tick % self.stride == 0:
                if self.motion.status == "braking":
                    if self.data.time >= self.motion.deadline:
                        self.motion.cancel("timeout")
                    elif math.hypot(*self.data.qvel[:2]) <= .005 and abs(self.data.qvel[2]) <= .02:
                        self.go_to(*self.motion.target,targets=self.targets)
                auto = self.motion.target is not None and self.motion.status != "braking"
                self.command = (self.motion.command(
                    self.data.qpos[:3], self.data.qvel[:3], self.data.time,
                    self.drive.sent, self.stride*self.model.opt.timestep,
                    self.obstacles())
                    if auto else (escape if escape is not None else manual))
                if auto and (self.motion.status == "replanning" or self.motion.target is None):
                    self.drive.cut()
                else:
                    self.drive.update(self.command, self.stride*self.model.opt.timestep,
                                      self.data.qpos[2])
        step(self.model, self.data, *self.drive.servo(self.data.qpos[2]))
        self.tick += 1
        self.ref.update(self.data, self.model.opt.timestep)
        if self.ref.result or self.ref.settling:
            if self.trip and self.trip.active:
                if self.ref.golden and self.ref.result==self.team:
                    self.trip.verify(self.ref.score,self.initial_ids,self.observe())
                else:
                    self.trip.finish("match ended")
            self.stop()


def camera():
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.azimuth, cam.elevation, cam.distance = 90, -90, 3.05
    return cam


def play(m, d, seed, white, golden=False):
    game = Match(m, d, seed, white, golden, contact=True)
    import glfw as g
    from overlay import Overlay
    overlay = Overlay()
    if not g.init():
        raise RuntimeError("GLFW 初始化失败")
    try:
        window = g.create_window(1080, 720, "ChessCar V3   |   WASD   Q/E   R: reset   Esc: quit", None, None)
        if not window:
            raise RuntimeError("无法创建窗口")
        g.make_context_current(window)
        g.swap_interval(1)
        scene = mj.MjvScene(m, maxgeom=1200)
        ctx = mj.MjrContext(m, mj.mjtFontScale.mjFONTSCALE_150)
        cam, opt = camera(), mj.MjvOption()
        def key(k):
            return g.get_key(window, k) == g.PRESS
        show_values = False

        def on_key(window, code, scan, action, mods):
            nonlocal show_values
            if action != g.PRESS:
                return
            if code in (g.KEY_C, g.KEY_M, g.KEY_T, g.KEY_B, g.KEY_H):
                overlay.layers.symmetric_difference_update([chr(code)])
            elif code in (g.KEY_ENTER, g.KEY_KP_ENTER) and game.selected:
                if game.collect(game.selected):
                    game.selected.clear()
            elif code == g.KEY_BACKSPACE:
                game.selected.clear()
            elif code == g.KEY_F:
                game.stop()
                game.contact = not game.contact
            elif code == g.KEY_TAB:
                game.auto = not game.auto
                if not game.auto:
                    game.stop()
            elif code == g.KEY_X:
                game.auto = False
                game.stop()
            elif code == g.KEY_V:
                show_values = not show_values
            elif code == g.KEY_R:
                game.reset(game.seed, game.ref.golden)
            elif code in (g.KEY_G, g.KEY_N):
                game.reset(game.seed + 1, code == g.KEY_G)
            elif code == g.KEY_SPACE:
                game.resume() if game.paused else game.pause()
            elif code == g.KEY_P:
                game.pause(reposition=True)

        def on_click(window, button, action, mods):
            if action != g.PRESS:
                return
            width, height = g.get_window_size(window)
            if not width or not height:
                return
            px, py = g.get_cursor_pos(window)
            # 固定正俯视透视相机，按地面深度反投影。光标和窗口均用逻辑像素。
            scale = 2*cam.distance*math.tan(math.radians(m.vis.global_.fovy)/2)/height
            x, y = (px-width/2)*scale, (height/2-py)*scale
            if button == g.MOUSE_BUTTON_LEFT and mods & (g.MOD_CONTROL | g.MOD_SUPER):
                dist, i = min((math.hypot(p.x-x,p.y-y),p.id) for p in game.observe().pieces)
                if dist < .045:
                    game.selected.symmetric_difference_update([i])
            elif button == g.MOUSE_BUTTON_LEFT:
                yaw = float(d.qpos[2])+math.pi if mods & g.MOD_SHIFT else None
                game.go_to(x, y, yaw)
            elif button == g.MOUSE_BUTTON_RIGHT:
                tx, ty = (game.motion.target[:2] if (game.motion.target and not (game.trip and game.trip.active))
                          else d.qpos[:2])
                if math.hypot(y-ty, x-tx) > .001:
                    game.go_to(tx, ty, math.atan2(y-ty, x-tx))

        g.set_mouse_button_callback(window, on_click)
        g.set_key_callback(window, on_key)
        prev = time.monotonic()
        budget = 0
        while not g.window_should_close(window):
            g.poll_events()
            if key(g.KEY_ESCAPE):
                break
            now = time.monotonic()
            budget += min(now-prev, .05)
            prev = now
            f = key(g.KEY_W)-key(g.KEY_S)
            l = key(g.KEY_A)-key(g.KEY_D)
            w = key(g.KEY_Q)-key(g.KEY_E)
            speed = cfg.MAX_SPEED/max(1, math.hypot(f, l))
            braking = key(g.KEY_X)
            while budget >= m.opt.timestep:
                if braking:
                    game.stop()
                    game.step()
                else:
                    game.step(f*speed, l*speed, cfg.MAX_TURN*w)
                budget -= m.opt.timestep
            mj.mjv_updateScene(m, d, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
            overlay.draw(scene, game)
            target = game.motion.target
            if target:
                x, y, yaw = target
                arrow = scene.geoms[scene.ngeom]
                mj.mjv_initGeom(arrow, mj.mjtGeom.mjGEOM_ARROW, np.zeros(3),
                                np.zeros(3), np.eye(3).ravel(),
                                np.array([.1, 1., .65, 1.], dtype=np.float32))
                mj.mjv_connector(arrow, mj.mjtGeom.mjGEOM_ARROW, .012,
                                 np.array([x, y, .03]),
                                 np.array([x+.13*math.cos(yaw), y+.13*math.sin(yaw), .03]))
                scene.ngeom += 1
            if show_values:
                for piece in game.observe().pieces:
                    label = scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(label, mj.mjtGeom.mjGEOM_LABEL, np.zeros(3),
                                    np.array([piece.x, piece.y, piece.z+.012]),
                                    np.eye(3).ravel(), np.array([1., 1., 0., 1.], dtype=np.float32))
                    label.label = str(piece.value)
                    scene.ngeom += 1
            rect = mj.MjrRect(0, 0, *g.get_framebuffer_size(window))
            mj.mjr_render(rect, scene, ctx)
            overlay.chart(rect, ctx, game)
            ref = game.ref
            state = ref.result or ("paused" if game.paused else "settling" if ref.settling else "live")
            mode = "Golden" if ref.golden else "Regular"
            g.set_window_title(window, f"ChessCar   {mode}   {ref.remaining:.1f}s   "
                               f"Red {ref.score.red}   White {ref.score.white}   "
                               f"{state}   seed {game.seed}")
            vx, vy, wz = game.drive.sent
            lock = game.drive.heading
            drive_mode = ("TURN" if wz else "STOP") if lock is None else f"HOLD {math.degrees(lock)%360:.1f}"
            trip = game.trip
            detail = f"{'AUTO   ' if game.auto else ''}Selected {sorted(game.selected)}"
            if trip:
                detail += (f"   Trip {trip.phase}({trip.mode})   in {len(trip.scoop.inside)}"
                           f"   pushing {len(trip.scoop.loaded)}   net {trip.delta:+d}")
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT,
                           rect, f"{mode}   {ref.remaining:.1f}s   {state}\n{detail}\n"
                           f"RED {ref.score.red}   WHITE {ref.score.white}\n"
                           f"{game.motion.status}   x {d.qpos[0]:.3f}   y {d.qpos[1]:.3f}   "
                           f"yaw {math.degrees(d.qpos[2])%360:.1f} deg\n"
                           f"{'P8' if game.contact else 'Strict'}  planned {len(game.motion.allowed)}  "
                           f"cost {game.motion.cost or 0.:.2f}\n"
                           f"Replans {game.motion.replans}  {game.motion.reason}\n"
                           f"v {math.hypot(*d.qvel[:2]):.2f} m/s   {drive_mode}   cmd {vx:+.2f} {vy:+.2f} {wz:+.2f}",
                           "", ctx)
            mj.mjr_overlay(mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                           rect, "Tab: auto match   Cmd/Ctrl + click: select   Enter: collect   Backspace: clear\nF P8   C body   M limits   B nodes   T trail   H speed   X stop",
                           "", ctx)
            g.swap_buffers(window)
        ctx.free()
    finally:
        g.terminate()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--white", action="store_true")
    parser.add_argument("--golden", action="store_true")
    args = parser.parse_args()
    m = model()
    data = mj.MjData(m)
    play(m, data, args.seed, args.white, args.golden)
