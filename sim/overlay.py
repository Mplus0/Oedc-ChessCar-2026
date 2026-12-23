"""MuJoCo 俯视调试图层，不向物理模型添加碰撞体。"""
from collections import deque
import math
import mujoco as mj
import numpy as np

from geometry import PARTS, ENVELOPE, PIECE_GAP, RADIUS, World, corners, rotate
from planning import obstacle_box

CYAN = (.05, .9, 1., 1.)
GREEN = (.2, 1., .45, 1.)
YELLOW = (1., .83, .12, 1.)
ORANGE = (1., .36, .04, 1.)
RED = (1., .08, .12, 1.)
BLUE = (.15, .5, 1., 1.)
IDENTITY = np.eye(3).ravel()


def line(scene, a, b, color, z=.02, width=.003):
    if scene.ngeom >= scene.maxgeom-34 or math.dist(a, b) < 1e-7:
        return
    g = scene.geoms[scene.ngeom]
    mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                    IDENTITY, np.asarray(color, dtype=np.float32))
    mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, width,
                     np.array([*a, z]), np.array([*b, z]))
    scene.ngeom += 1


def outline(scene, points, color, z):
    for a, b in zip(points, points[1:]+points[:1]):
        line(scene, a, b, color, z, .0017)


def dot(scene, p, color, radius, z=.035):
    if scene.ngeom >= scene.maxgeom-34:
        return
    mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_SPHERE,
                    np.full(3, radius), np.array([*p, z]), IDENTITY,
                    np.asarray(color, dtype=np.float32))
    scene.ngeom += 1


class Overlay:
    def __init__(self):
        self.layers = {'H'}
        self.samples = deque(maxlen=1000)
        self.figure = mj.MjvFigure()
        fig = self.figure
        mj.mjv_defaultFigure(fig)
        fig.title = "Speed (m/s)"
        fig.flg_extend = 0
        fig.range[:] = [[-6,0],[0,1]]
        fig.gridsize[:] = [4,3]
        fig.linergb[:2] = [GREEN[:3], ORANGE[:3]]
        fig.linename[0] = "Actual"
        fig.linename[1] = "Command"
        fig.flg_legend = 1
        self.trail = deque(maxlen=320)
        self.last_tick = -1

    def chart(self, rect, ctx, game):
        if 'H' not in self.layers:
            return
        fig = self.figure
        n = len(self.samples)
        data = np.asarray(self.samples)
        for idx in range(2):
            fig.linepnt[idx] = n
            fig.linedata[idx, :2*n:2] = data[:,0]-game.data.time
            fig.linedata[idx, 1:2*n:2] = data[:,1+idx]
        width, height = rect.width//4, rect.height//5
        mj.mjr_figure(mj.MjrRect(rect.width-width, rect.height-height, width, height), fig, ctx)

    def draw(self, scene, game):
        x, y, yaw = map(float, game.data.qpos[:3])
        if game.tick < self.last_tick or (self.trail and math.dist(self.trail[-1], (x,y)) > .15):
            self.trail.clear()
        if game.tick < self.last_tick:
            self.samples.clear()
        if not self.samples or game.data.time-self.samples[-1][0] >= .009:
            self.samples.append((game.data.time, math.hypot(*game.data.qvel[:2]),
                                 math.hypot(*game.drive.sent[:2])))
        self.last_tick = game.tick
        if not self.trail or math.dist(self.trail[-1], (x, y)) > .016:
            self.trail.append((x, y))
        if 'T' in self.layers:
            for a, b in zip(self.trail, list(self.trail)[1:]):
                line(scene, a, b, BLUE, .009)
        trip = game.trip
        loaded = set()
        marked = game.selected
        if trip and trip.active:
            loaded = trip.scoop.loaded
            marked = marked | trip.targets
            if trip.lane:
                lane = trip.lane
                if lane.mode == "wing":
                    for side in (.09, .19):
                        dx,dy = rotate((side,0.),lane.yaw)
                        a,b = lane.entry,lane.end
                        line(scene,(a[0]+dx,a[1]+dy),(b[0]+dx,b[1]+dy),GREEN,.012)
                    dot(scene,lane.entry,(.85,.3,1.,1.),.023)
                    dx,dy = rotate((.14, lane.push_side*(.146+RADIUS)),lane.yaw)
                    dot(scene,(lane.end[0]+dx,lane.end[1]+dy),ORANGE,.023)
                else:
                    for side in (-.142,.142):
                        dx,dy = rotate((0.,side),lane.yaw)
                        a,b = lane.entry,lane.end
                        line(scene,(a[0]+dx,a[1]+dy),(b[0]+dx,b[1]+dy),GREEN,.012)
                    dot(scene,lane.entry,(.85,.3,1.,1.),.023)
                    dot(scene,lane.point(lane.along(lane.end)[0]+.1235),ORANGE,.023)
        if marked or loaded:
            for p in game.observe().pieces:
                if p.id in marked or p.id in loaded:
                    dot(scene,(p.x,p.y),BLUE if p.id in loaded else YELLOW,.015,.035)
        if game.contact:
            board = game.obstacles()
            for i in board.protected | game.motion.allowed:
                p = board.pieces[i]
                color = RED if i in board.protected else YELLOW
                ring = [(p.x+.038*math.cos(j*math.pi/6),p.y+.038*math.sin(j*math.pi/6))
                        for j in range(12)]
                outline(scene,ring,color,.024)
        route = game.motion.route
        if 'B' in self.layers:
            for p in route.nodes:
                dot(scene, p, YELLOW, .009)
        local = game.motion.local
        if local:
            if 'B' in self.layers:
                for a, b in zip(route.path, route.path[1:]):
                    line(scene, a, b, YELLOW, .013)
            for part in local.parts:
                for a, b in zip(part.points, part.points[1:]):
                    if scene.ngeom < scene.maxgeom-200:
                        line(scene, a, b, GREEN, .014, .004)
            if local.turn:
                for i in range(9):
                    s = local.turn.start+(local.turn.end-local.turn.start)*i/8
                    x, y = local.profile.sample(s)[0]
                    angle = local.turn.sample(s)[0]
                    tip = x+.07*math.cos(angle), y+.07*math.sin(angle)
                    line(scene, (x,y), tip, CYAN, .023)
                    dot(scene, tip, CYAN, .006, .023)
            for a,b in zip(local.preview, local.preview[1:]):
                line(scene, a, b, ORANGE, .029, .006)
            if local.preview:
                dot(scene, local.preview[-1], ORANGE, .014)
        elif route.path and route.path[0] != route.path[-1]:
            line(scene, *route.path, GREEN, .014, .004)
        if game.motion.future:
            dot(scene, route.path[-1], ORANGE, .022)
            for leg in game.motion.future:
                for a, b in zip(leg.route.path, leg.route.path[1:]):
                    line(scene, a, b, GREEN, .014, .004)
        if route.blocker is not None and route.blocker >= 0:
            p = game.observe().pieces[route.blocker]
            dot(scene, (p.x, p.y), RED, .012, .045)
        if self.layers & {'M', 'C'}:
            centers = [(p.x, p.y) for p in game.observe().pieces]
            if 'M' in self.layers:
                for p in centers:
                    outline(scene, obstacle_box(p, yaw, RADIUS+PIECE_GAP), (.98,.24,.18,.52), .006)
            if 'C' in self.layers:
                hit = World(centers, gap=0).at((x,y), yaw)
                for box in (ENVELOPE, *PARTS):
                    pts = [(x+u,y+v) for u,v in (rotate(p, yaw) for p in corners(box))]
                    outline(scene, pts, RED if hit is not None else CYAN, .112)
