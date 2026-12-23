"""完美感知。两队共用场地坐标，X 正向指向白方球门。"""
from dataclasses import dataclass
import numpy as np

VALUES = dict(zip("帅将车马炮相象仕士兵卒", (10, 10, 5, 3, 3, 2, 2, 2, 2, 1, 1)))


@dataclass(frozen=True, slots=True)
class Piece:
    id: int
    team: str
    kind: str
    value: int
    x: float
    y: float
    z: float


@dataclass(frozen=True, slots=True)
class Observation:
    time: float
    team: str
    x: float
    y: float
    yaw: float
    pieces: tuple[Piece, ...]


def deal(seed):
    """棋种使用独立随机流，保持已有布棋种子的坐标不变。"""
    rng = np.random.default_rng([seed, 2026])
    return tuple(str(k) for side in ("帅车车马马炮炮相相仕仕兵兵兵兵兵", "将车车马马炮炮象象士士卒卒卒卒卒")
                 for k in rng.permutation(list(side)))


def observe(data, kinds, team):
    poses = data.qpos[3:].reshape(32, 7)
    pieces = tuple(Piece(i, "red" if i < 16 else "white", k, VALUES[k],
                         *map(float, pose[:3]))
                   for i, (k, pose) in enumerate(zip(kinds, poses, strict=True)))
    return Observation(data.time, team, *map(float, data.qpos[:3]), pieces)
