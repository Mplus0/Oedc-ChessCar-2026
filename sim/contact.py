"""Gate membership from a planar observation."""
from geometry import RADIUS

def gate(piece, team):
    """己门附近的平放圆盘估计。压线、悬空与叠放不作为有效得分。"""
    depth = piece.x if team == "white" else -piece.x
    edge = min(depth-1.1, 1.5-depth, .3-abs(piece.y))
    if edge > RADIUS+1e-9 and piece.z <= .00855:
        return "inside"
    if edge >= -RADIUS:
        return "edge"
    return "field"


