"""仿真时基。底盘指令周期与物理积分步长独立。"""
import math

PHYSICS_HZ = 500
CONTROL_HZ = 50


def control_stride(timestep, hz):
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError("控制频率必须为正有限数")
    ratio = 1 / (timestep * hz)
    if round(ratio) < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-9):
        raise ValueError("控制周期必须是物理步长的整数倍")
    return round(ratio)


# V3 运动参数，SI 单位。轮速、加速度、闭环响应均为待实车校准的初值。
BODY_MASS = 1.8
WHEEL_SPEED = 1.12
DRIVE_BUDGET = WHEEL_SPEED * .8
ARM = (.0954 + .216) / 2
MAX_SPEED = DRIVE_BUDGET
MAX_TURN = 1.6
ACCEL, BRAKE = 1.3, 1.8
TURN_ACCEL, TURN_BRAKE = 5., 7.
HOLD_GAIN = 10.
HOLD_RATE = 1.0
VELOCITY_GAIN, FORCE_LIMIT = 30., 6.
RATE_GAIN, TORQUE_LIMIT = .6, .5

# 固定航向空车过弯，SI 单位
BLEND_DISTANCE = .32
LATERAL_ACCEL = .95
PREVIEW_DT = .06
PREVIEW_STEPS = 11

# 对应 arena.model 的底盘偏航惯量与角速度等效闭环。
YAW_INERTIA = .023
YAW_TAU = YAW_INERTIA / RATE_GAIN
