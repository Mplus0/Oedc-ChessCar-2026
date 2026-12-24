# 光电象棋小车 · 完美平面感知
> 本目录是候选正式算法的精简仿真入口。不是实车驱动或视觉识别标定程序。

## 运行
Python 3.12，依赖 MuJoCo / NumPy / GLFW。安装 uv 后：
```bash
uv sync --locked
# 可选：构建本机精确几何加速（Linux/macOS，不是必须）
.venv/bin/python native/build.py
# 单车 GUI，本车自动执行
.venv/bin/python arena.py --seed 704928855
# 单车120秒实际仿真，独立裁判
.venv/bin/python run_match.py --seed 704928855 --out outputs/solo
# 双车同算法互相独立，非不同策略性能对照
.venv/bin/python run_match.py --seed 704928855 --dual --out outputs/duel
# 金球，或白方镜像
.venv/bin/python run_match.py --seed 704928855 --golden
.venv/bin/python run_match.py --seed 704928855 --white --mirror
# 渲染已记录的物理轨迹，需要 FFmpeg / 可用 MuJoCo 图形后端
.venv/bin/python render_match.py --out outputs/solo --movie outputs/solo.mp4
```
GUI：Tab 自动/手动，WASD 平移，Q/E 转向，X 停止，Space 暂停，R 重置，G 下一种子金球，N 下一种子常规，Esc 退出。单车和双车均为相同模型的真实物理推运，不修改棋子坐标作弊。镜像只用于独立对照。

## 代码
- `tactics.py`：常规选棋、侧翼补棋、门侧回收、限时清门（目标仅棋子）、金球评分及有限受阻恢复。
- `race.py`：分片决策生成、50 Hz 执行与位置反馈。
- `tactical_moves.py`、`wall_peel.py`、`rescue.py`：按需残局动作。
- `geometry.py`、`scoop.py`、`perception.py`：平面几何、铲口实收估计、观测接口。
- `arena.py`、`dual_arena.py`、`dcar.py`、`referee.py`：仿真与独立裁判；实际物理积分500 Hz、控制50 Hz。
- `run_match.py`、`render_match.py`：完整物理回放与渲染（后者不参与决策）。

正式运行策略只由 `arena.new_policy` 初始化。不使用对手车辆真实状态、裁判得分、真实棋子高度或未来运动作为决策输入；只使用平面棋子位置、棋种、颜色、自车姿态、时钟及上一发送指令。普通推棋允许偶然非主动接触。尚需实机验证感知延迟、轮速上限、摩擦、惯量、底盘闭环及真实接触行为。

## 当前基线（R92）

2026-12-24 冻结完美感知候选。独立盲测 40 场单车平均 44.525/45、最低 39、32 场满分；40 场双车对 R80 胜 31 场；40 场金球均成功，P90 9.527 s。全模式本车零墙接触。少数残局仍长时间停滞，双车最长连续接触 2.494 s，CPU 尾延迟未达目标，未在 Jetson 实测。本版仅为后续非完美感知仿真的正式基线，不代表全部验收目标通过。
