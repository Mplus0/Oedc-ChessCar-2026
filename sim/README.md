# V3 手动推棋试验场

在已配置的 Mac 上双击 `启动仿真.command`，或在仓库根目录执行以下命令。

```sh
cd sim
./启动仿真.command
# 换到白方并更换布局
./启动仿真.command --white --seed 17
```

W/S 前后，A/D 横移，Q/E 左右旋转，松键减速。R 恢复同一局，Esc 退出。默认红方左下发车，朝右。先按 W+A 离开两侧墙，再旋转对准中央棋堆。橙色开口为车头，门区色块不参与碰撞。

## 本机环境

`./uv` 是项目启动脚本，使用 `.local/bin/uv`，将 Python 和下载缓存放在 `.local/`，依赖放在 `.venv/`。这些目录由 Git 忽略。新克隆的 macOS arm64 环境可在 sim 目录执行以下步骤，已配置的机器直接运行即可。

```sh
mkdir -p .local
curl -fsSL https://astral.sh/uv/0.14.0/install.sh -o .local/install.sh
UV_UNMANAGED_INSTALL="$PWD/.local/bin" sh .local/install.sh
./uv sync --locked
./uv run --locked python -m unittest -v
```

测试覆盖随机布局边界、棋子间距、两侧发车直推和同盘复位。物理测试无需窗口，交互界面使用 GLFW。

## 当前范围

场地 3 × 2 m，四面围挡，红白各 16 枚直径 67 mm、厚 17 mm 的圆柱棋子。前铲内宽 284 mm、内深 100 mm，底沿离地 4 mm。车身与侧翼高度采用简化外形。车体由平面合力与力矩驱动，未逐轮建模。车重 1.8 kg、棋重 45 g、摩擦和推力均为试验初值，待真机校准。

## 比赛与裁判

窗口左上角显示净剩余时间和红白两方的即时有效分。打开后自动开始，计时使用物理仿真时间。

| 按键 | 功能 |
| --- | --- |
| V | 显示或隐藏棋子分值，仅改变画面 |
| 空格 | 暂停或继续 |
| P | 模拟裁判互卡暂停，车辆回发车区，保留棋局和净时间。空格恢复 |
| R | 当前种子、当前模式重开 |
| N / G | 下一种子重布常规赛 / 金球赛。启动参数 `--golden` 可直接进入金球 |

常规赛 120 s 后停止驱动，等待静止再判分。稳定 0.1 s 后锁定结果，3 s 仍未稳定标记 `review`。完整投影须在己方门内且不压线，按圆柱最低点距地面不超过 0.05 mm 近似接地。上层棋不计，已入门再被推出会失分。结果 `red` / `white` 为胜方，`golden_required` 表示需加赛，按 G 开始新局。

金球 60 s 内首个有效进球获胜，窗口仍显示棋子分值供核查。双方同一物理步进球或均未进球时返回 `weigh`，调用 `referee.resolve_weight(红方克数, 白方克数)` 比较检录读数，同重则再赛。未模拟人工判罚与违规扣分。

## 完美感知与算法接入

在 sim 目录用以下 Python 代码创建一局。调用 Match.step 推进物理和裁判，直接使用底层 arena.step 只推进物理。

```python
import mujoco as mj
from arena import Match, model

m = model()
game = Match(m, mj.MjData(m), seed=42, white=False)
game.step(0.2, 0.0, 0.0)  # 车体系前进、左移、逆时针转速
obs = game.observe()
print(obs.team, obs.time, obs.x, obs.y, obs.yaw)
print(obs.pieces[0])
print(game.ref.remaining, game.ref.score, game.ref.result)
```

`observe()` 返回独立不可变快照。坐标单位 m，航向 rad，时间 s。两方共用场地中心原点，红门在 −X，白门在 +X。每枚棋提供局内 id、team、kind、value 和棋心 x/y/z。完美感知可见全部 32 枚棋，含金球局，金球策略应忽略分值。裁判结果供评测，策略无需读取真实得分。

当前为纯 Python 仿真。受限感知、自主选棋和参数优化待开发，见[仿真方案](../docs/10_MuJoCo仿真与感知对照实验.md)。

## 定点移动与航向调整

- 左键指定底板中心目标，保持当前朝向自动绕棋。右键指定车头朝向，静止时以车心为起点，移动中以目标点为起点。绿色箭头指示目标位姿。
- 从红方发车区出发，先左键点击左下方空地离墙，再右键点击中央棋堆，即可测试移动后朝向棋堆。墙边原地转向可能触发 `wall limit`。
- X 取消，WASD 或 Q/E 手动接管。空格暂停保留目标，复位、重开和终场清除目标。停车需要减速距离。
- `moving` 表示平移，`turning` 表示调头或等待停稳。位置误差小于 2 mm、航向误差小于 0.5° 且低速持续 0.1 s 后显示 `arrived`。超时显示 `timeout`。这是理想位姿下的仿真判据。
- 指定目标朝向时，优先沿安全路段连续调整航向。未指定朝向时保持锁头。行驶中改点先制动，停稳后从实际位置计算新路线。

在上方示例创建 Match 后可以直接调用以下接口。角度相对场地 +X，逆时针为正。

```python
import math

if game.go_to(-0.85, -0.55, yaw=math.pi/2):
    while game.motion.target is not None and not game.paused:
        game.step()
print(game.motion.status)
# game.go_to(x, y) 保持朝向，game.turn_to(yaw) 在当前位置转向
```

## 控制时基与回归测试

`Match.step()` 每次推进 2 ms，物理与裁判均为 500 Hz。默认每 10 步更新一次速度目标（50 Hz），其余时间保持上一条指令。手动输入需持续传入。X 或 `game.stop()` 清空目标与保持值，暂停和终场也立即清零，物理速度仍需时间衰减。空格恢复时保留未完成目标，P 复位会撤销目标。底层 `arena.step()` 只做物理积分，不模拟指令周期。

在 sim 下运行以下命令：

```sh
./uv run --locked python -m unittest
./uv run --locked python benchmark.py --seed 42
```

基准按红白两侧分别执行离墙、转向、平移，输出 CSV。seconds 是各段仿真耗时，mm 和 deg 是宣布到位时的误差。500 Hz 为原控制频率对照，50 Hz 为默认配置。基准启用模拟锁头与斜坡，未加入负载、串口延迟或里程计误差。

## DCar 车体级等效模型

0° 正装。原始请求为 `game.command`，经过主机斜坡后的实际发送值为 `game.drive.sent`，单位 m/s、m/s、rad/s。窗口的 cmd 行显示后者。按住 X 优先停止，松开运动键按正常斜坡减速。X 不是锁存式急停，松开 X 后仍按住方向键会重新发车。

- 主机每 20 ms 统一处理自动与手动请求。合速度上限 0.896 m/s，角速度上限 1.6 rad/s，轮速占用按 |vx| + |vy| + 0.1557 |wz| 限制在 0.896 m/s。线加速 / 制动 1.3 / 1.8 m/s²，角加速 / 制动 5 / 7 rad/s²。反向先减到零。按键和定点共用上限，45° 斜移最高约 0.634 m/s。定点按剩余距离和响应延迟提前制动。
- 非零角速度进入 TURN。角速度指令回零时捕获当前航向，HOLD 显示锁定角度。板端等效环每 2 ms 根据航向偏差用剩余轮速纠偏，车体动力学继续限制力和力矩。停机清除旧航向和斜坡状态，指令归零后仍有物理滑行。
- 参数在 [config.py](config.py)。该模型只模拟车体闭环响应，未实现四轮接地打滑、真实编码器与 IMU 融合、通信丢包或固件失联保护。真实板卡增益与制动距离仍需标定。

运行 `./uv run --locked python -m unittest -v test_dcar` 检查锁头扰动、反向、联合限速、松键与抢占。当前空载模型中，0.35 m/s 直行时施加 0.12 N·m 偏航力矩 0.2 s，红白双方航向峰值偏移均约 1.07°，撤载 0.8 s 后小于 0.001°。从 0.55 m/s 松键滑行约 110 mm，旁路斜坡归零滑行约 51 mm。从 0.896 m/s 松键约 266 mm，立即归零约 125 mm（控制周期边界触发）。以上只用于仿真回归。

## P8 可接触导航

交互窗口默认启用 P8。**F** 停车并切换 P8 / Strict 全避障，**R** 用同一种子重置。黄圈标记当前允许接触的棋，红圈标记估计已在己门内有效的己方棋（红色优先）。左上角显示当前模式、剩余许可数和路线初始估计代价。手动控制不受规划器限制。

脚本创建 Match 时默认保持全避障，便于复现实验。以下示例从混色双棋场景开始。

```python
import mujoco as mj
from arena import Match, model
from benchmark_contact import setup

m = model()
game = Match(m, mj.MjData(m), seed=0, contact=True)
goal = setup(game, "mixed")
game.go_to(*goal, targets={0})
print(game.motion.touches)
while game.motion.target is not None:
    game.step()
print(game.motion.status, game.motion.replans)
```

- **分类**。[contact.py](contact.py) 用感知快照中的 ID、颜色、价值、位置和高度估算门内、压线和场内状态。门内有效己棋的接触代价很高，仍是有限值。叠放上层不当作有效棋。金球模式忽略棋种分值。判分与实验结果由独立裁判核对。
- **选路**。比较严格绕行、只接触目标及终点占位棋、顺路接触己棋、允许普通散棋和门内高代价接触等有限候选。按平滑后轨迹及旋转包络估算首次接触，按整条路线的估计耗时、接触部位、推动方向、靠墙和密堆风险、收集收益比较。每枚棋只计一次。目标 ID 降低代价，不保证一定入铲。异色高分棋朝己门运动可获有限偏好，异色棋进己门不计己方分。
- **执行**。只放行候选轨迹扫到的计划接触棋。其余棋和墙仍参与局部预测及 P7 复核。接近单棋、双棋、三枚及以上时分别限速至 0.46、0.36、0.24 m/s，涉及已保护棋时进一步降速。带载收尾在远离原有有效棋时允许小幅阻力补偿。被推开且已远离的棋恢复避障。已有得分棋受扰、压墙、偏航或堵转触发制动重算。物理推拥可能连带移动未接触的棋，估算无法保证无失分。
- **边界**。目前只做指定终点的导航。许可按棋子 ID 管理，部位用于估价。没有逐棋预测接触后的完整物理轨迹，未实现自主选择敌棋、完整送棋策略或参数自动优化。

### P8 同盘对照

```bash
./uv run --locked python -m unittest -v test_contact
./uv run --locked python benchmark_contact.py --seeds 3
./uv run --locked python benchmark_contact.py --seeds 10 --cases scatter
```

[benchmark_contact.py](benchmark_contact.py) 每种布局用相同种子和目标分别运行 Strict、P8，覆盖红白镜像。每趟最多 20 s，常规以到达判定，金球可由先入有效棋提前结束。mean 仅统计成功趟。stops 为远离终点时从行驶降到近停的次数，stalls 为堵转触发次数。touched 统计实际与车接触的不同棋，carried 统计其中曾进入铲内且移动超过 5 cm 的棋，moved 统计最终位移超过 2 cm 的棋。lost 为原先有效而结束时失效的己棋分值，scored 为新增有效己棋枚数，inside 为己门内两色完整落地的棋子数。除均时外，计数按趟累加。

capacity 预排 23 枚，补推第 24 枚后以负纵向速度直退 1.5 s，观察剩余占位。部分固定场景的种子只改变棋种和远处布棋。到达率不能等同于完整比赛胜率。

## P10 指定收集、五种动作与整场自主运行

P10.1～P10.9 完成了从指定目标单趟收集到五种收集动作、单步自主选棋与 120 s 常规赛 / 60 s 金球加赛整场自主运行的闭环。

- **窗口交互**。按 `Tab` 开启或关闭整场自主运行（`AUTO`）；手动模式下按住 `Cmd`（Mac 优先）或 `Ctrl` + 左键逐枚切换选中目标，`Enter`（含小键盘回车）启动单趟收集（任务接受后自动清空待选列表，便于直接点选下一趟），`Backspace` 清空选择，`X` 急停取消并退出 `AUTO`，`空格` 暂停/恢复，`P` 互卡复位回发车区，`R` 同盘重置，`F` 切换 P8/Strict，`WASD / QE` 人工接管并退出 `AUTO`。黄点为选中目标，蓝点为受推棋，绿线为推运走廊，紫点为切入位，橙点为预计落点。
- **脚本接口**。调用 `game.collect(targets, mode="rear", pickup=False)`（`mode` 支持 `rear / oblique / strafe / wing / pickup`），整趟完成看 `trip.active` 与 `trip.phase`；整场自主运行可在创建 `Match(..., contact=True, auto=True)` 后直接循环 `game.step()` 直至 `game.ref.result` 非空。

```python
import mujoco as mj
from arena import Match, model
from benchmark_collection import scene

m = model()
game = Match(m, mj.MjData(m), seed=0, contact=True)
ids = scene(game, "rows")
assert game.collect(ids)
while game.trip.active and game.data.time < 45:
    game.step()
print(game.trip.phase, game.trip.reason, game.trip.delivered, game.trip.lost, game.trip.delta)
```

- **模块与约束**。
  - [scoop.py](scoop.py)（P10.1）：在车体系判定铲槽内棋并沿推面邻接扩展多排受推集合，忽略悬空/叠放上层（`z >= 0.016 m`），统计己方价值、受推深度与脱离棋子。
  - [delivery.py](delivery.py)（P10.2 / P10.6）：支持多模式走廊生成与预检——常规内通道优先、单棋净空边带次之，门内已有占位时自动启用小角度整铲正推压实（`compact=True`），并对门侧压线/侧边外缘棋提供沿 `±Y→0` 向内直推的 `sideline_lanes`；`strafe_lanes`、`oblique_lanes`、`wing_lanes` 分别生成横移、斜切与 100 mm 侧翼外侧横移直推走廊。
  - [collection.py](collection.py)（P10.3）：切入接近优先 Strict 严格避障，受阻再启用 `ApproachBoard` 尝试接触非目标散棋，接近期始终保护目标与门内占位。
  - [push.py](push.py)（P10.4 / P10.6）：实现锁头直推、侧翼横移直推（`wing_push_command`）、带棋顺路补兜小幅锁头横移（`pickup_lateral`）与纯直线退门（常规模式纯负纵移，侧翼模式纯反向横移，仅检查后方障碍直至铲翼完全出线 `front_depth <= 1.055 m`）。
  - [strategy.py](strategy.py)（P10.5 / P10.6）：状态机 `brake → approach → scoop → [align] → push → settle → retreat → verify`。推运段包含围墙余量、已得分己棋扰动与受推深度峰值保持检查及短时滑脱宽限；退路临时受阻纯停车等待，持续受阻超 1.0 s 报 `retreat blocked`；规划全程仅读观测，退出门线停稳 0.35 s 后由 `Match` 独立读取裁判 `valid_ids` 验收，金球首枚有效己棋入框即胜且不退门。
  - [decision.py](decision.py)（P10.7）：单步规则自主选棋与动作选择。常规赛按单位时间净收益排序，抑制低分敌棋阻塞己门，仅对顺路高分敌棋（车/将帅）给有限收益，并通过 `Motion` 探针验证前 12 名候选可达性；金球模式完全不读 `piece.value`，仅按首枚有效进球最短预计耗时排序。
  - [agent.py](agent.py)（P10.8）：整场自主循环控制器，管理失败目标冷却、门外贴障向场心短距脱困、门内严禁侧移转向的安全直退，以及暂停复位和人工接管响应。

### P10 回归测试与基准

```sh
./uv run --locked python -m unittest -v test_collection test_autonomy
./uv run --locked python -m unittest
./uv run --locked python benchmark_collection.py --seeds 3
./uv run --locked python benchmark_collection.py --cases dense --seeds 6
./uv run --locked python benchmark_modes.py --seeds 3
./uv run --locked python benchmark_match.py --seeds 6
```

- **单元测试**：[test_collection.py](test_collection.py)（16 项，含门内压实与门侧压线内推专项）+ [test_autonomy.py](test_autonomy.py)（4 项，含五种动作镜像、金球分值盲测、整场常规/金球自主运行及暂停复位/人工接管），全量回归共 **85 项** 全部通过。
- **单趟指定基准**：[benchmark_collection.py](benchmark_collection.py) 种子 0 红白 8 场景 `16/16`、`--seeds 3` 共 `48/48`、`--cases dense --seeds 6` 共 `12/12` 全部 `success`，零触墙、零非法退门、零被带出（`lost=[]`）。（修复记录：`dense 1 red/white` 侧边压线、`dense 2 red` 远排邻接瞬断误报 `lost cargo`、`dense 4 white` 翼前/翼外棋误报 `retreat blocked` 已逐项定位修复；10 种子非镜像 40 趟扩测由 `28/40` 升至 `37/40`。）
- **五种收集动作同盘对照**（[benchmark_modes.py](benchmark_modes.py) `--seeds 3`，每项 6 趟含红白镜像，零触墙、零被带出）：
  - 中央密堆 `dense`：`rear` `6/6`（15.49 s，均净增 +14.8）明显优于 `oblique`（0/6，密堆内带棋转向易卡死）；
  - 偏置散棋 `offset` / 双棋 `scatter`：`rear`、`strafe`、`oblique` 均 `6/6`（`strafe` 8.12 s / 11.80 s，`oblique` 9.38 s / 12.92 s 零滑脱）；
  - 门前近门 `doorfront`：`wing` `6/6` 仅 **4.09 s**，快于 `strafe`（5.83 s）与 `rear`（6.46 s）；
  - 沿途侧偏 `enroute`：`pickup` `6/6`（13.22 s，均净增 **+8.8**，入区 18 枚）对比 `rear`（12.09 s，均净增 +3.8，入区 6 枚），多花 1.13 s 得分翻倍以上。
- **整场自主评测**（[benchmark_match.py](benchmark_match.py) `--seeds 6`，双队镜像共 24 场）：
  - **120 s 常规赛（12 场）**：均分 **43.2 / 45**（中位数 **45.0**，9/12 场满分清盘，区间 `34～45`，`≥ 25 分` **12/12**），全程 **0 触墙、0 非法退门**（`seed 42 red` 5 趟收满 `45/45`）；
  - **60 s 金球加赛（12 场）**：首球夺胜 **12/12**，平均 **8.67 s**（最快 **6.99 s**，区间 `6.99～11.39 s`），**0 触墙**。

## 空车绕行与连续跟踪

默认红方开局时左键点击中央棋堆右上方的空地（例如 x=0.90、y=0.35 m）。绿线为平滑参考路径，橙线和橙点为局部预测轨迹及其末端，绿色箭头为终点朝向。红点标出挡住直线或目标位姿的一枚棋。右键指定终点朝向。按 X 取消。手动模式仍可推棋。

| 快捷键 | 切换图层 |
| --- | --- |
| C | 青色外包络及底盘、推面、两侧翼，检测到棋子接触或触及墙边余量时变红 |
| M | 红色框显示当前航向下底板中心相对于各棋子的保守禁止范围。精检允许穿过外框的空角和开放铲槽 |
| B | 黄色原始折线与候选点 |
| T | 蓝色近期实际轨迹 |
| H | 右上角最近 6 秒速度曲线，绿色为实际合速度，橙色为下发合速度 |

[geometry.py](geometry.py) 对平移段做连续检测。旋转按不超过 1° 采样，额外计入半步弦长。规划时默认棋子留 10 mm、围墙留 2 mm。棋子按平放圆盘处理，Strict 模式全部禁止接触。[planning.py](planning.py) 直达失败后使用固定航向可视图 A*，按分段运动时间估算代价。局部预测按当前棋位刷新，全局路线按事件重算，不预测棋子未来运动。手动推棋后若车体已进入安全余量，请先手动退出。

- `wall limit` 表示起点、终点或旋转扫掠区域接近围墙。
- `blocked pose` 表示上述位姿或旋转空间有棋子阻挡。
- `no route` 表示当前候选路线无解，可换目标位置或朝向再试。
- `braking` 表示改点后等待停稳，此时 go_to 返回 True 表示已接受请求，最终规划结果看 motion.status。

### 航向联合规划与动态重规划

- 红方从初始位置按住 **Shift + 左键** 点击右下方约 (1.36, −0.60) m，指定终点车头与当前朝向相反。青色短线末端的小圆点表示沿途车头指向，绿色线表示车心轨迹。若退回分段方案，橙色大圆点标记中途停车转向位置。单独右键原地转向仍需当前位置可转。
- P5 分段方案 `plan_pose` 比较起点转、终点转和途中转。途中候选来自离墙投影、沿线采样和棋堆外围。先检查两侧直达和完整旋转扫掠，均无可行方案时再选最多三个安全转向点做分段可视图搜索。按平移估时和衔接开销择优。每次规划最多一次主动转向，可能漏掉需要多次调头或其他转向位置的路线。
- [navigation.py](navigation.py) 每个控制周期比较棋位。相对上次检查累计移动超过 1 mm 或数量变化时，复核剩余轨迹、旋转空间和转向后路线。无关变化继续行驶。偏离路径超过 55 mm、锁头平移中偏航超过 3° 或连续转向中偏离参考航向超过 5°、持续有明显指令却约 0.5 s 无进展或局部候选全失效也会触发重规划。
- `replanning` 时旁路斜坡发零，保留最终目标，停稳后用最新位姿和棋位同步搜索。界面 Replans 显示本目标已重算次数及最近原因。无解结束任务，每个目标最多重算三次，再次触发显示 `replan limit`。障碍突然进入制动距离内仍有碰撞风险。未实现敌车预测避让。
- 运行 `./uv run --locked python -m unittest -v test_navigation` 可复现贴墙调头、途中插入棋子、目标被占和中断恢复等场景。

### P9 连续航向

- `game.go_to(x, y, yaw)` 自动尝试直达，再检查 P5 路线能否平滑衔接。[joint.py](joint.py) 按已走弧长插值最短角，使用两端斜率为零的三次曲线。先尝试覆盖大部分路径，再尝试延迟、提前或缩短转向区间。末尾预留最多 11 cm 恢复锁头。位移小于 18 cm、转角小于 1°、无法平滑通过或扫掠不安全时沿用 P5。
- 每个参考段按中间航向做平移扫掠，用车体最远点相对中间航向的最大位移扩张包络。局部预测同时估算平移与偏航响应，角速度采用弧长导数前馈和航向误差反馈，仍经过 DCar 联合限速和加减速斜坡。P7 复核剩余路线时使用沿途航向。端点允许小幅纠偏。
- `./uv run --locked python -m unittest -v test_joint` 覆盖镜像、跨 ±π、转动铲翼、短距离退回停稳转向和途中插入棋子。`./uv run --locked python benchmark_routes.py --joint --seeds 12` 从两侧发车，目标相对航向循环取 +90°、180°、−90°。joint 统计实测合速度与角速度绝对值同时超过 0.1 m/s 和 0.1 rad/s 的趟数。

### 轻量局部规划器

- 锁头直达和普通绕行最后约 8 cm 的收尾沿用定点控制。连续转向路线跟踪至最后约 8 mm。绕行时 [trajectory.py](trajectory.py) 在折线两侧截取长度，用二次 Bézier 曲线过渡。按最大弦偏差扩大扫掠检查，不安全则缩短截取距离重试。急回头或无法圆滑通过时分段停稳。曲率、方向轮速预算、前向加速和后向制动共同限制速度。
- [local_planner.py](local_planner.py) 每 20 ms 用实测位姿、速度、最近下发速度和完美感知重新评价候选。首步 20 ms，之后 10 步各 60 ms，总计约 0.62 s。用斜坡与一阶底盘响应预测，比较沿程进度、横向误差和指令变化。先比较三组速度与前瞻距离，都不可用时再尝试四组横向偏移。只下发第一步，非转向段保持车头锁定。
- 参考路线采用 10 mm 棋子余量，局部预测段保留 4 mm 余量，给跟踪偏差留出调整空间。全部候选失效时以 `blocked ahead` 为原因触发重规划。实车停车仍有惯性，预测不构成无碰撞保证。P8 模式会按计划接触许可过滤局部障碍。
- 运行 `./uv run --locked python benchmark_routes.py --seeds 50`。红白从发车区分别驶向 (0.9, 0.35) 及中心对称点，逐物理步检查车身接触，统计 |x| < 0.60 m 内最低速度。开发机 100 次全部绕行到达，零车身接触，最大到点误差 0.256 mm，中央最低速度 0.460 m/s，平均 5.051 s。仅代表上述中央布棋、空车、理想位姿和本机条件。
