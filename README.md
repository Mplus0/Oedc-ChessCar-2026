# OEDC 2026 · 光电象棋车 V3

[机械设计与重建](cad/README.md) · [打印清单](docs/08_整车3D打印清单.md) · [紧固件](docs/09_紧固件清单.md) · [系统方案](docs/README.md) · [MuJoCo 手动仿真](sim/README.md) · [硬件图纸](docs/hardware_specs/README.md)

V3 采用双层短轴底盘。L1 采用[底部快拆电池托盘](cad/p2_chassis/README.md)，横置电池、四电机和麦轮。L2 上的 DCar 和 Jetson 载板中心同为 (−6, 0) mm，位于纵向中轴线。Jetson 通过四根 M2.5×35 铜柱直装，40 针排针留空。JD03-A1 开关下体嵌入右侧前后电机之间。前缘中线通过 [P5 双柱前倾座](cad/p5_camera/README.md) 安装精巧双轴云台和 USB 相机。[查看云台近景](cad/assembly/camera.png)。

V3 不安装微雪 OLED 扩展板。旧版交互方案中的按键、摇杆和状态显示不随车安装。

以下尺寸含前倾 30°、舵机零位的云台，不含外挂稳压模块及实际线束。不装 P5 时车高 127.866 mm。两块板几何对中，整车重心和轮荷需在外挂装好后实测。

| 整车 STEP | 开放推板内深（mm） | 含轮长 × 宽 × 高（mm） | 打印件估重 |
|---|---:|---|---:|
| [P1E 四棋直框 · 主选](cad/assembly/step/P1E_full.step) | 100 | 276 × 292 × 221.222 | 213.8 g |
| [P1D 双棋导入](cad/assembly/step/P1D_full.step) | 95 | 271 × 246.8 × 221.222 | 207.6 g |
| [P1C_deep 三棋直框](cad/assembly/step/P1C_deep_full.step) | 100 | 276 × 246.8 × 221.222 | 211.5 g |

轴距 95.4 mm，轮间净距 30.4 mm。三款均为被动开放推板，底沿离地 4 mm。[四棋横排预览](cad/assembly/four.png)中四枚 Ø67 棋子共占 268 mm，槽内总余量 16 mm。四棋版放宽原 250 mm 内控宽度，距 300 mm 上限余 8 mm。

**停止装置说明**：右侧中板嵌装的 `JD03-A1` 船型开关直接切断 DCar PLUS V3 动力支路作为[停止装置](docs/01_合规总检与规则红线.md)，Jetson 通过插拔电源线控制开关机；装车后需实测单手断电便捷性与滑行距离。

![V3 四棋整车轴测图](cad/assembly/assembly.png)

[底盘仰视](cad/assembly/bottom.png) · [换电示意](cad/assembly/release.png) · [远场姿态](cad/assembly/far.png) · [近场姿态](cad/assembly/pitch.png) · [模拟取景](cad/assembly/near.png) · [铜柱直装近景](cad/assembly/rear.png) · [电机间开关侧视图](cad/assembly/side.png) · [中层布局](cad/assembly/middle.png) · [俯视图](cad/assembly/top.png) · [双层装配](cad/p3_top_plate/README.md) · [贴壁棋子和导入口尺寸](cad/p1_pusher/README.md)
