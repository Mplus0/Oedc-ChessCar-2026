# OEDC 2026 · 光电象棋车

[单车打印清单 · A4 PDF](docs/08_整车3D打印清单.pdf) · [按清单打开 STL](docs/08_整车3D打印清单.md) · [紧固件清单](docs/09_紧固件清单.md)

[机械设计与打印](cad/README.md) · [系统方案](docs/README.md) · [硬件图纸](docs/hardware_specs/README.md)

当前整车采用并排电控板和独立雷达台。DCar 在左，Jetson 在右，雷达居前，急停在左后方，车尾中线预留 P5 相机支架四孔。两套装配共用底盘、电控板和雷达台，只更换推板。当前未安装相机。

| 整车 STEP | 含轮包络，长 × 宽 × 高（mm） |
|---|---|
| [P1B 斜翼推板](cad/assembly/step/P1B_full.step) | 273.245 × 246.800 × 141.900 |
| [P1C 直臂推板](cad/assembly/step/P1C_full.step) | 282.000 × 246.800 × 141.900 |

![P1B 整车轴测图](cad/assembly/assembly.png)

[查看俯视图](cad/assembly/top.png) · [装配与检查](cad/p3_top_plate/README.md) · [重新生成模型](cad/build_assembly.py)
