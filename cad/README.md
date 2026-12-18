# 机械模型与打印

[单车打印清单 · A4 PDF](../docs/08_整车3D打印清单.pdf) · [按清单打开 STL](../docs/08_整车3D打印清单.md) · [紧固件清单](../docs/09_紧固件清单.md)

[斜翼整车 STEP](assembly/step/P1B_full.step) · [直臂整车 STEP](assembly/step/P1C_full.step) · [轴测图](assembly/assembly.png) · [俯视图](assembly/top.png)

单位 mm，原点为 P2 底面中心，+X 向前、+Y 向左、+Z 向上。地面 Z=−10。整车 STEP 的红环表示扫描高度，未计入外廓。电控、雷达和轮组是装配占位件，不含实际线束、绑带、螺丝与 P5 相机。打印前核实接口插拔、紧固件和手指操作空间。

## 每车打印清单

| 模块 | 打印用 STL | 数量 |
|---|---|---|
| [P1 开放推板](p1_pusher/README.md) | [B 斜翼](p1_pusher/stl/P1B_wide_sweeper.stl) 或 [C 直臂](p1_pusher/stl/P1C_square_frame.stl) | 二选一 |
| [P2 底盘](p2_chassis/README.md) | [底板](p2_chassis/stl/P2_bottom_plate.stl)、[A 座](p2_chassis/stl/P2_motor_mount_A.stl)、[B 座](p2_chassis/stl/P2_motor_mount_B.stl) | 底板 1，A、B 各 2 |
| [P3 并排电控顶板](p3_top_plate/README.md) | [顶板](p3_top_plate/stl/P3_top_plate.stl) | 1 |
| [P4 独立雷达台](p4_lidar_mount/README.md) | [平台](p4_lidar_mount/stl/P4_lidar_mount.stl) | 1 |

P3 需要 6 根 M3×60 主柱，P4 需要 4 根 M3×25 短柱，对边均为 5.5。DCar 俯视顺时针旋转 90°，雷达中心位于 (80,0)。联调时检查 IMU 轴向与雷达外参。

## 重建与自检

从仓库根目录执行。已有 P1 和 P2 输出时，只需设置 Python 路径并运行最后一条。新环境使用 Python 3.12，安装 [依赖](p2_chassis/requirements.txt)。

```sh
PYTHON="$HOME/.venvs/oedc-cad/bin/python"
"$PYTHON" -B cad/vendor/build_wheel_coupler.py
"$PYTHON" -B cad/p2_chassis/build_p2_chassis.py
"$PYTHON" -B cad/p1_pusher/build_p1_pusher.py
"$PYTHON" -B cad/build_assembly.py
```

[总装脚本](build_assembly.py) 同步导出 P3、P4 和两种整车，调用 [器件几何模块](vendor/electronics.py) 读取原厂文件。每次重建校验网格、安装孔、干涉、插接空间、顶部维护空间和车体包络。静态 PNG 供浏览，修改几何后需重新渲染。

## 厂家模型来源

- [MG513P30 12 V GMR](vendor/MG513P30_12V_GMR.step) 来自随附资料中的 `【3D模型客户图】MG513P30（P20）-12V（GMR）.stp`，仅更改文件名。厂家模型的输出轴偏心为 7.3 mm，轴肩为 Ø12 × 5.5 mm。脚本检查端面孔和轴肩中心，并以四个电机实例验证装配干涉。二维尺寸图见[硬件台账](../docs/hardware_specs/README.md)。
  - SHA-256 `b6ee978d5c1a8f353d03ddae59e7cbac0214f14e3ff85b1d0596206bd88e6769`
- [Jetson Orin Nano DevKit (P3768)](vendor/Jetson_Orin_Nano_P3768_DevKit.step) 来自 NVIDIA 官方 `P3766-P3768SKU4-P3767ENVELOPE.stp`，仅更改文件名（1393 个实体，实测精确外廓 **103.000 × 90.877 × 34.766 mm**，Z 范围 `-4.900..+29.866`）。
  - SHA-256 `02dafef626d5ac6ee029d1ead431d6096c27c7c51fef6b49d5189e1765fb9d2f`
- [DCar V3 Pro](vendor/DCar_V3_Pro.step) 来自点浮官方 `2CDzongzhuang.stp`，仅更改文件名（810 个实体，外壳平面 **93.200 × 60.600 mm**，规格图厚 23 mm，STEP 实体厚 22.5 mm，含辅助几何的 86.5 mm 不作机身高度）。
  - SHA-256 `4399f0f6215db70d0fc97e9d5bb3d6173c3ff8dd8f55f37a0d6dac44dac2fa47`

## 含轮预览

[P1B 斜翼版](p1_pusher/step/P1B_on_P2_preview.step) · [P1C 方框版](p1_pusher/step/P1C_on_P2_preview.step) · [装配定位和复现](p1_pusher/README.md)

[左旋轮 L](vendor/mecanum_65mm_L.step)、[右旋轮 R](vendor/mecanum_65mm_R.step) 与 [6 mm 联轴器](vendor/coupler_6mm_hex.step) 由 [CadQuery 脚本](vendor/build_wheel_coupler.py) 生成，仅用于预览和干涉检查。
