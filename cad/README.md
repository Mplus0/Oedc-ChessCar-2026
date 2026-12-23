# V3 · 无雷达双层短轴底盘与深前铲

[打印清单](../docs/08_整车3D打印清单.md) · [紧固件](../docs/09_紧固件清单.md) · [轴测图](assembly/assembly.png) · [直装近景](assembly/rear.png) · [侧视图](assembly/side.png) · [中层布局](assembly/middle.png) · [俯视图](assembly/top.png) · [四棋横排](assembly/four.png) · [自检记录](assembly/checks.txt)

单位 mm，原点为 P2 底面中心。+X 向前、+Y 向左、+Z 向上。地面 Z=−10，离地高度为 Z+10。总装含电池托盘、两条魔术贴和两颗锁钉占位，未含外挂稳压模块、实际线束及其他另购五金。

| 模块 | 尺寸链 | 安装 |
|---|---|---|
| [L1 底盘](p2_chassis/README.md) | 172 × 172，Z=0…4 | 电机座 X=±55，轴心 X=±47.7。轴距 95.4，轮间净距 30.4 |
| [P2 快拆托盘](p2_chassis/README.md) | 50 × 136 × 10，底面 Z=0 | [拆除两颗锁钉](assembly/bottom.png)，向 +Y 平移 5.5 后[向下取出](assembly/release.png) |
| [L2 中板](p3_top_plate/README.md) | 172 × 178，Z=49…53 | 6 根 M3×45，DCar 0° 正装（丝印前方 +X、XT30 −X）、嵌入式开关和前置 P5 孔位 |
| [Jetson 直装](p3_top_plate/README.md) | 载板 100 × 79，底面 Z=88 | 四根 M2.5×35 铜柱直连 L2，与 DCar 同心 (−6, +16)，六口朝 +Y，GPIO40 朝 −X |
| [P5 精巧云台](p5_camera/README.md) | 30° 斜座 Z=138…163，零位镜筒前缘离地 172.83 | 两根 Ø8 × 85 铝柱，孔距 46，[装配近景](assembly/camera.png) |
| [P1 开放推板](p1_pusher/README.md) | 推面 X=90，底沿 Z=−6 | [P1E 四棋主版](assembly/step/P1E_full.step) 276 × 292 × 221.222，另有 [P1D 整车](assembly/step/P1D_full.step) 271 × 246.8 × 221.222 或 [三棋整车](assembly/step/P1C_deep_full.step) 276 × 246.8 × 221.222 |

比赛包络三向各 ≤300。内控长 ≤285、裸车高 127.866 ≤150，含相机舵机零位高 221.222 ≤240。双棋、三棋维持宽 ≤250，四棋版单独放宽至 292。四棋推板内宽 284、内深 100，装车后每侧比轮组多伸出 22.6。打印件估重见打印清单。

## 重建与自检

从仓库根目录依次运行。Python 3.12 [依赖](p2_chassis/requirements.txt) 中的 CadQuery 自带 VTK 渲染依赖。

```sh
PYTHON="$HOME/.venvs/oedc-cad/bin/python"
"$PYTHON" -B cad/vendor/build_wheel_coupler.py
"$PYTHON" -B cad/p2_chassis/build_p2_chassis.py
"$PYTHON" -B cad/p1_pusher/build_p1_pusher.py
"$PYTHON" -B cad/vendor/electronics.py
"$PYTHON" -B cad/build_assembly.py
"$PYTHON" -B cad/render.py
"$PYTHON" -B cad/pack_print.py
```

[总装脚本](build_assembly.py) 调用[器件模块](vendor/electronics.py) 读取原厂外廓和接口。电控使用轻量几何及整机包围盒，P5 原厂组件以整体检查与车体的干涉。安装螺头、螺母、插接和上方维护空间只参与检查。所有打印件 STEP 单实体回读体积误差 <0.001 mm³，STL 平放、单体、水密、无退化面、每边两面，体积相对偏差 <0.1%。装配 STEP 保留多实体。干涉判定按公共体积 <10⁻⁶ mm³，允许贴合。打印后仍须实测线束、紧固件和按压手感。

## 厂家模型来源

- [精巧云台摄像头](vendor/camera_gimbal_compact.step) 来自套件资料的 `精巧云台摄像头.STEP`，完整保留 45 个实体。[尺寸对照和行程限制](p5_camera/README.md) · [远场](assembly/far.png) · [近场](assembly/pitch.png) · [近场取景模拟](assembly/near.png)
  - SHA-256 `4dcd5d62558f3f9c046482fbacaf7f6eeab25f9bc6266d11a2fbbc7da955342f`

- [MG513P30 12 V GMR](vendor/MG513P30_12V_GMR.step) 来自随附资料中的 `【3D模型客户图】MG513P30（P20）-12V（GMR）.stp`，仅更改文件名。厂家模型的输出轴偏心为 7.3 mm，轴肩为 Ø12 × 5.5 mm。脚本检查端面孔和轴肩中心，并以四个电机实例验证装配干涉。二维尺寸图见[硬件台账](../docs/hardware_specs/README.md)。
  - SHA-256 `b6ee978d5c1a8f353d03ddae59e7cbac0214f14e3ff85b1d0596206bd88e6769`
- [Jetson Orin Nano DevKit (P3768)](vendor/Jetson_Orin_Nano_P3768_DevKit.step) 来自 NVIDIA 官方 `P3766-P3768SKU4-P3767ENVELOPE.stp`，仅更改文件名（1393 个实体，实测精确外廓 **103.000 × 90.877 × 34.766 mm**，Z 范围 `-4.900..+29.866`）。
  - SHA-256 `02dafef626d5ac6ee029d1ead431d6096c27c7c51fef6b49d5189e1765fb9d2f`
- [DCar PLUS V3](vendor/DCar_V3_Pro.step) 来自点浮官方 `2CDzongzhuang.stp`，仅更改文件名（810 个实体，外壳平面 **93.200 × 60.600 mm**，规格图厚 23 mm，STEP 实体厚 22.5 mm，含辅助几何的 86.5 mm 不作机身高度）。
  - SHA-256 `4399f0f6215db70d0fc97e9d5bb3d6173c3ff8dd8f55f37a0d6dac44dac2fa47`

## 含轮预览

[P1E 四棋主版](p1_pusher/step/P1E_on_P2_preview.step) · [P1D 双棋版](p1_pusher/step/P1D_on_P2_preview.step) · [P1C_deep 三棋版](p1_pusher/step/P1C_deep_on_P2_preview.step) · [装配定位和复现](p1_pusher/README.md)

[左旋轮 L](vendor/mecanum_65mm_L.step)、[右旋轮 R](vendor/mecanum_65mm_R.step) 与 [6 mm 联轴器](vendor/coupler_6mm_hex.step) 由 [CadQuery 脚本](vendor/build_wheel_coupler.py) 生成，仅用于预览和干涉检查。
