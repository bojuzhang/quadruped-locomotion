# ZSL-1 的 PyBullet 六地形实验

本目录用 PyBullet 3.2.7 和 ONNX Runtime 的 CPU 后端运行 `rough.onnx`。ZSL-1 的 URDF 与网格来自 `robot_lab`，策略来自 `zsl_deploy`，两者随项目子模块取得。策略的 SHA-256 为 `9a4809bfac47e86e8029555913e136a3e43336f9db308e251c867716c54963b4`。[机器人与策略加载](robot.py)

## 中心起点的整程往返

两次都从中央起点出发，巡航指令为 0.40 m/s。仓库保留两趟的结果和事件记录。按下文命令可生成 1280×720、25 fps 的 H.264 录像，跟拍画面标出地形、行进阶段和仿真时间。

| 路线 | 仿真用时 | 足端越界 | 文件 |
| --- | ---: | ---: | --- |
| 六地形直道往返 | 59.32 s | 0 | [试次](../../benchmarks/pybullet/straight/trials.csv) · [判分事件](../../benchmarks/pybullet/straight/events.csv) |
| 六地形混合弯道往返 | 70.94 s | 0 | [试次](../../benchmarks/pybullet/mixed/trials.csv) · [判分事件](../../benchmarks/pybullet/mixed/events.csv) |

两条赛道均宽 0.60 m。混合路线在 EVA 地垫后右转 90°，在海绵后沿圆弧左转 45°。直道从第一步发送行进指令。混合路线前 0.90 s 发送零速度指令，随后按路径点转向和纠偏。位置反馈只用于产生速度指令。

## 直道基线

单段覆盖两种方向、0.25/0.40/0.55 m/s 三档速度和三个起点。整程覆盖同样的三档速度和三个起点。一趟单段限时 16 s，整程限时 360 s，表中均以仿真时间判分。

| 单段 | 通过 / 18 | 其他结果 |
| --- | ---: | --- |
| 平地 | 18 | |
| EVA 地垫 | 18 | |
| 障碍块 | 17 | 1 次离场 |
| 海绵软垫 | 11 | 4 次超时，3 次离场 |
| 斜坡 | 18 | |
| 台阶 | 18 | |

单段共通过 **100/108**，其中 **98** 次全程无足端越界。整程 **9/9** 完成往返且零越界。单段两个方向都持续给定直行指令，整程遥控器会修正航向和横向偏移，因此零越界表现需要分别解读。[全部 117 条试次记录](../../benchmarks/pybullet/baseline/trials.csv) · [逐次事件](../../benchmarks/pybullet/baseline/events.csv)

## 复跑

先在仓库根目录按快速运行说明初始化子模块并激活 Python 3.10 环境，再进入本目录。录像另需系统的 FFmpeg 提供 `libx264`。[环境安装](../../README.md#快速运行)

```bash
cd simulation/pybullet
```

以下命令分别运行基线和录制两个中心起点试次。默认使用 DIRECT 模式和软件渲染器，有可用的 EGL 时可加 `--renderer egl`。

```bash
OPENBLAS_NUM_THREADS=1 python run.py batch --workers 5
python run.py trial --layout straight --video
python run.py trial --layout mixed --video
```

复查单个试次可指定地形、方向、速度和起点编号。以下海绵返程试次在 13.42 个仿真秒时离场（`left_course`），共发生 6 次足端越界。用 `section`、`layout`、`direction`、`speed_mps`、`pose` 和 `model` 六列，可从试次表找到事件表中的同一次实验。[试次表](../../benchmarks/pybullet/baseline/trials.csv) · [事件表](../../benchmarks/pybullet/baseline/events.csv)

```bash
python run.py trial --section sponge --direction back --speed 0.40 --pose 2
python -m unittest -v
```

## 对照口径

- 策略每 20 ms 读取 45 维观测，包括机体系角速度、投影重力、速度指令、关节状态和上一动作。12 个输出按关节缩放，加上默认站姿并限幅后得到目标角。物理步长为 5 ms，每步更新 PD 力矩。增益为 20 和 0.7，力矩限幅为 28 N·m。[控制实现](robot.py)
- 每个物理步读取足端接触，要求接触距离不大于零且支撑法线竖直分量至少为 0.7。以半径 3 cm 的足端球外缘判越界，收回后可再次计数。通过一段需要四足分别越过出口并踩在允许的表面。整程返回后要求连续 5 s 停稳。成功整程的加时成绩为仿真秒数加上每次越界 10 s。[判分与遥控规则](run.py)
- 材料采用 Bullet 参数。海绵为空载 5 cm 厚的连续高度场，固定边缘，按局部法向载荷计算竖向下陷与回弹；EVA 和泡沫块采用柔顺接触。中央施加 45 N 竖向测试载荷 0.5 s，碰撞表面从 50.0 mm 降到 39.7 mm，卸载 0.7 s 后恢复到 50.0 mm。海绵模型未复现 MuJoCo 膜内拉伸、边缘横向滑动，也尚未用实物压陷曲线标定。历史 1.20 m 宽直道另有不同的软垫模型，应按场景版本比较成绩。[几何与材料](course.py) · [几何和软垫检查](test_course.py)
