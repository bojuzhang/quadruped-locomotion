# MuJoCo 六地形回放

项目的 MuJoCo 回放在部署工具的基础上增加了六种地形、三种组合路线和可形变海绵。脚本读取两个 Git 子模块中的 ZSL-1 身体模型、ONNX 策略和控制参数，每 20 ms 计算一次关节目标，每 5 ms 推进一次物理仿真。[环境安装](../../README.md#快速运行) · [回放实现](policy_sim2sim.py)

## 选择场景

以下命令从仓库根目录执行。第一条在混合赛道上做无窗口回放，第二条打开查看器，可在软垫上观察脚掌加载和抬起时的变形。

```bash
python simulation/mujoco/policy_sim2sim.py --terrain combined --layout mixed \
    --model third_party/zsl_deploy/models/rough.onnx --headless 250 --command 0.4 0 0
python simulation/mujoco/policy_sim2sim.py --terrain sponge --model third_party/zsl_deploy/models/rough.onnx
python -m unittest discover -s simulation/mujoco -v
```

无窗口模式持续执行 `--command VX VY WZ` 给出的机身前进、横移（m/s）和偏航（rad/s）指令。交互模式需要图形桌面。在控制面板中，方向键控制平移，`z` 和 `x` 控制左右转，松键停止发送对应速度，空格清零，`r` 复位。

| 参数 | 可选场景 |
| --- | --- |
| `--terrain` | `grid` 为默认平地网格。六个单项是 `flat`、`eva`、`obstacles`、`sponge`、`ramp`、`stairs`。`combined` 将六段依序连接。 |
| `--layout` | `straight` 全程直行。`right-angle` 在 EVA 出口右转 90°。`mixed` 在此基础上于海绵出口沿圆弧左转 45°，是组合赛道的默认路线。 |
| `--lane-width` | 两侧黄带外缘之间的距离，单位为米，默认 0.60。 |

![三种组合赛道与六种单项地形的 MuJoCo 渲染](course_terrain_preview.png)

## 策略选择与预检

MuJoCo 默认加载 `smooth_ft.onnx`，PyBullet 基线使用 `rough.onnx`。中期的 10 cm 正向单阶试验固定前进指令为 0.50 m/s，在距阶沿 0.65、0.80、0.95 m 处分别起步。`rough` 三次均通过，`smooth_ft` 三次均未通过。平地调头时，`rough` 的转角误差较小（1.5° 对 9.3°），机身水平位移却较大（22.2 cm 对 10.5 cm）。[中期报告表 1、表 2](../../reports/midterm/report.pdf)

换模型时，可先从仓库根目录运行下列预检。它用一组零输入检查 ONNX 能否返回 12 个有限动作值。对接新策略时还须核对 45 维观测的排列，以及 12 个动作的顺序（右前、左前、右后、左后，每条腿依次为外展、髋、膝）。[观测与动作实现](policy_sim2sim.py)

```bash
python third_party/zsl_deploy/policy_deploy.py --dry-run --model third_party/zsl_deploy/models/rough.onnx
```

## 软垫与赛道几何

仿真中的海绵中心厚 5 cm，边缘固定。三角网格同时用于显示和接触计算，承重时局部下陷，卸载后回弹。37 N 球头压载试验中，中心最大局部下沉约 19 mm，入口处约 16 mm。图中纵剖面的虚线表示空载表面，实线表示当前帧的表面。这些参数仍待实物标定。[软垫模型](sponge_mat.py) · [接触测试](test_course_terrain.py)

![脚掌踏入软垫时的形变和同帧纵剖面](sponge_contact.gif)

斜坡沿坡面长 1.00 m，升高 0.30 m。去程从坡顶平台下阶，每级高 0.10 m。下阶后有 1.50 m 的调头区。旧版宽直道实验使用另一种软垫接触模型，其试次和判据另有记录。[赛道几何](course_terrain.py) · [历史基线](../../benchmarks/mujoco-wide/README.md)
