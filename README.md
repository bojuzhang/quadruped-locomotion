# ZSL-1 四足机器人六地形往返

ZSL-1 从平地出发，依次通过 EVA 地垫、障碍块、海绵软垫、斜坡和台阶，在远端调头并返回起点停稳。项目用 MuJoCo 检查策略与地形的交互，用 PyBullet 批量测量各段通过率、足端越界次数和往返用时。

在 0.60 m 宽的 PyBullet 直道上，`rough.onnx` 通过了 108 次单段试验中的 100 次，9 次整程往返均完成且无越界。单段失败集中在海绵和障碍块。赛道尺寸、弯角和材料参数均为仿真设置。逐次数据和复跑方法见 [PyBullet 实验说明](simulation/pybullet/README.md)。

## 快速运行

在仓库根目录执行以下命令。子模块提供 ZSL-1 的 URDF、网格、部署脚本和 ONNX 策略。两个仿真器都可在 CPU 上无窗口运行。

```bash
git submodule update --init --recursive
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r simulation/mujoco/requirements.txt -r simulation/pybullet/requirements.txt

# 在 MuJoCo 中回放 100 个策略步
python simulation/mujoco/policy_sim2sim.py --terrain combined --layout mixed \
    --model third_party/zsl_deploy/models/rough.onnx --headless 100 --command 0.4 0 0

# 在 PyBullet 中运行一次混合弯道往返，终端显示用时、越界次数和结果
python simulation/pybullet/run.py trial --layout mixed
```

## 仓库导航

| 路径 | 内容 |
| --- | --- |
| [simulation/mujoco/](simulation/mujoco/README.md) | 单项地形、组合赛道、可形变软垫和交互回放 |
| [simulation/pybullet/](simulation/pybullet/README.md) | 单段与整程实验、自动判分和录像 |
| [benchmarks/pybullet/](benchmarks/pybullet/) | 直道基线，以及直道和混合弯道各一次中心起点的记录 |
| [benchmarks/mujoco-wide/](benchmarks/mujoco-wide/README.md) | 早期 1.20 m 直道上的双策略对照与跌倒复核 |
| [reports/midterm/](reports/midterm/report.pdf) | 2026 年 11 月中期报告，记录当时的单阶、调头实验和真机试走 |
| [third_party/robot_lab](third_party/robot_lab) · [third_party/zsl_deploy](third_party/zsl_deploy) | 固定版本的训练框架、机器人资产、策略及部署工具 |

中期报告保留当时的实验条件与计划。修改报告后，可在 `reports/midterm/` 下连续运行两次 `xelatex report.tex` 生成 PDF。[LaTeX 源文件](reports/midterm/report.tex)

本地研究笔记和课程资料放在 `local/`。仿真生成的视频和 CSV 默认写入 `simulation/pybullet/results/`。这两个目录由 Git 忽略，供复核的基准 CSV 单独保存在 `benchmarks/`。
