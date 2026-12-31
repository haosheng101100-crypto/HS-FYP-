# 第 13 阶段｜Go2 四足步态生成与平面运动学仿真

[项目首页](../../README.md) · [第 13 阶段](../README.md) · [导航仿真](../pc/README.md)

用两个原始 C++ 节点观察机身如何移动、四条腿如何交替摆动。2026-12-30 在 Linux ROS 2 Jazzy 上完成两轮原始 C++ 节点联跑；[结果、视频与复核说明](../results/go2-2026-12-30/README.md)已保存。

## 1. 研究目标与范围

先读 [机身运动学](src/go2_kinematic_sim.cpp)，再读 [步态生成](src/go2_gait_publisher.cpp)。速度指令先产生机身里程计，步态节点再根据里程计生成 12 个虚拟关节状态。关节状态没有反馈给机身模型，所以把步频调高也不会让机身走得更快。

## 2. 方法与设计

| 观察点 | 代码位置 | 动手核对 |
| --- | --- | --- |
| 前进与转弯 | 运动学的 cmdCallback、simCallback | 机体系速度经偏航角旋转到世界系，再按实际时间差积分。默认 100 Hz，指令过期 0.3 s 后积分速度归零 |
| 摆腿幅度 | 步态的 odomCallback、timerCallback | 水平速率从 0.05 到 1.0 m/s 时，幅度系数从 0 增至 1。默认步频 2.2 Hz，发布频率 60 Hz |
| 对角小跑 | 步态的 fillLeg | 左前 FL 与右后 RR 同相，右前 FR 与左后 RL 同相，两组相差半周期。每条腿依次输出髋、大腿、小腿角度 |

机身朝向为 ψ 时，世界系速度为 `dx/dt = vx cos ψ − vy sin ψ` 和 `dy/dt = vx sin ψ + vy cos ψ`。偏航角按 `dψ/dt = wz` 更新，高度固定。观察直行后的弧线，再看侧移方向如何随朝向变化。

大腿摆角为 `0.32 × 幅度系数 × cos(相位)`。前腿基准为 0.82 rad，后腿为 0.95 rad。以 0.5 m/s 直行为例，摆幅约 0.152 rad，周期约 0.455 s。纯转向时水平速率为零，默认会显示站姿，即使偏航角还在变化。源码没有计算哪只脚真实承重。

## 3. 成果与验证

| 对象或工况 | 结果 | 依据 |
| --- | --- | --- |
| 两个 C++ 文件、许可与署名 | Git 文件哈希与固定版本相同 | [上游工作区](https://github.com/wangfanxin/M20_webUI_navi/tree/1a12d2e32c05a6d5d05e3772fe22eefa5dd8f031/ros2_m20pro_deploy) · [LICENSE](LICENSE) · [NOTICE](NOTICE) |
| [演示脚本](run.py) 的数据检查 | Windows 合成直行样本通过，注入 0.12 rad 对角偏差后被拒绝 | report 函数的独立检查，未运行 ROS 节点 |
| Linux 编译、联跑、绘图 | 两轮均通过原脚本检查；两轮各六动作共 12 项补充方程检查通过 | [实际采样、结果包与复核](../results/go2-2026-12-30/README.md) |

## 4. 使用与复现

已有结果可从[下载页](../results/go2-2026-12-30/README.md)获取 ZIP 和视频。解压后执行 `python3 go2_verify.py` 重算，或在有 PySide6 的环境执行 `python3 go2_view.py` 回放，不需要 ROS。回放与汇总均按 CSV 首帧里程计时间排序，解压后的文件时间不会改变轮次。两种时间戳回归测试可用 `python3 test_go2_replay_selection.py` 运行。

在 Linux 上更新本人仓库，激活含 ROS 2 Jazzy 的环境。可沿用第 13 阶段的 RoboStack 环境。需要 Python 3、CMake、C++17 编译器、ament_cmake、rclcpp、rclpy、geometry_msgs、nav_msgs、sensor_msgs、tf2、tf2_ros、tf2_geometry_msgs。Matplotlib 用于可选绘图。无需初始化上游子模块。

在仓库根目录运行以下命令。使用独立 PC 仿真环境。

```bash
python3 Stage13_M20_Navigation_Reproduction/go2_motion/run.py
```

[构建文件](CMakeLists.txt) 仅编译这两个程序。脚本在独立 ROS 命名空间中依次演示站立、直走、弧线、侧移、原地转向、停止，共约 12 s。采用 C++ 节点默认值，不加载导航 YAML。运行目录由终端 Output 行给出，每次新建。

- motion.csv 保存各次采样的时间、动作、机身位置与偏航、两路消息时间戳、12 个原始关节角。每次记录两个话题各自最新值，未做严格时间同步。
- motion.png 可选，左图为模拟机身轨迹，右图为直行时扣除各自基准角的大腿摆角。四条曲线应重合成两组。
- 直行 3 s 的理论位移约 1.5 m。演示检查位移在 1.25 到 1.75 m 之间、对角摆角差小于 0.00001 rad，并检查有摆动及两组有差异。这些是学习示例的检查条件，与导航验收分开。

## 5. 局限与后续工作

本例能观察平面运动和虚拟关节状态，不能验证足地接触、动态平衡、狗背起伏或 M20 实机控制。本次已保存环境、精简运行记录和曲线。原地转向时机身偏航约 0.99 rad，虚拟关节保持站姿，因为原步态节点只按水平速度决定幅度。
