# 第 13 阶段｜M20 新版导航复现指南

[项目首页](../../README.md) · [第 13 阶段](../README.md) · [旧版导航记录](../results/2026-12-30/README.md) · [Go2 步态](../go2_motion/README.md)

固定 [wangfanxin/general_m20_nav](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/README.md) 的 `main` 提交 `40daf6d90f5e4f07dc82155fbe225b6ab4b0de09`。2027-01-02已执行限定条件的离线PCT复现；完整Humble导航和BIEVR定位尚未完成，见[本次结果](../results/general-m20-2027-01-02/README.md)。

## 1. 研究目标与范围

沿着“估计机身状态 → 选择路线 → 跟踪避障 → 读取底盘反馈”复现现有实现。保持上游算法、参数和验收条件。旧版 M20 导航、Go2 步态和本版分别记录。

## 2. 方法与设计

| 学习入口 | 输入与输出 | 复现时看什么 |
| --- | --- | --- |
| [BIEVR 定位](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/slam/localize.cpp#L211-L223) | 激光雷达与 IMU → `/lio/odom` | 记录时间戳、位置、四元数、线速度和角速度。检查 world 与 base_link 的关系。代码旋转了线速度，角速度直接赋值，使用前分别核对坐标系 |
| [PCT 全局规划](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/pct/m20_pct.py) | 地图与起终点 → 可通行路线 | 看[搜索](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/pct/search/worker.cpp)如何判断支撑和净空，再看[优化](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/pct/preprocess/pct_global.py)如何调整拐弯路径 |
| [SCAN 局部避障](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/scan_planner/plan_manage/src/scan_replan_fsm.cpp) | 参考路线、定位和实时点云 → B 样条 → [速度指令](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/scan_planner/plan_manage/src/closed_loop_controller.cpp) | 同一时间轴上对比参考路线、实际轨迹与停止位置 |
| [底盘桥接](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/m20/runtime/twist_to_nav_cmd_bridge.py) | `/cmd_vel` → 步态与底盘指令，另读 [运动反馈](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/m20/drdds/msg/MotionInfoValue.msg) | 对齐指令和反馈，观察 vel_x、vel_y、vel_yaw、height、gait 和 motion_state。步态编号无法确定单足接触力 |

## 3. 成果与验证

[2027-01-02本人运行结果](../results/general-m20-2027-01-02/README.md)：固定源码保持干净；67项通过、2项因缺原生优化器跳过。自带实测地图1F正反向路线均通过静态校验、长约4.94m，到2F因支撑不连续拒绝。当前GCC编译显式包含缺失的标准cassert头；原命令失败与兼容条件保留。完整Humble构建受本机环境阻塞，不能将离线规划称为实际导航到达。

| 对象或工况 | 当前状态 | 依据 |
| --- | --- | --- |
| 新版源代码 | 固定版本，独立子模块 | [源码](upstream) · [版本记录](source.json) |
| 离线规划、ROS 2 测试、传感器实测 | 离线PCT已运行；ROS闭环与传感器定位未执行 | [上游操作说明](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/doc/operation.md) |
| 到达判定 | 配置容差 0.12 m，巡检层另核对水平误差 0.25 m 和高差 0.35 m，再等待停稳 | [参数](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/m20/config/planner_m20.yaml#L8) · [巡检逻辑](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/m20/runtime/m20_patrol.py#L77-L103) |

旧版 8 m 平地测试曾提前报到达。新版仍有[替代位置停车后上报到达的分支](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/scan_planner/plan_manage/src/scan_replan_fsm.cpp#L729-L751)。复测时分别记下规划器状态、巡检状态、原目标坐标、实际停车点和最终误差。不能仅凭配置变化判定问题已解决。

## 4. 使用与复现

在另一系统先获取本仓库最新 main。以下命令从 HS-FYP- 根目录执行，只初始化新版。下载 ZIP 不会包含子模块源码。

```bash
git submodule update --init --checkout -- Stage13_M20_Navigation_Reproduction/general_m20_nav/upstream
cd Stage13_M20_Navigation_Reproduction/general_m20_nav/upstream
git rev-parse HEAD
git status --short
```

核对提交与页首一致，工作区干净。后续命令均从此上游目录运行。记录系统、架构、ROS 发行版和依赖版本。

**桌面路线规划。** 上游桌面入口使用 Windows 与 WSL 2 Ubuntu 22.04。按[双端部署的笔记本部分](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/doc/deployment.md)在 PowerShell 执行 `.\deploy\install.cmd`。打开本机控制台，在示例图 1F 从约 (1.0, −0.5) m 规划至 (5.0, −0.6) m，保存路线和高程。缺少连续支撑的楼梯段可能无法规划。

**原生 Linux 开发验证。** 上游列出 Ubuntu 22.04、ROS 2 Humble 和 [Dockerfile 依赖](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/deploy/docker/Dockerfile.m20_humble)。先核对新系统环境。之前的 RoboStack Jazzy 结果仅适用旧工程。准备好依赖后，在没有连接机器人的 PC 上按[上游开发验证](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/doc/deployment.md#开发验证)执行。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=115
BUILD_TESTING=ON bash deploy/gos/build.sh
source install/setup.bash
colcon test --base-paths m20 scan_planner --return-code-on-test-failure
colcon test-result --verbose
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q deploy/gos slam/test_record.py pct/preprocess/test_*.py
```

保留构建与测试的退出码、失败用例和必要日志。桌面路线预览、ROS 软件测试、真实定位和底盘反馈分别记录。

## 5. 局限与后续工作

[质点仿真](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/UI/server/sim_mode3_route.py)可观察跟踪，无法验证狗背振动或足地接触。实机定位要求匹配的地图和校验文件。后续研究降落板运动时，还要核对机身到板中心的安装变换、传感器时间同步和独立真值。上游依赖与各组件许可见[项目说明](https://github.com/wangfanxin/general_m20_nav/blob/40daf6d90f5e4f07dc82155fbe225b6ab4b0de09/README.md#来源和许可)。
