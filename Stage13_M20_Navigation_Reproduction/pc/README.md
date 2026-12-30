# 第 13 阶段｜PC 仿真与回放

[项目首页](../../README.md) · [第 13 阶段](../README.md) · [测试记录](../results/2026-12-30/README.md)

## 1. 研究目标与范围

在未连接机器人的 Linux PC 上复查 M20 导航。仅使用自定义 SCAN Mode 3 和空跑桥。所有命令从第 13 阶段目录执行。

## 2. 方法与设计

- [prepare.sh](prepare.sh) 检查固定子模块，按 [文件清单](files.json) 核对 Git 对象，复制至本地工作区，生成合成地图并构建消息包。
- [lidar-build.sh](lidar-build.sh) 在独立副本中去除深度图像和 cv_bridge 依赖。调用深度相机分支会抛出错误。该脚本只适用于本阶段固定提交。
- [pc-build.sh](pc-build.sh) 用 CMake 编译规划器和控制器。[local.xml](local.xml) 配置 Fast DDS 本机共享内存。不要连接实机。
- [hall.py](hall.py) 通过上游观测回调采样位姿，单独记录最终位置、速度与原目标误差。[checks.py](checks.py) 调用上游走廊和阻挡测试，保留判据并写出每次退出码。
- [viewer.py](viewer.py) 和 [replay_checks.py](replay_checks.py) 显示采样结果。图中机身是轮廓示意，回放帧之间使用插值。

## 3. 成果与验证

| 对象 | 状态 | 依据 |
| --- | --- | --- |
| PC 精简版闭环 | 已运行，未通过全部验收 | [实测数据](../results/2026-12-30/M20-Checks.csv) |
| 回放 | 已离屏检查播放、暂停、进度跳转和重播 | [四场景视频](../results/2026-12-30/M20-Navigation-Checks.mp4) |
| 跨系统重建 | 已检查入口和归档回放，未在全新系统从零验证 | [版本与环境](../source.json) |

## 4. 使用与复现

### 仅查看记录

在有图形桌面、Python 3.10+ 和 PySide6 的环境运行。无需机器人、ROS 或上游子模块。

```bash
bash pc/run.sh --results
bash pc/run.sh --replay
```

空格暂停或继续，点击进度条跳转，F11 切换全屏。优先显示本地记录。缺少完整的四场景记录时，四场景窗口使用随仓库提供的 2026-12-30 归档。断流显示所选记录中余量最小的一次。

### 从固定版本准备仿真

需要已安装的 RoboStack Jazzy x86-64 环境，含 ROS 2、colcon、ament、Fast DDS、CMake、GCC/G++、PCL、Eigen、Boost、NumPy、PyYAML、Matplotlib、Pillow、PySide6 和上游所需的消息与接口包。视频导出另需 FFmpeg。环境实际版本见[测试记录](../results/2026-12-30/README.md)。先激活对应 Conda 环境，再执行以下命令。

```bash
git submodule update --init --checkout -- upstream
export M20_ROS_PREFIX="$CONDA_PREFIX"
bash pc/prepare.sh
bash pc/run.sh --check
bash pc/run.sh --view
```

`--view` 启动实时平地仿真。无桌面时执行 `bash pc/run.sh`。回放与窗口本身能打开不代表导航通过，验收看结果文件和测试退出码。

### 专项测试

```bash
bash pc/run.sh --cases
bash pc/run.sh --cases outage
bash pc/run.sh --cases outage
bash pc/run.sh --results
"$M20_ROS_PREFIX/bin/python" pc/export_checks.py pc/state/checks.csv
```

第一条依次运行 corner、wall、outage、pole。任一失败时该批命令返回非零，后续两条断流复测需分别执行。结果保存在 `pc/state/`。同一工作区一次只运行一组测试。上传新结果时仅选取有价值的记录。

## 5. 局限与后续工作

完整构建的排查脚本 [full-build-test.sh](full-build-test.sh) 和 [deps.py](deps.py) 保留作参考。前者会尝试联网并调用本机 micromamba，假设 ROS 环境同级存在 tools/micromamba，尚未端到端验证。对应的原版步骤见 [DEPLOYMENT.md](../DEPLOYMENT.md)。本次上传保留源码引用，未分发编译环境、上游地图、构建缓存或实机配置。
