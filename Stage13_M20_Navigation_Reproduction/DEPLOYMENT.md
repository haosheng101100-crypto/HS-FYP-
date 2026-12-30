# 第十三阶段部署与首轮复现

> 本文保留 2026-12-29 的原版部署计划。2026-12-30 的 RoboStack 精简版请使用 [PC 操作说明](pc/README.md)，实测见 [结果记录](results/2026-12-30/README.md)。

本文件是待执行步骤。2026-12-29 在 Windows 准备，未安装依赖、编译或运行 ROS。后续先确定系统，再执行对应步骤。

## 1. 获取本人仓库与完整固定源码

在目标 Linux 文件系统中选择独立目录，不覆盖已有工作区。已有本人仓库则直接进入并先检查本地改动。

```bash
git clone https://github.com/haosheng101100-crypto/HS-FYP-.git
cd HS-FYP-
git submodule update --init --checkout -- Stage13_M20_Navigation_Reproduction/upstream
python3 Stage13_M20_Navigation_Reproduction/check_source.py
cd Stage13_M20_Navigation_Reproduction
export STAGE13_DIR="$PWD"
export M20_WS="$STAGE13_DIR/upstream/ros2_m20pro_deploy"
```

上述子模块提供完整固定源码。不要用 `git submodule update --remote` 或在子模块中 `git pull`，否则会改变基线。ZIP 下载不会包含子模块内容，优先使用 Git。

## 2. 先核查实际环境

```bash
cat /etc/os-release
uname -m
nproc
free -h
df -h .
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-not-sourced}"
ls /opt/ros
git --version
python3 --version
```

上游主要声明 Ubuntu 22.04 + ROS 2 Humble；部分历史测试使用 Ubuntu / WSL x86-64 + Jazzy。这些不是可互换的验收结果。目标系统未决定，本文件不指定已经安装某套 ROS。

Ubuntu 22.04 / Humble 可从 [ROS 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 准备匹配环境。若选择 Ubuntu 24.04 / Jazzy，先核对 [Jazzy 官方说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 和上游兼容性，再记录实际采用的版本。不得把 Humble 包装到另一 Ubuntu 版本上。已有 ROS 的终端不要同时 source 多个发行版。

以下命令中的 `humble` 必须与已决定的环境匹配：

```bash
source /opt/ros/humble/setup.bash
cd "$M20_WS"
bash scripts/m20_pc.sh setup --check
```

检查清单不是安装成功证明。ROS 已正确安装后，可参考固定上游 `scripts/setup_env.sh` 补齐依赖：

```bash
bash scripts/m20_pc.sh setup --sim
```

该命令会安装依赖，属于未来目标系统上的部署步骤，本次未执行。系统安装源与依赖随时间变化，部署当天复核官方说明，不承诺依赖位级复现。

## 3. 独立 ROS 域、构建与测试

只在无机器人连接的 PC 上执行。183 为建议值，先确认未被本机其他任务使用；这不是网络安全隔离，不能代替与实机断开。

```bash
export ROS_DOMAIN_ID=183
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$M20_WS"
bash scripts/m20_pc.sh build sim
source install/setup.bash
bash scripts/m20_pc.sh test --colcon
```

首轮做完整 sim 构建，不用 `fast`。保留非零退出码和真实测试汇总。当前版本与旧测试记录有差异，存在旧测试不适配新实现的可能；没有通过前，不宣称环境或算法已复现。

## 4. 首个平地闭环：先用上游合成夹具

在同一已 source 的终端中：

```bash
mkdir -p "$STAGE13_DIR/results/local/fixtures"
TESTDIR="$M20_WS/src/planner/plan_manage/test"
python3 "$TESTDIR/benchmark_m20_routes.py" --fixtures "$STAGE13_DIR/results/local/fixtures"
bash scripts/m20_pc.sh sim-route --with-bridge \
  --pcd "$STAGE13_DIR/results/local/fixtures/hall.pcd" \
  --route "$STAGE13_DIR/results/local/fixtures/hall.yaml"
```

这一步使用实际 C++ 规划、控制及空跑桥，底盘状态由简化模型产生。它不能替代真实激光惯导定位验收或足式动力学仿真。测试工具可能覆盖启动参数；记录实际启动命令、参数和输出，不把它写成全部真机 YAML 的验证。

成功需同时核对过程日志、任务停止原因、原目标误差和速度；不能仅以程序退出 0 或字符串 REACHED 判断。

## 5. 扩展复现与显示

首轮结果明确后，可继续固定上游已有的单弯与障碍用例，不调整阈值：

```bash
python3 "$TESTDIR/sim_m20_passage.py" corner 1.0 --check
python3 "$TESTDIR/sim_m20_blocked.py" wall
python3 "$TESTDIR/sim_m20_blocked.py" outage
```

地图、测试模式和输出以固定脚本帮助及日志为准。若需要 GUI，另终端 source 同一 ROS 与 install 后运行：

```bash
ros2 launch scan_planner rviz.launch.py
```

网页离线预览、3D 开环演示和 Mode 3 闭环应分别记录。原厂 v0 在 NOS 上运行，不属于本次 PC 复现入口。

## 6. 结果落盘与源码复核

参照 [results/README.md](results/README.md) 保存必要结果。测试和构建完成后再执行：

```bash
python3 "$STAGE13_DIR/check_source.py"
```

依赖、build/install/log、合成夹具与大规模轨迹留在本机，不整体上传。需要定位失败时保存最小日志；人工删除或修改源码、阈值、地图后不再算固定基线复现。
