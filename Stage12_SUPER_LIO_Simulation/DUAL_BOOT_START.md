# 双系统 Ubuntu 接续入口

## 当前进度（2026-12-24）

Ubuntu 26.04.1 实体电脑上的原生独立 ROS 2 Jazzy 环境已完成部署、编译和无飞行联调，并已执行带RViz的SITL。当前进入部署修复、结果分析与模块学习阶段，无需在这台机器上从头安装。详见[最新结果](results/20261224/README.md)。

本机当前入口与迁移限制见[运行快照说明](local_runtime/README.md)。以下保留2026-12-22的新机器起始计划/通用部署路线；其中“未执行”“尚未完成”等表述仅为当时状态，不再代表本机当前进度。不要在已部署的本机上重复执行安装。

## 2026-12-22 历史起始资料

2026-12-22 用户决定切到双系统中的原生 Ubuntu，继续第十二阶段。Windows 虚拟机的部署暂停。目标 Ubuntu 的版本、已有软件、磁盘和权限尚待现场检查。

## 这次要完成的工作

1. 检查原生 Ubuntu 版本、CPU架构、内存、磁盘、网络和已有 ROS 环境。
2. 安装与该系统匹配的 ROS 2 和上游依赖。
3. 独立获取固定上游源码，保留第五至第七阶段已有代码。
4. 编译 Super-LIO、SUPER / ROG-Map、通信接口与 ArduPilot SITL。
5. 运行 verify、check 与静态检查，记录跳过项和错误。
6. 先运行一趟默认避障仿真，检查航点、着陆、接触、数据完整性与评分。
7. 沿实际运行链路学习各模块，再改一个航点或速度参数作一次对照。

首轮以部署和单趟复现为目标。批量性能实验和移动平台降落算法集成留待首轮结果之后安排。

## 已完成和未完成

已完成仓库阅读、模块学习资料、固定版本与操作说明。已编写一个面向 Ubuntu 22.04 的 setup_vm.sh，但没有在 Ubuntu 执行验证。Windows侧 shell 检查也未成功执行。

尚未完成本人环境安装、编译、接口验收和仿真运行。上游成功与失败记录都属于上游实验。不能把虚拟机的 Ubuntu 版本、ROS 或8GB内存配置当成原生系统现状。

## 进入 Linux 后获取资料

若已有本人的仓库，先在该目录执行 git status，保留本地修改，再执行 git pull --ff-only。仓库不存在时，在选定目录执行下面命令。

```bash
git clone https://github.com/haosheng101100-crypto/HS-FYP-.git
cd HS-FYP-/Stage12_SUPER_LIO_Simulation
```

## 检查系统并选择 ROS 版本

```bash
cat /etc/os-release
uname -m
free -h
df -h "$HOME"
ls /opt/ros
```

| 实际Ubuntu版本 | 本阶段ROS路线 |
| --- | --- |
| 22.04 | ROS 2 Humble |
| 24.04 | ROS 2 Jazzy |
| 其他版本或架构 | 先核对上游支持与现有环境，再决定安装方案 |

已有 setup_vm.sh 仅支持22.04 amd64，它在其他系统会退出。不要在24.04盲目运行，也不要为了运行该脚本重装系统。已有ROS环境先核对，避免混用ROS 1或不同ROS 2版本。

## 部署与编译

使用[部署说明](DEPLOYMENT.md)与[固定上游README](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/README.md)补齐与实际系统匹配的依赖，再独立克隆上游。源码目标目录已有内容时先检查，保留未提交修改。

固定源码提交为 `16d40cb63d73c996e641eca7b4d34a5b08f79c8b`。在上游根目录，选择与实际系统对应的一条source命令，然后执行构建。

```bash
# Ubuntu 22.04
source /opt/ros/humble/setup.bash
# Ubuntu 24.04 则使用 source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .build/venv
source .build/venv/bin/activate
export PYTHONNOUSERSITE=1
export JOBS=2 CMAKE_BUILD_PARALLEL_LEVEL=2
make deploy MODE=sim
make verify MODE=sim
make check
bash scripts/check_static.sh
```

并行数2沿用前期保守设置，进入原生系统后可依据可用内存调整。首次检查通过后，在同一个环境运行一趟仿真，TAG每次更换。

```bash
make fly MODE=sim TAG=stage12-native-first
```

查看本趟 .runs/missionA-<tag>-NN-AA/ 下的 score.json、manifest.json、figures/index.html。默认4m/s属于规划上限。运行失败应记录具体原因并修复，不能仅凭窗口出现或航点完成宣称验收通过。记录要求见 [results/README.md](results/README.md)。

## 给 Linux 上协作者的接续内容

用户已授权完成第十二阶段部署准备，并决定在双系统原生Ubuntu运行。请先读取本文件、HANDOFF.md、DEPLOYMENT.md与LEARNING.md，检查当前机器实际环境，然后继续安装、编译、检查和首趟SITL。解释保持简洁，边运行边讲模块输入输出。需要sudo密码等用户输入时明确说明。此前Windows会话的SSH及桌面工具错误仅为历史情况，进入新系统后重新检查实际权限，不沿用旧结论。

保留关键配置、必要日志、少量有价值图和复现信息。构建缓存和完整高频记录留在本地，不默认全部上传GitHub。
