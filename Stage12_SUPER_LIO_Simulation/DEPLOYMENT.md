# 另一系统上的部署与运行

## 当前进度（2026-12-24）

Ubuntu 26.04.1 实体电脑上的原生独立 ROS 2 Jazzy 环境已完成部署、编译和无飞行联调，并已执行带RViz的SITL。当前进入部署修复、结果分析与模块学习阶段，无需在这台机器上从头安装。详见[最新结果](results/20261224/README.md)。

本机当前入口与迁移限制见[运行快照说明](local_runtime/README.md)。以下保留2026-12-22的新机器起始计划/通用部署路线；其中“未执行”“尚未完成”等表述仅为当时状态，不再代表本机当前进度。不要在已部署的本机上重复执行安装。

## 2026-12-22 历史起始资料

双系统原生Ubuntu的当前入口为 [DUAL_BOOT_START.md](DUAL_BOOT_START.md)。先核对该系统版本。setup_vm.sh仅针对Ubuntu22.04 amd64编写，尚未实跑，24.04请按Jazzy路线部署。

状态：以下为依据固定上游版本整理的操作路线，尚未在目标系统执行。出现错误时停在当前步骤，保留首个有意义的报错，再修复后继续。

## 1. 获取第十二阶段资料

若另一系统尚无毕设仓库，在 Linux 用户目录选择一个尚未使用的位置：

```bash
git clone https://github.com/haosheng101100-crypto/HS-FYP-.git
cd HS-FYP-/Stage12_SUPER_LIO_Simulation
```

若已克隆，先在现有仓库运行 `git status`，保留未提交工作，再用 `git pull --ff-only` 更新。分支不一致或有冲突时先检查，不执行强制覆盖。

## 2. 核对 Linux 与 ROS 2

在 Ubuntu 终端执行：

```bash
lsb_release -ds
uname -m
ls /opt/ros
free -h
df -h ~
```

记录系统版本、架构、ROS 安装、内存和可用空间。目录不存在表示尚未安装到该位置，不代表其他检查失败。

上游复验使用 WSL2 Ubuntu 24.04 x86_64 + ROS 2 Jazzy，也识别 Ubuntu 22.04 + Humble。沿用合适的现有系统；不要仅为本资料盲目重装或把旧 Gazebo 项目的环境配置混进来。

ROS 2 未安装时，先按匹配版本的官方说明配置软件源并安装：
- Jazzy：https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
- Humble：https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

然后按[固定上游 README 第1节](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/README.md#1-准备-ubuntu-和-ros-2)安装该版本列明的系统依赖。完成后再执行下面的编译步骤。

## 3. 单独克隆上游并固定版本

源代码放在 Linux 用户目录；WSL 时也使用 Linux 文件系统。首次克隆使用尚不存在的目录：

```bash
git clone https://github.com/wangfanxin/super_super_apm.git ~/super_super_apm_stage12
cd ~/super_super_apm_stage12
git checkout --detach 16d40cb63d73c996e641eca7b4d34a5b08f79c8b
git rev-parse HEAD
```

已有同名目录时先检查其 remote、版本和未提交修改，不能直接覆盖。detached HEAD 用于复现；准备修改源码时先创建自己的分支，并记录修改补丁。保留上游 `PINS.env` 的依赖版本锁定。

## 4. 建立运行环境并构建

依赖已装好后，在同一个 Bash 终端运行。根据实际系统选择 ROS；以下以 Jazzy 为例，22.04/Humble 改对应 source 路径：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/super_super_apm_stage12
python3 -m venv --system-site-packages .build/venv
source .build/venv/bin/activate
export PYTHONNOUSERSITE=1
python3 -m pip install -r requirements.txt
make deploy MODE=sim
```

`make deploy` 会检查依赖并下载、编译飞控与 ROS 工作区，需要网络和构建空间。下载失败、编译失败要分别记录，不能把“仓库已下载”写成“部署成功”。

## 5. 完成无飞行检查

仍在上游源码根目录和相同 ROS / venv 环境中：

```bash
make verify MODE=sim
make check
bash scripts/check_static.sh
```

构建前运行过的 check 可能跳过依赖工作区的检查，因此构建后要重新执行并核对跳过项。

## 6. 运行一趟仿真

首轮按上游默认仿真配置复现，不接真实飞控。在执行前确认 MODE=sim。TAG 每趟更换为自己未使用过的标签：

```bash
make fly MODE=sim TAG=stage12-first-20261222
```

默认使用 4 m/s 规划上限，实际速度以记录为准。需要做单独的 2 m/s 对照时，在已有基线后明确标记配置：

```bash
SUPER_CONFIG=super_planner_sitl_2ms.yaml make fly MODE=sim TAG=stage12-2ms-20261222
```

终端未报错、窗口出现或航点走完，都不足以单独判断通过。找到本趟 `.runs/missionA-<tag>-NN-AA/`，读取 `score.json`、`manifest.json` 和 `figures/index.html`；按固定上游验收文档核对到点、着陆、接触、数据完整性和运行时序。失败场次如实保存必要证据。

## 7. 做一次小改动

基线完成后，先理解航点格式，再单独改变航点或规划速度中的一项。保存配置前后差异，以不同 TAG 复跑，比较路径、跟踪误差、耗时和接触情况。不要同时更换地图、算法和飞控参数后归因于某一个修改。

详细原始步骤、参数及异常排查以固定上游文档为准。本文件未执行系统安装，不包含已成功运行的承诺。
