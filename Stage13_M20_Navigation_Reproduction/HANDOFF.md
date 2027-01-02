# 第十三阶段跨系统接续

> 2027-01-02：新版已完成[离线PCT规划与测试](results/general-m20-2027-01-02/README.md)，67通过/2跳过。完整Humble构建和BIEVR定位仍未运行成功；保留标准头编译兼容、缺优化器及环境失败证据。Go2独立[平台预测复测](results/go2-prediction-2027-01-01/README.md)已发布，两者不是联合闭环。

[项目首页](../README.md) · [第 13 阶段](README.md) · [新版导航接续](general_m20_nav/README.md)

新版复现从 `general_m20_nav/upstream` 开始。原有 `upstream` 仍指向旧版 M20_webUI_navi。两个版本的测试结果分开记录。

> 2026-12-31 更新：Go2 两个原始 C++ 节点已完成两轮 Linux 联跑。先读[Go2 实测结果与离线复核](results/go2-2026-12-30/README.md)。原运动方程、采样、参数和原验收条件未改；回放工具已修复解压后选错轮次问题。尚未接入降落算法，未验证足地动力学或狗背起伏。

> 2026-12-30 已完成 PC 激光雷达精简版测试。下一次先看 [最新结果](results/2026-12-30/README.md) 和 [操作说明](pc/README.md)。下文保留 2026-12-29 的接续计划，原版构建仍未通过。

## 已明确的任务

用户要求把 M20 导航项目放入本人 GitHub 的第十三阶段，之后在另一个尚未确定的系统重新部署，仅用于复现，不重新开发算法。

- 本人仓库：https://github.com/haosheng101100-crypto/HS-FYP-
- 阶段目录：`Stage13_M20_Navigation_Reproduction/`
- 上游：https://github.com/wangfanxin/M20_webUI_navi
- 固定提交：`1a12d2e32c05a6d5d05e3772fe22eefa5dd8f031`
- 上游子目录：`ros2_m20pro_deploy`
- 本轮状态：资料与源码引用准备；未在目标系统安装、编译、运行。

## 下一次从这里开始

先读取 README、DEPLOYMENT、REVIEW_NOTES 和 source.json，确认实际 OS、架构、ROS 版本、内存、磁盘与已有工作区。目标系统尚未决定，不假设沿用第十二阶段的 Linux 或 ROS 环境。

在本人仓库执行：

```bash
git submodule update --init --checkout -- Stage13_M20_Navigation_Reproduction/upstream
python3 Stage13_M20_Navigation_Reproduction/check_source.py
```

子模块固定到提交，不运行上游 `git pull`、不切到浮动分支。验证通过后进入 DEPLOYMENT 的环境和构建步骤。

## 复现边界

- 先做不连接机器人的 PC 软件闭环，明确选用自定义 SCAN 链路。
- 不执行 GOS/NOS 部署、SSH、systemd 服务切换或实机发车。
- 不运行原厂 v0 控制台作为替代证明。
- 保留算法、速度、包络、障碍阈值、到达门限和时间戳处理原值。
- 若编译或原测试失败，记录命令、日志、提交和失败用例。本阶段停在明确失败处，不自行修算法或把失败改成通过。
- 缺少依赖可按已确认 Linux / ROS 环境补齐；需要迁移 ROS 版本、修改源码或更换基线时另行明确范围并记录。
- 第十二阶段是另一套无人机避障项目，不混用其补丁、配置、结果或验收结论。

## 应当汇报什么

实际系统、上游提交、工作区、执行命令、依赖与编译结果、测试原始汇总、仿真终点误差和停止原因。若上游报告 REACHED，应独立计算到原目标距离，并区分替代位置停车。

未执行写“未执行”；失败写失败；上游的历史 42/42、76 场景等只作为来源记录，不能转记为本人结果。
