# 第十二阶段：SUPER + Super-LIO 避障仿真复现与学习

**当前执行路线已更新为双系统原生 Ubuntu。切换后先读 [双系统接续入口](DUAL_BOOT_START.md)。** 本人部署和仿真均尚未执行。

整理日期：2026-12-22。目标是在另一套 Linux 系统独立部署、运行并理解老师指定的避障系统。

## 从这里开始

1. 阅读 [跨系统接续说明](HANDOFF.md)，了解任务和当前状态。
2. 按 [部署与运行](DEPLOYMENT.md) 核对环境并完成一趟 SITL 仿真。
3. 对照 [模块学习路线](LEARNING.md) 理解实际数据流。
4. 按 [结果记录要求](results/README.md) 保存本人复现证据。

## 老师要求与本阶段范围

老师要求自己部署跑一次仿真，并学习链路中的每个包。当前任务是复现与学习，再进行一个可解释的小改动并复跑。本目录是交接资料，尚未完成本人的 Linux 部署、编译、仿真或真机验证。

| 项目 | 当前状态 |
| --- | --- |
| 仓库用途、模块及部署文档梳理 | 已完成文档阅读 |
| 固定上游源码版本并准备接续说明 | 已完成 |
| 目标 Linux / ROS 2 环境核查 | 待执行 |
| 依赖安装、编译与无飞行检查 | 待执行 |
| 本人首趟 SITL 与评分 | 待执行 |
| 模块源码学习与一次小改动对照 | 待执行 |
| 与移动平台降落算法集成 | 后续研究，尚未实现 |

## 与毕设的关系

上游系统提供无人机自身定位、障碍地图和航点避障；已有第五至第七阶段研究移动平台预测、降落时机及接触轨迹。可能的后续衔接为“感知与避障接近 → 平台跟踪与对齐 → 降落决策 → 精确接触”。这是集成设想，尚未接通。

Super-LIO 的自身定位不能直接代替移动平台的位置、速度与航向观测。两类状态必须统一坐标系、时间基准和数据新鲜度。上游当前演示以固定高度航点飞行为主。

## 上游来源

- 原仓库：https://github.com/wangfanxin/super_super_apm
- 本次阅读与计划复现的提交：`16d40cb63d73c996e641eca7b4d34a5b08f79c8b`
- [该版本部署首页](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/README.md)
- [架构](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/docs/ARCHITECTURE.md)
- [验收](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/docs/VALIDATION.md)
- [真机说明（仅作背景阅读）](https://github.com/wangfanxin/super_super_apm/blob/16d40cb63d73c996e641eca7b4d34a5b08f79c8b/docs/HARDWARE.md)

本阶段只保存自己的任务、学习和复现记录，上游源码由 Linux 单独克隆并保留原许可及版本锁定文件。上游既有成功记录不作为本人实验结果；其验收文档也记录了碰撞和未完成场次。
