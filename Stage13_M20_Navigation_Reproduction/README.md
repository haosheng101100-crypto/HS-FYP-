# 第 13 阶段｜M20 导航系统复现

[项目首页](../README.md) · [第 12 阶段](../Stage12_SUPER_LIO_Simulation/README.md) · [技术资料](#技术资料)

2026-12-30 在 Ubuntu 主机上运行了自定义 SCAN Mode 3 激光雷达精简版。堵墙与点云中断的停车检查通过，直角弯和绕柱均提前报告到达。

## 1. 研究目标与范围

用平地地图、参考路线和局部点云测试 M20 导航。分别检查能否抵达原目标，以及遇到阻挡或丢失点云时能否及时停车。第五至第七阶段的降落算法未接入。

## 2. 方法与设计

固定 [上游版本](source.json)，调用实际 C++ 规划器、闭环控制器和空跑桥。简化机身模型根据速度指令更新位置，再从预先加载的点云裁取局部观测。独立工作副本排除了未用的深度相机代码，激光雷达分支、规划算法和验收门限保持原值。

## 3. 成果与验证

[Go2 两轮运动学与虚拟步态结果](results/go2-2026-12-30/README.md)：两个原始 C++ 节点完成站立、直行、弧线、侧移、原地转向和停止；12 项补充检查通过。该结论与下表的导航到达验收分开。

[四场景回放 MP4](results/2026-12-30/M20-Navigation-Checks.mp4) · [平地回放 MP4](results/2026-12-30/M20-Hall.mp4) · [六次专项测试 CSV](results/2026-12-30/M20-Checks.csv) · [详细记录](results/2026-12-30/README.md)

| 对象或工况 | 结果 | 依据 |
| --- | --- | --- |
| 8 m 平地路线 | 4 次均提前报告到达，终点误差 0.587–0.593 m | [每轮摘要与末帧](results/2026-12-30/records/) |
| 1 m 宽直角弯 | 转过弯，距原目标 0.595 m，未通过 | [原始判定](results/2026-12-30/records/checks-20261230-133252-hFMA/corner/report.json) |
| 突现立柱 | 绕过立柱，距原目标 0.587 m，未通过 | [原始判定](results/2026-12-30/records/checks-20261230-133310-mIpe/pole/report.json) |
| 突现墙体 | 1 次停车检查通过，判定余量 209.8 mm | [停车记录](results/2026-12-30/records/checks-20261230-133310-mIpe/wall/report.json) |
| 点云中断 | 3 次停车检查通过，最小判定余量 6.9 mm | [最小余量工况](results/2026-12-30/records/checks-20261230-133346-ynfb/outage/report.json) |

![M20 四场景 PC 仿真轨迹回放](results/2026-12-30/M20-Results.png)

*图 13-1　PC 仿真采样轨迹。图中显示机身轮廓，点云中断选取三次中判定余量最小的一次。*

## 4. 使用与复现

[Go2 四足步态生成与运动学仿真](go2_motion/README.md) 可独立编译两个原始节点。进入本阶段目录后运行 `python3 go2_motion/run.py`，观察机身轨迹和 12 个虚拟关节角。2026-12-30 已完成 Linux 两轮联跑，12 项补充方程检查通过；[结果包、视频与复核说明](results/go2-2026-12-30/README.md)已保存。

在本阶段目录执行 `bash pc/run.sh --results` 播放四场景，或用 `bash pc/run.sh --replay` 播放平地路线。回放仅需 Python 3.10+ 和 PySide6。新建仿真工作区请先读 [PC 操作说明](pc/README.md)。

[来源与许可](ATTRIBUTION.md) · [原版部署步骤](DEPLOYMENT.md) · [交接记录](HANDOFF.md) · [结果记录](results/README.md)

## 5. 局限与后续工作

原版 16 个包只编译成功 8 个，Python 测试 64 项通过、25 项失败。仅精简版完成 PC 闭环。规划器末段可在 0.60 m 内报告到达，仿真验收要求误差不超过 0.25 m。下一步核对判定与停稳时序，保留原始失败记录。未验证关节动力学、实机停车、真实楼梯或 RK3588。

## 技术资料

本阶段按用户要求复现 wangfanxin 的 M20 导航方案。**不重新开发算法，不调参优化，不接入第五至第七阶段降落算法。**

### 当前状态

| 项目 | 状态 |
|---|---|
| 资料梳理、固定源码版本、跨系统接续入口 | 已准备 |
| 完整上游源码 | 通过本目录的 `upstream` Git 子模块关联固定提交；首次下载需初始化 |
| 目标 Linux、ROS 2 与硬件 | Ubuntu 26.04.1 x86-64，RoboStack ROS 2 Jazzy，见测试记录 |
| 本人依赖安装、编译、自动测试 | 部分完成，完整构建与测试存在失败 |
| 本人 PC 闭环仿真 | 激光雷达精简版已运行 |
| M20 实机、RK3588、真实楼梯验证 | 未执行 |

上游历史成功次数和图片不是本人的复现结果。2026-12-29 的 Windows 工作只准备了材料，没有启动 ROS 或连接机器人。

### 接续入口

1. 换系统后先读 [HANDOFF.md](HANDOFF.md)。
2. 按 [DEPLOYMENT.md](DEPLOYMENT.md) 获取固定源码、核查环境、编译、测试、跑首个平地软件闭环。
3. 遇到失败保留原设置和必要日志，按 [REVIEW_NOTES.md](REVIEW_NOTES.md) 核对版本与链路；本阶段不以改算法或放宽阈值消除失败。
4. 按 [结果记录要求](results/README.md) 保存本人结果，最终以实际测试判定是否复现。

### 源码与运行范围

- 上游：[wangfanxin/M20_webUI_navi](https://github.com/wangfanxin/M20_webUI_navi)
- 阅读分支：`ros2-m20pro-deploy`
- 固定提交：`1a12d2e32c05a6d5d05e3772fe22eefa5dd8f031`
- 实际 ROS 工作空间：`upstream/ros2_m20pro_deploy/`
- [固定版本源码入口](https://github.com/wangfanxin/M20_webUI_navi/tree/1a12d2e32c05a6d5d05e3772fe22eefa5dd8f031/ros2_m20pro_deploy)
- 版本与状态：[source.json](source.json)
- [来源与许可说明](ATTRIBUTION.md)

本阶段先复现 **自定义 SCAN / Mode 3 的 PC 软件闭环**。原厂 v0 控制台是另一条链路；运行原厂导航不能替代自定义链路验收。PC 测试使用简化底盘，不代表真实足端接触、爬楼、打滑或急停距离。

依照本仓库精简保存原则，以子模块保留完整源码入口及原许可，不重复上传上游地图、演示媒体、构建缓存和历史录包。固定版本获取后保持上游算法与参数原样。
