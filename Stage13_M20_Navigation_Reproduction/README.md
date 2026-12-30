# 第 13 阶段｜M20 导航系统复现

[项目首页](../README.md) · [第 12 阶段](../Stage12_SUPER_LIO_Simulation/README.md) · [技术资料](#技术资料)

复现准备 · 已固定源码并整理部署步骤，尚未编译运行

## 1. 研究目标与范围

复现上游自定义 SCAN / Mode 3 导航链路，首项任务为 PC 平地软件闭环。

## 2. 方法与设计

用 Git 子模块固定上游提交，保留原算法与参数，按依赖、编译、测试、闭环顺序复现。

## 3. 成果与验证

| 对象或工况 | 结果 | 依据 |
| --- | --- | --- |
| 复现准备 | 已固定源码并整理部署步骤，尚未编译运行 | [版本记录](source.json) |

## 4. 使用与复现

[来源与许可](ATTRIBUTION.md) · [部署步骤](DEPLOYMENT.md) · [结果记录](results/README.md)

## 5. 局限与后续工作

目标 Linux 系统与硬件待确定。上游测试单独列示，当前未接入降落算法。

## 技术资料

本阶段按用户要求复现 wangfanxin 的 M20 导航方案。**不重新开发算法，不调参优化，不接入第五至第七阶段降落算法。目标 Linux 系统稍后决定。**

### 当前状态

| 项目 | 状态 |
|---|---|
| 资料梳理、固定源码版本、跨系统接续入口 | 已准备 |
| 完整上游源码 | 通过本目录的 `upstream` Git 子模块关联固定提交；首次下载需初始化 |
| 目标 Linux、ROS 2 与硬件 | 待用户确定、待核查 |
| 本人依赖安装、编译、自动测试 | 未执行 |
| 本人 PC 闭环仿真 | 未执行 |
| M20 实机、RK3588、真实楼梯验证 | 未执行 |

上游历史成功次数和图片不是本人的复现结果。当前 Windows 仅准备材料，没有启动 ROS 或连接机器人。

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
