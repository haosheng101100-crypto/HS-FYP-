# 本机运行修复快照

2026-12-24。目录只保存小型运行脚本和依赖锁定清单，不含整个上游、二进制或环境缓存。

- `run_stage12_current.sh`：日常入口；核验CPU、暂时持有performance后调用RViz入口，结束释放电源模式。
- `run_stage12_visual.sh`：原生工作区、RViz、地图/轨迹显示、单次SITL、关键事件和会话锁。
- `stage12_route_markers.py`、`stage12_view.rviz`：任务与实际无人机显示。
- `stage12_campaign.py`：旧正式批次和基线诊断工具，含SIGTERM状态持久保存；其native-pcore仍保留旧对照分配，不代表日常新配置。
- `tests/`：停止状态及显示路径限频的针对性回归；含本机绝对路径，不是通用CI测试。
- `native-with-rviz-explicit.txt`：本机依赖清单，供复现核对；不是已验证的其他机器自动安装程序。

## 在原机器运行

既有工作目录：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/`。上游源码在其`stage12-data/super_super_apm`，独立环境入口为上游`.build/native-run`。调用本机已部署的run_stage12_current.sh，无需先把本仓库快照覆盖过去。

支持既有STAGE12_WORLD、STAGE12_SPEED、STAGE12_TAG参数；默认4m/s六边形。模式为SITL模拟飞行，所有正式运行必须打开RViz。关闭RViz会中断，不能把中断当作算法失败或成功。

## 迁移与源码差异

这些是原机器快照，路径依赖原工作区布局，CPU掩码对应i5-13500HX的20线程拓扑。复制到新机器前先改路径并重新核验拓扑、ROS工作区、图形环境与powerprofilesctl。仓库目录本身不是上游工作区，不直接对该目录执行这些脚本。

上游固定提交16d40cb63d73c996e641eca7b4d34a5b08f79c8b。本机已有rog_map编译警告兼容改动、无障碍诊断地图；本轮仅在显示程序viz_bridge.py增加完整路径限频，补丁见[归档](../results/20261224/可视化限频修复.patch)。规划/飞控算法、原安全门限和评分没有为通过实验而修改。

本机原生构建曾解决GCC15/Eigen5警告与FastFloat版本兼容，不能把构建成功等同于所有工况安全通过。正式评分与失败必须同时保留。

## 完整矩阵与责任边界复核快照

[final18-20261224](final18-20261224/)保存正式矩阵运行、失败分析、部署边界核验、离线异常帧重建和一次可见诊断的脚本。它们依赖原机器的工作区与现存日志，不是通用安装包。诊断脚本保持原算法、地图、速度档、评分和RViz入口；资源观察只保留摘要与有限触发上下文。结果见[最新归档](../results/20261224/README.md)。

