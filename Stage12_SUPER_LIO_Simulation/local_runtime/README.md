# 当前本机源码与运行快照

只保留一份当前累计补丁及必要入口，替代按日期叠加的多套副本。

- `current-from-upstream.patch`：固定上游16d40cb到本机f021273的全部已跟踪差异。包含42个文件的变更，配置、代码与测试均在补丁中。
- [source.json](source.json)：完整提交号、补丁SHA256及精确恢复核验结果。
- `run_stage12_current.sh` → `run_stage12_visual.sh`：本机日常入口与真实RViz会话。
- `stage12_route_markers.py`、`stage12_view.rviz`：地图、航点与实际轨迹显示。
- [native-with-rviz-explicit.txt](native-with-rviz-explicit.txt)：现有环境依赖锁定清单。

在干净的原上游16d40cb工作区应用一次累计补丁。不要叠加旧累计/增量补丁。隔离Git索引已证明补丁产生的tree为`587d32a733a3717b755a2e9d3a50e5b073a36629`，与f021273完全一致；该核验没有改动本机源码或实际索引。

脚本保留原机器路径、CPU和图形环境依赖，仓库本身不是完整ROS/SITL安装目录。实际运行及迁移限制见[部署说明](../DEPLOYMENT.md)。原版规划半径0.25米与repair0.45米配置都保留于上游/补丁组合中，不作静默替换。

所有旧排查工具、分阶段源码快照和逐轮记录可从[整理前历史版本](https://github.com/haosheng101100-crypto/HS-FYP-/tree/e91a44efbe5b61c34c80688a45af07615119a901/Stage12_SUPER_LIO_Simulation/local_runtime)恢复。目录精简不代表历史失败被改判，也不包含任何永久历史清除。
