# 当前部署与复现

本机为Ubuntu原生独立ROS 2环境，复用已部署的Micromamba/Robostack环境、SITL和两个ROS工作区。当前资料不是新机器的一键安装包。

## 固定版本

- [原上游](https://github.com/wangfanxin/super_super_apm/tree/16d40cb63d73c996e641eca7b4d34a5b08f79c8b)：`16d40cb63d73c996e641eca7b4d34a5b08f79c8b`
- 本机修复源码：`f02127370568f79784cf76a081c9a4920b8ee7e5`
- ArduPilot：`dbe792162d06cab66c3475fd5556bf7a120f119e`
- [单份累计补丁及验证信息](local_runtime/README.md)

在干净的固定上游工作区应用一次`local_runtime/current-from-upstream.patch`即可得到f021273的全部42项已跟踪变更，包含代码、配置、SITL补丁和测试。已通过隔离Git索引核验，生成tree与f021273逐字节相同。不要叠加旧日期的累计或增量补丁。

## 原机器入口

工作目录：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/`。
源码位于其`stage12-data/super_super_apm`，环境入口为源码`.build/native-run`。
日常使用已有`run_stage12_current.sh fly`；它调用实际RViz、检查CPU拓扑并临时持有性能模式，退出后释放。

`STAGE12_WORLD`选择地图；`STAGE12_SPEED=2`或4；`STAGE12_PLANNER_CONFIG`必须明确选择`super_planner_sitl_2ms.yaml`/4ms（原0.25米）或`super_planner_repair_2ms.yaml`/4ms（0.45米）。原机体评分不变。新TAG和独立结果目录用于每次新试验。

环境或源码变更后，使用项目已有的SITL补丁构建、ROS工作区构建、`make verify`和`make check`流程；实际编译/运行须处于原生环境。91项单元（跳过1）及完整门禁是12月28日f021273的已有验证，不是本次整理重新跑出的结果。

## 迁移限制

本机脚本含原工作区路径和20线程CPU分配，不能直接当通用安装器运行。[依赖锁定清单](local_runtime/native-with-rviz-explicit.txt)仅供环境核对；其他机器仍须调整路径、CPU/显示及依赖，再重新验收。旧VM起始脚本、双系统操作路线和过程资料见[历史版本](https://github.com/haosheng101100-crypto/HS-FYP-/tree/e91a44efbe5b61c34c80688a45af07615119a901/Stage12_SUPER_LIO_Simulation)。
