# 固定版本阅读记录与复现注意事项

> 以下为 2026-12-29 的源码阅读记录。后续实测见 [2026-12-30 PC 验证](results/2026-12-30/README.md)。

阅读基线：`1a12d2e32c05a6d5d05e3772fe22eefa5dd8f031`。以下是源码和上游文档对照，不是本人运行结果，不是实机验收，也不在本阶段修复算法。

## 两条执行链

- 自定义链：GOS / ROS 2，Super-LIO、网页路线、SCAN Mode 3、闭环控制器、近障保护和 /NAV_CMD。网页总控 8090，路线编辑 8088。
- 原厂 v0：NOS / 原厂服务，8091 控制台通过 DrDDS helper 调用 /GOAL_GLOBAL 和 /GOAL_PLANNER。两条链路结果不可混算。

本阶段先复现前者的 PC 软件闭环，不运行 SSH 或机器人服务切换。

## 历史文档与当前配置不同

| 项目 | 旧架构文档 | 当前固定源码 |
|---|---:|---:|
| 前向速度上限 | 0.55 m/s | 真机覆盖配置 0.80 m/s |
| GridMap 命中保护 | 4.0 s | planner_m20.yaml 为 1.5 s |
| 桥接近障记忆 | 4.0 s | nav_cmd_bridge.yaml 为 0.8 s |
| 制动减速度假设 | 0.65 m/s² | nav_cmd_bridge.yaml 为 1.50 m/s² |
| 桥接保护框半长 / 半宽 | 0.49 / 0.33 m | m20_collision_guard.py 为 0.43 / 0.27 m |

启动参数和测试工具可再次覆盖 YAML；例如 sim_m20_passage.py 显式传入 max_vx=0.55、planning_horizon=2.4，不能把该测试结果直接归给真机 0.80 m/s 配置。记录实际生效值，保持原样，不自行“统一”设置。

## 到达语义

planner_m20.yaml 当前 fsm.goal_tolerance=0.60。scan_replan_fsm.cpp 在部分最后一段分支中可按该距离直接上报 REACHED；原目标仍被占据时，在替代点附近停稳也可能上报同一状态。

复现报告必须单列原目标位置、最终位置、水平误差、高差、实测速度、是否触发替代终点。旧文档的 0.12 m 到位与连续停稳描述不能不加核对地套到本提交。

## 点云输入与保护

- m20_cloud_filter.yaml 中 restamp_to_now=true，过滤器将输出帧头改为处理时 now()；下游时间戳年龄不再直接代表原始采样年龄。Super-LIO 仍读原始输入。
- 自体裁剪范围为 X [-0.66,0.66]、Y [-0.50,0.50]、Z [-0.38,0.55] m。规划和保护输入中的盒内点会被删除。
- 规划过滤云的 Z 范围收窄为 [-0.30,0.10] m，近障保护也使用相应高度带；按机身离地约 0.50 m 理解。
- 近障扫掠要求矩形内至少三个点才触发该项 obstacle 判定。

这些为待验证边界。PC 裁剪先验地图和简化积分模型无法验证原始雷达视场、采样延迟、遮挡与真实制动。

## 测试结论的适用性

旧文档记录单弯 42 次、平地连续弯 76 场景及楼梯软件测试；需带上对应提交、模型和参数。最近 0512588、1a12d2e 提交修改了规划、控制、保护和控制台，但两次提交文件列表未同步修改测试文件；不能据此断言测试必然失败或通过。

本人在目标系统重跑并保留实际汇总之前，所有编译、测试和仿真状态均为“未执行”。

## 原始依据

均相对 `upstream/ros2_m20pro_deploy/`：

- docs/ARCHITECTURE.md、docs/M20_FIELD_DEPLOY.md、M20_FIELD_UPDATE.md
- docs/CORNER_TESTS.md、docs/LINKED_BENDS.md、docs/STAIR_TERRAIN.md
- src/planner/plan_manage/config/planner_m20.yaml、nav_cmd_bridge.yaml、m20_cloud_filter.yaml
- src/planner/plan_manage/src/scan_replan_fsm.cpp、base_link_cloud_filter_node.cpp
- src/planner/plan_manage/scripts/m20_collision_guard.py、sim_mode3_route.py
- src/planner/plan_manage/test/sim_m20_passage.py
