# 雷达异常续查与显示部署修复快照

2026-12-25。本机路径和CPU拓扑专用快照；不是跨机器安装包。固定上游16d40cb63d73c996e641eca7b4d34a5b08f79c8b。

根目录run_stage12_current.sh与run_stage12_visual.sh为最新本机入口。默认静态地图单次发布、矩形表面等几何批量绘制、30帧显示；默认有限异常观测。显示开关STAGE12_STATIC_WORLD_ONCE=0、STAGE12_BATCH_WORLD_PRISMS=0分别还原旧方式，STAGE12_SCAN_DIAGNOSTICS=0关闭观测。STAGE12_RVIZ_FPS仅供对照，降10帧未显示CPU收益，默认保留30。

- sim/src/world_markers.py：保留原模式，并增加可选静态发布及批量几何；不被雷达/规划地图使用。
- sim/src/scan_diagnostics.py：每轮摘要与最多4个慢事件；同目录lidar_imu.py的3行可选挂接在结果归档补丁中。
- 三个test脚本：观测输出不变/异常透传/记录上限、真实20000射线比特一致、旋转几何、真实DDS晚加入与复订阅。运行需已安装ROS/NumPy环境，DDS批量模式用STAGE12_TEST_BATCH=1。
- compare_static_world_cpu.py：仅显示，无飞行。STAGE12_DISPLAY_BENCH=world/fps/batch分别对照单次发布、帧率、批量绘制，保持RViz可见。
- correlate_radar_system_events.py：既有20次与保留系统日志的时间对照，关联不等于因果。
- query_gl_renderer.py：小型离屏GLX上下文读显卡渲染器，无仿真。
- run_boundary_probe.py：通过稳定入口执行一次可见诊断；支持STAGE12_DIAG_TAG/OUTPUT，独立结果文件避免覆盖历史。

原始BIN/CSV和vendor扫描图案只在本机，分析依赖这些文件；本目录不声称能单独复算全部结果。部署补丁与验证在../../results/20261225/。算法、飞控、安全与评分未修改。
