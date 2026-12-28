# 接地物理和真值转发部署修复快照

2026-12-28。本机源码提交`f02127370568f79784cf76a081c9a4920b8ee7e5`。本目录只含新改动，不是完整环境。

复现起点是[上一份reliability修复版](../reliability-repair-20261228/README.md)，其本机源码e3ff71b。先按该快照得到上一版，再应用一次`changes-from-e3ff71b.patch`；不要把本增量当作相对原上游的累计补丁。新增源码另存作可浏览文件，已包含在增量补丁中，不要重复叠加。

详见[实现和边界](docs/takeoff_input_repair_20261228.md)与[完整结果](../../results/20261228/起飞高度与输入空档修复复测结论20261228.md)。本轮仅复用旧机器环境重建锁定SITL（compile中间产物在/tmp，不复制工程）；实际使用的AP可执行哈希逐轮记录。必要旧版回滚只留本机，不上传二进制。

真值进程默认UDP127.0.0.1+ASYNCHRONOUS；`STAGE12_TRUTH_TRANSPORT=builtin`完整保留继承环境。传感器开关独立。诊断默认关闭；本轮固定打开真值/传感器边界诊断，每轮源码hash与模式见JSON。最终航次后仅改async说明文案和manifest三个truth字段，旧manifest不回填，原评分不改。实际窗口由可视入口打开并记录退出/电源恢复生命周期。

复现步骤（本机已有原生环境，不是新机器安装器）：

1. 恢复上一份e3ff71b源码后应用本增量；确认AP checkout仍为锁定提交且无手工改动。
2. 在项目目录用`.build/native-run bash setup/patch_ardupilot_tap.sh --build`重建三个补丁的SITL；空间有限时可参考本目录validation/build_ground.sh的临时输出方式（其路径为本机记录）。
3. `.build/native-run python3 scripts/check_sitl_ground_contact.py`和`.build/native-run bash -c 'source "$ROS_SETUP"; source .build/lio_ws/install/setup.bash; source .build/ws_super/install/setup.bash; make check'`核验。
4. 使用本机已有`run_stage12_current.sh fly`入口，环境设置`STAGE12_WORLD=small_square18.yaml STAGE12_SPEED=2 STAGE12_PLANNER_CONFIG=super_planner_repair_2ms.yaml STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS=1 STAGE12_IMU_BOUNDARY_DIAGNOSTICS=1`；4米档同时将SPEED和CONFIG改为4。入口打开真实RViz并保留生命周期，无需用户自行敲命令。

最终顺序2米1轮→4米3轮，每轮小方阵18柱、repair规划半径0.45米、原真实评分机体0.225米；原地图/噪声/传感器/飞控参数不硬改。有限通过不替代原密集工况矩阵。成功、失败、330ms中间异常及历史325ms不确定性完整保留。
