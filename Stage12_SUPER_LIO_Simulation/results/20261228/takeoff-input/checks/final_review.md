# 最终 whole-branch 只读复审

2026-12-28。基线 `e3ff71b3693b5a5264eaba53d6b644cd9d73bc63`；审查 ROOT 当前4项已跟踪改动和9项指定新增文件，共13项，排除 ROOT/work 的既有未跟踪资料。结合前审 `review.md`、`review_followup.md`，读取最终报告、核验JSON、8轮 result/analysis、原 score 与 truth 摘要、已有检查日志并查看最终高度比较图。没有修改生产文件、运行构建、测试或仿真；本文件是唯一新增审查产物。

## 结论

**没有发现 P0/P1/P2 阻塞项。** 原接地判定、truth发布部署和观测补全形成连贯的源码、隔离行为验证与真实航次证据。可以进入既定的精确13文件提交、重新生成最终来源标识和GitHub归档核验。此结论不代替尚未执行的最终上传和远端逐blob核验。

报告当前 `source_commit=e3ff71b` 是生成时HEAD，不是声称已提交这13项改动的最终发布版本；已获知主流程会提交后重新生成报告/核验JSON/源码差异。逐轮原始 `source_commit` 应继续保留录制时值，以 `source_hashes` 说明当轮实际加载文件，不回填旧记录。

## 功能与测试一致性

- 接地补丁用原钳位表达式计算同一 represented plane，再用于比较和赋值；没有更改原 `on_ground()` 分类、加速度处理、飞控/LIO数学、地图、噪声或评分。高于面但仍在1mm分类范围的微小上升不再被物理钳位，是本修复的直接目的。
- `setup/patch_ardupilot_tap.sh` 将新patch纳入固定AP版本及组合签名。`check_sitl_ground_contact.py` 从AP实际HEAD源加实际patch提取接触前缀、HAGL/分类函数和NO_MOVEMENT分支；现有日志旧45项27失败、新45项0失败。脚本的向量/姿态接口是桩且积分手工推进，文档没有把它包装为完整动力学证明；四轮SITL和正常落地另有集成记录。前审“测试不依赖实际补丁”的P2已关闭。
- truth配置在首次ROS导入和 `rclpy.init` 前执行。默认UDP loopback+ASYNCHRONOUS只改变当前truth进程；sensor已有无参数调用语义保留。`builtin` 提前返回，不改变继承环境，包括原publication mode。非法模式、非法publication mode、非空静态peer在环境变更前失败。
- truth独立raw输入与成功fanout边界保留墙钟、source、线程CPU/TID；完整本地工作段包含decode、行格式化、输出等其余循环工作，且不把下一次500ms接收超时归为本地工作。send尝试/失败总数及首8个errno事件保留，异常继续原传播/处理方式。默认关闭时不安装Probe/GC回调；启用后有界内存、退出才写摘要。前审其余两项P2已关闭。
- 已有 `unit_final.log` 记录91项、OK、skip1；`full_check.log` 末尾为 `GATE: PASS`。本次只读取证据，没有重跑。`git diff --check e3ff71b` 无输出。

## 数据、归因与结果保留

只读逐轮核对8轮：当前原 `score.json` 与归档 `analysis.original_score` 完全相同，评分文件SHA256与最终核验JSON一致；原 truth boundary JSON与各轮 `result.truth_boundaries` 一致；每轮状态completed、5/5、零接触、landed及两项RViz可见/ready记录为真。三轮原地面诊断、单接地轮和最终四轮均分别存在，没有以新PASS替换单修轮的链路异常。

- 最终固定 `[2,4,4,4]` 四轮原任务PASS，主机门/IMU/真值链路并列条件全部通过；首次起飞窄检查隐藏积分为0；高度绝对误差最大 `0.03831396286369104m`，独立接收最大 `14.486923999811552ms`，truth输入最大 `8.119905ms`，odom发布最大 `4.368099ms`。文档个别将最后值写4.369ms属保守向上取整，不影响结论；汇总报告按三位小数写4.368ms。
- 最终四轮truth元数据均有实际loopback profile/ASYNC环境；有界 `/proc/self/maps` 观测为空，`maps_truncated=false`、`maps_error=null`，fanout失败为0。报告没有将空映射提升为对所有DDS内部行为的证明。
- 最终航次加载的truth_rx、truth_diagnostics、sensor_transport、lidar_imu及AP二进制SHA256与当前文件相符。truth_transport当前SHA256与录制时不同，差异为已说明的ASYNC说明文案修正；manifest增加3字段发生于航次后，旧manifest未回填。二者均不需要重飞。
- 新331ms事件在源时间约0.370秒，odom调用330.907ms和完整本地工作/下次raw接收/fanout间隔相互覆盖，足以支持发布区间拖延同循环后续接收/转发。传感器当时尚未记录，所以不能把本轮独立IMU最大约14ms拿来否定该上游事件，也不能称其测到331ms。报告明确保留了这条边界。
- 历史325ms无truth边界/原生堆栈，新事件具体等待对象也未捕获。报告正确保留“可能同类但不能认定同锁/同因”，没有以低线程CPU排除调度/GIL，也没有把两次空档笼统归为机器性能。
- 旧约0.8m持久误差的floor关联/锁定序列未逐帧观测；已证明共有输入物理缺陷，而不是证明失败轮每一步估计更新的完整因果链。报告对此有限定。
- 高度分析复用既有 `plot_sitl.load` 的冻结R_WL/t_WL和任务窗口，真值仅离线对照。图表原失败曲线保留，右图单独放大纵轴有明确标题；10Hz降采样图不替代全频误差最大值统计。没有改原评分逻辑。

## 非阻塞细节与发布落点

1. [P3] 接地隔离检查器要求“pinned checkout”，但自身读取AP HEAD而不验证SHA；setup已经核验固定版本，当前证据有固定AP SHA，故本次不阻塞。若日后单独推广这个检查器，宜在入口显式核验预期SHA，避免对漂移版本执行同名检查。
2. 最终归档仍需兑现主流程已计划事项：报告顶层source_commit更新为提交后的SHA；保留当轮旧HEAD+实际文件哈希；说明航次后只改文案/manifest元数据；精确提交13项、排除ROOT/work。不要把当前临时报告中的e3当作最终源码提交。
3. 上传目录需使报告的 `takeoff_height_comparison.svg`、`takeoff-input/checks`、`takeoff-input/runs` 和此前六轮报告相对链接可达；当前本机输出目录只含新报告/JSON/图片，链接落点取决于最终打包。复现入口应同时给出固定AP恢复/构建顺序、默认truth配置、最终四轮启动命令及所依赖的runner文件。报告目前已经充分解释参数/回滚/边界，但归档入口可再明确直接执行方式。

有限四轮小方阵不构成原密集地图、高速矩阵、真实硬件或未来永无空档的验收；报告已保留这些限制。本复审没有发现需要阻止本轮修复提交的功能风险或结果误归因。
