# 独立补充复审：实际接地片段、truth发布责任层与诊断补全

2026-12-28。延续 `review.md`，只读检查新增源码和已经存在的日志/JSON；没有编译、运行测试、启动仿真或修改生产文件。最终双修版本四轮仍在执行，本报告不作最终飞行验收结论。

## 复审结论

既有三项 P2 可以关闭：实际补丁行为已经有独立于CSV检查器的 RED/GREEN 证据；整循环本地工作缺口已通过 receive-return→下次receive-start 的 `truth.loop_work` 补齐；raw线程CPU/TID、fanout失败errno/计数、实际端口/缓冲元数据也已补齐。新增 truth 传输设置在 `rclpy` 导入与初始化之前完成，只影响该进程，默认 loopback+ASYNC，`builtin` 路径保留全部继承环境。未发现新增阻塞代码问题。

新增330ms证据直接定位到 **truth odometry publish调用所在的主循环阶段**，足以支持修此进程发布方式；它不证明历史325ms事件用了同一个原生锁，也不证明传感器在本轮经历该空档。最终四轮数据尚未齐，不能提前宣称双修版本全部通过或发布调用永久有界。

## 既有P2逐项关闭依据

1. **实际接地逻辑验证** — `scripts/check_sitl_ground_contact.py:16-33` 从 ArduPilot `git show HEAD` 源码和实际patch提取接触前缀、原 `hagl/on_ground` 及 NO_MOVEMENT 分支。`:73-92` 覆盖home=0/100/584m × offset=0/.025/-.04m九种组合，每种五检查，包括静止、向下穿透与XY/姿态约束、0.5mm分类与几何分离、微步离地、连续积分。现有 `ground_predicate_red.log` 是45检查27失败，`ground_predicate_green.log` 是45检查0失败。原先“删patch测试仍全过”的问题已解决。测试桩的DCM只存取Euler角、手工施加积分，不能代替完整动力学/真实DCM/落地集成；脚本说明准确，完整航次继续单独验收。该脚本目前依赖仓库HEAD已由外部固定，未自行核验预期SHA；现有setup已经核验AP固定版本，故本次不构成阻塞。

2. **循环本地盲区** — `sim/src/truth_diagnostics.py:77-90,154-162` 在每次recv之前汇总上一成功收包之后的全部本地工作，包含decode、CSV格式化、报告/终端输出等未单独包裹部分；anchor在进入下一recv前清空，所以后续500ms超时不归到本地work。新增 `test_local_work_boundary_excludes_subsequent_receive_timeout` 与已有边界测试覆盖该语义。退出前最后一次本地工作不会因没有下一recv而形成loop_work记录，但各子阶段仍可记录；这属于终止边界限制，不影响已捕获的活跃收发间隔。

3. **边界字段与失败证据** — `truth_diagnostics.py:59-75` 补raw线程CPU/TID；`:92-105,163-175` 保留发送attempt/failure总数及首8个errno/source/start/end，同时原异常照常传播；成功fanout仍有独立边界。`sim/legacy/truth_rx.py:598-601` 记录raw地址、fanout端口/decimation与实际SO_RCVBUF。新增失败测试明确验证20次失败总数、只保留8事件。没有引入样本路径文件写入，也没有无界轨迹留存。

## 新增truth传输修复的范围与风险

- `sim/legacy/truth_rx.py:275-282` 在首次导入ROS之前调用配置，避免DDS已初始化后设置环境变量无效。`sim/src/truth_transport.py:11-21` 先校验模式和publication参数，随后复用已有loopback profile；`:15` 的builtin提前返回，不碰继承环境。truth开关独立于sensor开关，`sensor_transport.py`新增可选mode参数而原无参数调用语义不变。四项新增transport测试检查默认值、独立模式、builtin全环境不变和非法输入修改前失败；现有日志记录该组连同sensor共13测试通过，91单元通过/skip1，另truth边界7项通过。上述是读取已有日志，没有由本复审重跑。
- loopback XML的 `useBuiltinTransports=false` 与127.0.0.1白名单是已有配置，仍只在truth进程设置profile/发现范围。原始TAP UDP、fanout decimation、CSV、传感器数学/噪声、原评分未在此变更中修改。
- ASYNC与UDP会改变ROS发布排队/传输时序，不能保证所有后续调用都短；保持ROS odom/clock实际速率、完整源时间戳、原评分与最终任务结果分别验收。`transport_evidence` 是环境/profile路径及有界maps观测，不是原生锁追踪或对DDS所有行为的证明；空SHM映射也必须结合 `maps_error/maps_truncated` 解读。

## 已核实的新330ms事件边界

读取 `.runs/missionA-ground-fixed-20261228-2ms-r1-01-01/tap.csv.truth-boundaries.json`：

- 输入相邻source_us `369852→370685`（连续833us）；monotonic间隔331.733367ms，线程CPU1.205534ms。
- `truth.odom_publish` 从 `2766511740948→2766842648213ns`，330.907265ms，线程CPU0.385ms；last_input.source_us=369852。
- 外层 `truth.publish` 331.272678ms；`truth.loop_work` 331.696605ms；同区间fanout成功间隔335.754790ms。
- 该轮metadata实际记录ROS_LOCALHOST_ONLY=1及FastDDS SHM映射，publication mode环境为空；这些信息不能单独确定实际锁。调用长耗时低线程CPU说明该调用区间主要非本线程计算，不能区分内核阻塞、DDS锁或调度/GIL等细节。

因此“上游主循环odom发布阶段占用了约331ms，延迟后续raw接收和fanout”有直接观测支持。传感器尚未开始记录的限制必须保留；历史325ms仍只能称为可能同类、不能确认同因。

单接地修复轮已有 `analysis.json` 记录原评分PASS、5/5、零触碰、hidden_upward_travel=0、LIO高度absmax=.0235889629m。它是接地单修版本的一轮证据，不替代双修最终四轮。

## 非阻塞小项

- [P3] `sim/src/truth_transport.py:4` 文案 `avoid SHM and asynchronous sending` 与实现相反，建议改成“avoid SHM and use asynchronous sending”。这是说明文案问题，不影响运行。
- [P3] `scripts/write_manifest.py:65-85` 尚未显式保存 `STAGE12_TRUTH_TRANSPORT`、`STAGE12_TRUTH_PUBLICATION_MODE`、`STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS`。本次诊断JSON与启动日志有对应证据，现有航次可追溯；后续默认关闭边界诊断时，建议在manifest补默认值和环境覆盖，避免从启动日志或源码版本反推配置。不需要重跑当前航次。

最终建议：既有P2关闭，继续等待原定四轮双修版本结果后按原评分/可视化/连续性分别完成验收；目前没有静态代码阻塞项。成功与失败都按既定要求保留，不用后续PASS替换此前330ms捕获或历史失败。
