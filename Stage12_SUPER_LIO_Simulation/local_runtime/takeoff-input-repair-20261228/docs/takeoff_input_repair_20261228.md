# 2026-12-28：接地物理输入与真值转发部署修复

本轮保留此前e3ff71b修复版、原评分/地图/传感器数学，只处理两个有直接证据的缺陷。有限的小方阵验证不替代原密集矩阵。

## 接地物理条件

ArduPilot固定dbe792162d06cab66c3475fd5556bf7a120f119e。旧`on_ground()`的1mm分类容差用于积分后位置约束，在833us步长下，向上速度累积到约1.23m/s之前位置仍被钳位；旧失败tap隐藏约0.301米积分位移，导致原始位置与IMU运动学冲突。新`ardupilot-ground-contact.patch`仅以原钳位的同一represented plane比较和赋值，保留分类函数及原加速度/接触处理，不改LIO估计或真值评分。setup脚本把新patch纳入二进制签名。

`python3 scripts/check_sitl_ground_contact.py --unpatched`在锁定AP实际源的接触前缀和NO_MOVEMENT分支上应返回失败；不加该开关为实际补丁。45项检查旧27失败/修后0失败，覆盖不同home/ground offset、静止/穿透、微小上升、分类与几何接触的区别及地面速度/姿态。姿态和向量接口为测试桩；完整动力学需另以可视SITL验证。`check_ground_kinematics.py`是首次离地前原故障的窄tap检查，不是一般运动学证明。

## 真值转发通信

真实可视化接地单修轮抓到truth里程计发布330.907ms、线程CPU0.385ms，同循环工作331.697ms、原始输入331.733ms、成功转发335.755ms；source时间连续833us。该进程把ROS发布与原始转发放在同一循环，发布区间明确延迟下一次原始接收/转发。事件发生在源时间0.370秒附近，传感器当时尚未开始记录；不能伪称本轮独立IMU接收也测到该空档。历史325ms事件无truth边界，具体原生等待对象和历史同因仍未证实。

`truth_transport.py`在RosSink初始化ROS之前，仅在当前真值进程启用已有127.0.0.1 UDP profile和ASYNC。传感器仍由独立sensor开关控制，其余节点不全局改通信方式。默认`STAGE12_TRUTH_TRANSPORT=udp_loopback`；`STAGE12_TRUTH_TRANSPORT=builtin`完整保留继承环境作为回滚。`STAGE12_TRUTH_PUBLICATION_MODE`可显式选择ASYNCHRONOUS/SYNCHRONOUS/AUTO；非空静态peer拒绝自动改配置。异步不是所有未来发布都无等待的保证。

`STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS=1`启用独立raw/fanout边界和分阶段、整个本地工作段的墙钟/线程CPU观测，最多8个最差事件，失败send保留有界errno/source。默认0，退出时才写摘要。metadata包含实际端口/缓冲/有效环境与有界FastDDS映射检查。没有改包内容、原时间戳、ROS频率、噪声、CSV行缓冲或评分。

## 验证边界

三轮原地面诊断[2,4,2]均任务PASS，仍含旧输入物理缺陷；一轮接地单修PASS同时抓到上游转发阻塞，不能算全链路通过。双修后固定[2,4,4,4]四轮：全部原评分PASS、5/5航点、零接触、正常落地、实际RViz可见；首次起飞前隐藏积分为0，LIO高度最大误差0.038314米，独立IMU接收最大14.487ms，truth输入最大8.120ms、里程计发布最大4.369ms。成功失败和中间异常全部保留。

91项单元OK、跳过1项；完整无飞行门禁、静态复审及逐轮原score/manifest/source hashes另随GitHub结果归档。发布前对当前源码重新核验。最终四轮实际源版本由各自哈希固定；之后仅修说明文案并在manifest增加三个truth配置字段，飞行原始manifest不回填、不重算旧评分。

原密集地图在0.45米规划包络下的几何连通性及高速任务仍未验收，历史209ms雷达慢帧的唯一触发源仍未证实；不得把本次四次小方阵通过写成全部工况或真实硬件成功。
