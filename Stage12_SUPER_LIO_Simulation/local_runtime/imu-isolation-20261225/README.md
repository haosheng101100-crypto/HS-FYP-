# IMU独立发送部署修复快照

本机源码与验证快照，依赖已有ROS、固定上游和原始记录；不是独立安装包。默认STAGE12_IMU_WORKER=1，0为旧串行模式。传感器数学、配置和原评分不改，随机噪声通道交织可能变，不声称有噪声轨迹逐样本一致。

- sim/src/lidar_imu.py与imu_delivery.py：原输入分流、有界独立发送、真实源时间戳和原惯性公式；失败/过载向主循环报错，不偷偷补造或丢掉IMU。
- sim/src/raycast_cpu_pulse.py：仅显式STAGE12_RAYCAST_CPU_PULSE_MS>0启用的验证工具，默认0。重复计算同一几何增加CPU工作；真实耗时照常进入100ms门，不把故障样本算成正式通过。
- sim/src/scan_diagnostics.py：已有有限慢帧观测依赖，一并保存，默认只保留摘要与有限异常。
- scripts/write_manifest.py：记录新模式与显式脉冲配置。根目录稳定入口已更新。
- test_independent_imu_stream.py：原样本/顺序/杆臂和偏置数值一致、线程错误与队列过载、退出检查。
- test_imu_shutdown.py：诊断存储失败不掩盖原发布异常，正常与异常退出都在工作线程停止后清理ROS；与入队/停止竞态共3项回归先失败后通过。
- test_imu_delivery_isolation.py：真实Sensor循环、原记录回放、原20000射线，单次及5次连续CPU慢计算。ROS输出用计时接收器替换，不是飞行结果；回放关闭噪声只用于隔离数值/时序，不改变真实飞行噪声参数。
- compare_imu_modes.py：同版本只改独立发送开关的A/B回放。
- probe_imu_topic.py：真实ROS独立订阅端，仅存间隔直方图、最差8间隔和摘要。

累计补丁针对固定上游HEAD并包含旧观测挂接，不应再叠加旧sensor补丁；本机已经完成修改，无需重复覆盖。源文件依赖项目其余源码、vendor图案和本机原始tap，轻量归档不能独立复算全部飞行。结果、原始评分与局限见../../results/20261225/雷达慢帧与IMU断流修复结论20261225.md。

原209ms的瞬时触发源没有证明已治愈；验证通过的是慢扫描不再按旧主循环方式拖住IMU。此前4m/s三次在此修复之前，新IMU模式未复测4m/s，旧统计保持。
