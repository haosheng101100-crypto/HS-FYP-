# 本机修复版与小方阵复测快照

日期2026-12-28。本机源码提交`e3ff71b3693b5a5264eaba53d6b644cd9d73bc63`，原上游`16d40cb63d73c996e641eca7b4d34a5b08f79c8b`，部署基线`b6534fe`。本目录不是完整安装包，复用原机器已有原生ROS2/SITL环境；`cumulative-from-upstream.patch`是相对原上游的一份累计补丁，不要叠加旧累计补丁。新增文件另存为可浏览快照，补丁也含这些文件，不需重复应用。

原版`super_planner_sitl_2ms.yaml`、`super_planner_sitl_4ms.yaml`及原地图、飞控参数、评分不覆盖。新`super_planner_repair_2ms.yaml`/4ms仅把规划半径改为0.45米，保留真实评分机体0.225米。小方阵几何可通行；原密集六边形在此包络下不连通，不能把本轮说成原密集场景已解决。

`STAGE12_SENSOR_TRANSPORT=udp_loopback`为传感器进程默认；`builtin`保留继承的通信环境。仅在传感器初始化前设置XML、ROS_LOCALHOST_ONLY=0、ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT；XML只允许UDP127.0.0.1，其他进程仍原配置。非空ROS_STATIC_PEERS拒绝自动改变；不要为此修改全局网络。ASYNC、200Hz/10Hz、20000射线及噪声保持。

可见运行入口为同目录归档的run_stage12_current.sh→run_stage12_visual.sh，机器上的路径仍指向原WORK。选择`STAGE12_WORLD=small_square18.yaml`、`STAGE12_SPEED=2`或4，以及对应`STAGE12_PLANNER_CONFIG=super_planner_repair_2ms.yaml`或4ms。原入口没有显式指定时仍选原规划配置。脚本自带会话锁、实际电源/核心检查、RViz退出停仿真及生命周期日志，不绕过这些检查。

验证脚本固定先2米档3次再4米档3次，独立接收端只保留摘要及最差8个间隔。图像、完整BIN、高频轨迹和整个构建环境不重复上传；完整原始飞行目录见逐轮核验JSON。报告和评分见[20261228结果](../../results/20261228/README.md)。本次修复不保证所有原密集工况通过或真实硬件安全。
