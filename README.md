# HS-FYP｜无人机移动平台降落研究

无人机如何预测移动平台的位置、选择下降时机，并在接触后保持稳定？本项目围绕这一问题记录着陆算法、机体与平台结构设计，以及避障建图和导航复现工作。

## 研究路线

按算法设计，平台预测（06）提供未来甲板状态，降落决策（07）比较可行时机，轨迹规划（05）负责生成与执行轨迹。结构设计（08–11）记录机载设备、起落架与停机平台的接口。避障建图和 M20 导航（12–13）分别记录各自的验证进度。

## 着陆规划、预测与决策

| 阶段 | 研究任务 | 代表成果与验证范围 |
| --- | --- | --- |
| [05](Stage5_Trajectory_Planning_Algorithm/README.md) | [移动平台着陆轨迹规划](Stage5_Trajectory_Planning_Algorithm/README.md) | 4 场落台，1 场安全退出，5 场均符合各自判据 |
| [06](Stage6_Platform_Prediction_Algorithm/README.md) | [车辆平台运动预测](Stage6_Platform_Prediction_Algorithm/README.md) | 匀速、变速各落台一次，预测中断时完成安全退出 |
| [07](Stage7_Landing_Decision_Algorithm/README.md) | [无人机择机降落决策](Stage7_Landing_Decision_Algorithm/README.md) | 已交付离线候选比较与约束重算，覆盖 16 项决策测试，在线闭环待验证 |

## 机体与停机平台结构

| 阶段 | 研究任务 | 代表成果与验证范围 |
| --- | --- | --- |
| [08](Stage8_Airframe_Structure_Modification/README.md) | [无人机机架支架改装](Stage8_Airframe_Structure_Modification/README.md) | 已核对孔轴、STEP 一致性和 STL 封闭性 |
| [09](Stage9_Upper_Enclosure_Structure/README.md) | [无人机上方防护罩设计](Stage9_Upper_Enclosure_Structure/README.md) | 已完成单实体、孔轴与 STEP 回读核对 |
| [10](Stage10_Landing_Gear_Structure/README.md) | [无人机起落架与停机平台接口](Stage10_Landing_Gear_Structure/README.md) | 脚架 30 个组件，整机 45 个组件，已核对装配引用与局部干涉 |
| [11](Stage11_Robot_Dog_Landing_Platform/README.md) | [机械狗背部无人机停机平台](Stage11_Robot_Dog_Landing_Platform/README.md) | 8 个 STL 均闭合且单连通，网格体积相对误差小于 0.2% |

## 环境感知与导航复现

| 阶段 | 研究任务 | 代表成果与验证范围 |
| --- | --- | --- |
| [12](Stage12_SUPER_LIO_Simulation/README.md) | [SUPER 避障仿真与 Super-LIO 建图](Stage12_SUPER_LIO_Simulation/README.md) | 小方阵 4/4 通过，0.45 m 包络在原密集地图为 0/18 |
| [13](Stage13_M20_Navigation_Reproduction/README.md) | [M20 导航系统复现](Stage13_M20_Navigation_Reproduction/README.md) · [新版复现准备](Stage13_M20_Navigation_Reproduction/general_m20_nav/README.md) · [Go2 步态与运动学](Stage13_M20_Navigation_Reproduction/go2_motion/README.md) | PC 激光雷达精简版完成闭环仿真。堵墙和点云中断停车通过，直角弯与绕柱均提前报告到达 |

## 版本与复现

- [第五阶段接续记录](Stage5_Trajectory_Planning_Algorithm/handoff/CURRENT_STATUS.md)保留规划基线。安全退出与实际落台分开统计。
- 第九阶段归档五拱罩，第十阶段整机采用四拱罩。第十阶段的双条吸合区属于接口设计，第十一阶段记录铝板与导向围栏的静态装配。
- 第十二阶段的板端仿真、主机仿真和实测建图分别记录。第十三阶段独立复现上游导航系统。
- [项目协作与文档规范](AGENTS.md)提供后续阶段的模板。各阶段页先列研究摘要与证据，再保留技术资料和版本记录。

## 归档说明

2026-12-29 整理后，第十二阶段只保留一份当前源码补丁、必要运行入口和简短结果。第五至九阶段的成套源码、验证、CAD与有效演示继续保留；第五阶段正式交付校验清单未变更。

后续同步以源码、必要配置、精简结论和有价值的图/演示为主。重复快照、逐轮日志和大批过程数据留在本机，确需定位时仅上传关键片段。失败保留必要结论与版本条件，避免重复上传整批过程。

第五阶段下载和校验方法见其README；各阶段本机路径、运行环境和验收范围以对应说明为准。

