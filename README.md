# HS-FYP：无人机移动平台降落研究

按阶段保存算法、必要复现资料和实际成果。日常从下表进入对应阶段，不把全部过程日志堆在首页。

| 阶段 | 内容与入口 |
|---|---|
| [第五阶段：轨迹规划](Stage5_Trajectory_Planning_Algorithm/README.md) | 着陆规划源码、配置、测试、场景；[当前接续](Stage5_Trajectory_Planning_Algorithm/handoff/CURRENT_STATUS.md)与已交付演示 |
| [第六阶段：平台预测](Stage6_Platform_Prediction_Algorithm/README.md) | UKF/IMM预测、甲板映射、选定原生闭环及预测演示 |
| [第七阶段：降落决策](Stage7_Landing_Decision_Algorithm/README.md) | 算法流程与实施规划，尚非完成的代码/仿真验收 |
| [第八阶段：机架改装](Stage8_Airframe_Structure_Modification/README.md) | 当前支架CAD成果包与核对 |
| [第九阶段：上罩结构](Stage9_Upper_Enclosure_Structure/README.md) | 当前SolidWorks/STEP模型、效果图及几何核对 |
| [第十二阶段：避障仿真](Stage12_SUPER_LIO_Simulation/README.md) | 当前源码修复、运行入口、结果摘要和未完成项 |
| [第十三阶段：M20 导航复现](Stage13_M20_Navigation_Reproduction/README.md) | 固定上游源码、部署接续与复现记录；目标系统待定，尚未编译运行 |

第十二阶段目前小方阵修后4/4通过；当前0.45米repair包络在原密集地图18轮任务均未通过，不能称完整工况已跑通。具体配置边界见阶段页。

2026-12-29整理后，第十二阶段只保留一份当前源码补丁、必要运行入口和简短结果。第五至九阶段的成套源码、验证、CAD与有效演示继续保留；第五阶段正式交付校验清单未变更。

后续同步以源码、必要配置、精简结论和有价值的图/演示为主。重复快照、逐轮日志和大批过程数据留在本机，确需定位时仅上传关键片段。失败保留必要结论与版本条件，避免重复上传整批过程。

第五阶段下载和校验方法见其README；各阶段本机路径、运行环境和验收范围以对应说明为准。
