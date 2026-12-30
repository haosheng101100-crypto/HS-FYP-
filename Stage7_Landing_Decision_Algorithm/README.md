# 第 07 阶段｜无人机择机降落决策

[项目首页](../README.md) · [第 05 阶段](../Stage5_Trajectory_Planning_Algorithm/README.md) · [第 06 阶段](../Stage6_Platform_Prediction_Algorithm/README.md) · [Linux 交接](handoff/LINUX_HANDOFF.md)

已实现可运行的离线候选比较与多预测约束重算，提供截至 2026-12-03 的测试版本。本次于 2026-12-30 同步源码和交接资料。

## 1. 研究目标与范围

读取无人机状态和第六阶段平台预测，比较立即下降与等待后下降，调用第五阶段规划器生成共用轨迹。当前输出为离线建议，`runtime_authorized=false`。原平台基线为水平、固定高度的车辆甲板，在线闭环与机械狗六自由度适配待完成。

## 2. 方法与设计

1. 枚举等待时间 w 和下降用时 T，统一绝对时钟与预测有效期。
2. 准备段在运动限制内延续当前水平加速度，将末端位置、速度、加速度接到下降求解器。
3. 对同一条轨迹检查四个模式各 12 条、共 48 条预测，记录最差分支、时刻与物理余量。
4. 接触落区或脚底切向速度超限时，把最紧分支约束加回第五阶段，最多重算六轮，再用全部样本复核。
5. 通过者按 `轨迹代价 + 0.5*(w+T) + 2*(tc-tprev)^2` 排名，首次选择省略改期项。

准备段和甲板映射优化见[2026-12-03 核验](results/20261203/README.md)。旧五项加权保留在[历史方案](history/20261107_plan.md)，当前实现采用上述三项结构。系数与误差余量仍需按实际执行标定。

## 3. 成果与验证

| 对象或工况 | 结果 | 依据 |
| --- | --- | --- |
| 2026-11-18 相同网格 64 个候选的约束重算对照 | 受控速度变化样例通过数由 2 增至 8；原样预测低净空样例由 0 增至 1 | [摘要](results/20261118/README.md) |
| 原样预测、初始脚底净空 1.5 cm | 选立即下降，预计 0.35 s 接触；附加 0.005 m/s 测试余量后，最差切向速度为 0.04476 m/s | [摘要与条件](results/20261118/README.md) |
| 原样预测、初始脚底净空 4.7 cm | 进入重算的 8 个候选在该约束下均返回不可行 | [摘要](results/20261118/README.md) |
| 2026-12-03 版本准备段和缓存 | 覆盖 16 项不同的第七阶段测试；旧回归 36+17+15 项通过，分轮日志保留 | [核验](results/20261203/README.md) |
| 同批预测 300 次重复甲板映射 | 强制重建约 0.593 s，复用约 0.000660 s；两组四个候选状态一致，评分差在 1e-6 内 | [数据](results/20261203/optimization_20261203.json) |

上述为本机 Ubuntu 虚拟机、Python 3.10.12 下的离线计算。原样预测由合成观测送入实际第六阶段预测器得到。测试样例的低净空和余量数值仅对应实验条件，完整实时频率、物理接触、停转与实飞仍待验证。

## 4. 使用与复现

源码入口为 [implementations/offline_v0_2](implementations/offline_v0_2/README.md)，包含算法、三份测试、第五阶段接续补丁、工作区准备脚本和已测依赖清单。需要 Git、Python 3.10 及以上、venv 和 patch 工具。固定基底为[第六阶段 20261107 交付包](../Stage6_Platform_Prediction_Algorithm/releases/native_closed_loop_20261107.md)，准备脚本会校验其 SHA-256。

在仓库根目录执行，准备一个尚不存在的新工作区。

```bash
git pull --ff-only
python3 -m venv .venv-stage7
. .venv-stage7/bin/activate
pip install -r Stage7_Landing_Decision_Algorithm/implementations/offline_v0_2/requirements-tested-py310.txt
python Stage7_Landing_Decision_Algorithm/implementations/offline_v0_2/prepare_workspace.py \
  --baseline Stage6_Platform_Prediction_Algorithm/releases/Stage6_预测算法与原生闭环_20261107.zip \
  --dest work/stage7_offline_v0_2
cd work/stage7_offline_v0_2
python -m unittest discover -s tests_core -v
python -m unittest discover -s tests -v
python -m unittest discover -s tests_legacy -v
python -m unittest discover -s tests_stage7 -v
OPENBLAS_NUM_THREADS=1 python -m stage7.scenarios ../stage7_refined_cases.json --refine
OPENBLAS_NUM_THREADS=1 python benchmark_optimization.py ../stage7_optimization.json
```

若首次下载，先从项目首页克隆仓库再进入根目录。相应命令生成离线结果文件。其他 Python/依赖组合及目标机硬件性能由运行端复核。校验文件见 [DELIVERY_MANIFEST.json](DELIVERY_MANIFEST.json)。

## 5. 局限与后续工作

第一批完成原平面基线的在线决策、主动接近、准备高度、跟踪误差及恢复/退出联调。第二批适配机械狗平台位姿、速度、角速度、误差及真实几何，核对四脚接触与结构干涉。相对定位与狗端数据由第十三阶段对接，第七阶段定义输入契约及失效处理。

目前仍采用固定高度的接触时差模型、有限样本与离散检查。部署时需验证完整准备动作、实际首触地、延迟和取消下降所需余量。甲板单项缓存耗时不能代表整轮在线周期。切换 Linux 后按[问题清单和顺序](handoff/LINUX_HANDOFF.md)处理，回归通过与实际落台分别验收。
