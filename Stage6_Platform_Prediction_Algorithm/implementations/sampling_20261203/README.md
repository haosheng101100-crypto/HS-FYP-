# 第六阶段采样计算优化（2026-12-03）

本轮只修改 stage6/forecast.py。来源为 20261107 交付包的 source 快照，历史交付包与第七阶段基线保持原样；这里是一份可运行的优化源码副本，尚未替换 Linux 部署，也未重新执行 Gazebo 落台。

## 判断与改动

四模型结构和滤波参数暂不调整，当前证据不足以支持改变。可以明确改进的是采样中已经淘汰的候选仍被继续积分的问题。

候选超过四分之一仍存活时保留密集批量运算；其余情况下只推进存活候选。已违反任一检查的候选不会恢复，因而可以停止积分。仍按原候选编号生成全部过程噪声，保持随机种子、保留顺序、后续随机数流一致。不减少候选总数，不裁剪轨迹，不修改运动约束或输出结构。0.25 是本机运算路径的工程阈值，不是概率门限。

## 验证

新增测试检查全拒绝时不再调用积分，以及四模型、三档合法初始协方差下新旧输出逐项完全相等、后续随机数一致。旧版确实不能通过全拒绝零积分检查。三组完整回归结果见 verification/tests.json 和各组日志。

verification/benchmark_sampling.py 可复现本机采样微基准。每种输入交替运行新旧版 16 次，去掉前两次，报告中位数；每次依次计算四模式、各 240 候选、保留 12 条、2 秒与 50ms 输出间隔，包含 UKF 构造，不包含完整在线滤波、IPC、飞控及 Gazebo。

本轮测量 tight/moderate/broad 输入约快 4%/13%/2%，这些小差异受本机负载影响，不能当作稳定收益保证。全部初始候选无效时约快 19 倍，这主要证明退化输入不再浪费积分计算。详细原始中位数在 verification/benchmark.json。

这项修改改善计算开销，不声称提高预测精度、解决高动态误差或实现正常速度下的实时闭环。有限样本包络仍未取得概率覆盖保证。

## 运行

在本目录使用 Python 3.12 和 requirements-host-tests.txt 所列依赖：

```text
python -m unittest discover -s tests_core -v
python -m unittest discover -s tests -v
python -m unittest discover -s tests_legacy -v
python verification/benchmark_sampling.py
```

修改补丁保存在 verification/forecast.patch，旧版采样器保存在 verification/reference_forecast.py，仅用于回归与计时。

本次实际回归：核心 38 项、集成 17 项、历史 15 项全部通过，共 70 项。集成初次缺少 pymavlink，随后在 verification/deps 单独安装交付要求的 2.4.50 后通过；首次失败日志保留。复跑集成测试时需把该目录加入 PYTHONPATH，或自行安装依赖。

## GitHub 文件使用方式

本目录是 20261107 完整源码包的增量更新，不是独立项目。下载第六阶段 releases/Stage6_预测算法与原生闭环_20261107.zip 后，将本目录 stage6、tests_core、verification 中的同名文件复制到解压后的 source 目录，再按上述命令运行。verification/deps 不上传，依赖由原 requirements-host-tests.txt 安装。历史交付包保持原样。
