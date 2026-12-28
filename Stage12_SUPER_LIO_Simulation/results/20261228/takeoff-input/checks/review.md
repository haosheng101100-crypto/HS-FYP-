# 独立静态复审：接地修复与 truth 边界观测

审查时间：2026-12-28。基线 `e3ff71b`；审查对象为 ROOT 当前未提交的接地 patch/setup 注册、truth_diagnostics/legacy 集成与测试、check_ground_kinematics。ROOT 为 `/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm`。只读检查源码与已有调查记录；没有修改生产文件、编译、执行测试或运行仿真。ArduPilot 仅用 `git show HEAD:...` 读取基线，没有触碰临时已应用补丁的工作区。

## 结论

接地修复的方向和浮点处理正确：NED 中 `position.z >= contact_ground_z` 表示接触/穿透；比较与赋值复用同一个原先已存在的 float 运算结果，避免 `hagl() <= 0` 与钳位表达式消减顺序不同的问题；没有引入新的正容差、速度阈值或修改原分类函数。原 `on_ground()` 的加速度限制、`was_on_ground` 与碰撞信息判断仍保留。默认关闭的 truth 观测不会安装 Probe/GC 回调，启用后是有界内存摘要并在退出时写文件，未更改 ROS 传输环境或评分。

未发现需要推翻接地代码修复的静态正确性错误。但目前仍有一项阻塞最终“接地行为回归已通过”的验收缺口，两项不阻塞后续已授权仿真的诊断完整性问题。修后航次尚未形成证据；既有三次原地面诊断 PASS 只能说明未复现 325ms，不能作为修后高度回归或空档根因证明。

## 阻塞最终验收

### [P2] 自动测试没有执行接地补丁，无法保护实际浮点修复与地面行为

位置：`tests/test_ground_kinematics.py:10-25`；被测修复 `sim/patches/ardupilot-ground-contact.patch:7-20`。

现有两项测试自行生成 Python 理想积分/1mm 钳位数据，再测试 `liftoff_consistency` 能否分辨。它们从不读取补丁或调用修后的接触逻辑；即使删除接地补丁、改反比较号、退回 `hagl()<=0`，两项测试也都仍会通过。初始值只有双精度 `.1`，因此尤其不能覆盖本次关键的 home=584m 时 `.0999755859375m` represented plane 与 HAGL 残差。

建议：在最终宣称回归完成前，增加依赖实际补丁代码/受约束测试缝的行为验证，并先证明旧条件失败、修后通过。至少覆盖 home=0/100/584、非零 ground offset；静止接触；微小向上速度或向上力第一步离地；向下穿透钳位且向下速度归零；高于接触面0.5mm时仍被 `on_ground()` 分类但不受几何钳位；接触时 NO_MOVEMENT 的 XY/姿态约束仍执行。仅再次测试检查器或复制补丁条件的独立公式，仍不能证明所编译生产补丁正确。既定修后可视化航次应另外验证真实 tap 的 hidden rise 与高度误差，不用原地面 PASS 替代。

此项阻塞最终验收与“测试已证明地面回归”的表述，不阻塞继续编译、补测试、执行已经授权的可视化复测。

## 非阻塞问题

### [P2] 未测量完整循环，仍存在可制造长接收/转发间隔的本地盲区

位置：`sim/legacy/truth_rx.py:620-658`，尤其 `643-649`；`sim/src/truth_diagnostics.py:98-130`。

目前分别包裹 recv/parse/stats/send/csv/publish/spin，未记录 whole-loop 或 remainder。CSV 行组装、decode、进度 `stats.report()` 与终端 `print(..., flush=True)` 均在观测区间之外。若进度输出背压或这些区间发生调度/GIL等待，input/fanout gap 可达到325ms，而所有已记录操作都很短。仅靠当前摘要，不能把这种情况与“上游生产者停发/接收线程离CPU”进一步区分。计划/只读调查明确要求的 whole-loop remainder 尚未完成。

建议：保留一个有界的整循环或相邻 receive-return→下一次 recv-start 时间段，并记录其 source_us、wall/thread CPU；嵌套阶段仍保持现有返回值与异常传播。若本轮不补，报告明确保留“truth 未包裹本地工作/调度”这一分支，不将“所有阶段短”解释为上游 SITL 停发证明。

### [P2] 收包边界和 fanout 失败缺必要字段，无法复原要求中的独立边界证据

位置：`sim/src/truth_diagnostics.py:103-118`；继承实现 `sim/src/imu_boundary_probe.py:61-75`；异常吞掉处 `sim/legacy/truth_rx.py:629-632`。

fanout 成功边界有 `(source_us, monotonic_ns, thread_cpu_ns, tid)`，但 raw input 仍复用传感器 Probe，只保留 `(source_us, monotonic_ns)`；top8 input gap 没有线程CPU或TID。`Probe.wrap` 的阶段摘要也不记录成功/失败/errno，fan_send 的 OSError 被原循环吞掉。虽然 send 阶段 calls 与 fanout count 的差值能提示失败数量，却不能知道哪个 source、什么 errno、失败何时发生，因此不能据此验证或排除 fanout socket 故障。现有 `test_failed_receive_and_send...` 只检查不制造成功边界，没有要求保留失败证据。

建议：truth 专属 input 边界补齐线程CPU/TID及 gap CPU；send 加总调用/成功/失败计数和有界的错误事件 `(source_us,start/end,errno)`，保持原异常行为不变。metadata 同时补实际 raw/fanout 端口、decimation、SO_RCVBUF（目前 `metadata` 只有继承环境和 maps），避免单靠启动脚本猜测连接配置。若不补，明确此轮只能观察成功send返回间隔，不能判定所有转发尝试均成功。

## 其他边界与建议

- `scripts/check_ground_kinematics.py:16-22` 是针对本次约1.23m/s旧故障的窄检查器，`up > .1` 会忽略长期小于0.1m/s的隐藏积分；它也只检查首次2mm离地之前。保留现有历史 RED 有价值，但不要将它称为一般性的全程位置/速度一致性证明。无需为本任务任意改变原评分。
- 同文件 `:16-20` 在发现 release 后先退出再检查 dt，release 那一步的时间跳变不会报 discontinuity。后续若将检查器用于独立连续性验收，应先校验每步有限性/时间连续性再处理 release；本次若另有完整tap连续性检查，可继续并列报告。
- 已有 raw/fanout 成功边界相互独立，top8 深拷贝和只在退出写文件的实现符合节约空间要求。检查器一次读入完整CSV只增加临时内存，不持久复制数据。
- 接地 patch 会使高于实际面但仍在1mm分类范围内的步骤跳过整个 ground_behavior block；这是本次正确物理离地的直接结果，应该通过上面的静止/下降/0.5mm行为验证证实，而不是悄悄把整块条件改回分类容差。

最终建议：修复实现可继续进入已授权的受控验证；最终合入/归档前补足真实补丁行为证据。325ms根因保持“未复现/未定位”，不可因三轮PASS认定消失。全部航次成败及关键摘要继续保留。
