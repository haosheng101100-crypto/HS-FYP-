# 关键失败日志摘录

仅摘录已有日志中的有限关键行，行号对应本机完整原始文件；原始完整日志及高频数据留本机。截取不代表完整事件或单因果证明。

## final18-20261224-140738-f-forest_hex20_dense-4ms-r1

本机原始文件：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.runs/missionA-final18-20261224-140738-f-forest_hex20_dense-4ms-r1-01-01/traj.log`

```text
451: [INFO] [1798092630.259551312] [fsm_node]:  -- [SUPER] SAFE-PREFIX: using 1.84 s of clear path and a 1.94 s stop.
456: [INFO] [1798092630.595179025] [fsm_node]:  -- [SUPER] SAFE-PREFIX: using 1.30 s of clear path and a 1.94 s stop.
474: [ERROR] [1798092631.678551491] [fsm_node]:  -- [SUPER] COMMITTED-BRAKE: no verified full stop, braking continuously (occupied sample in 0.47 s).
483: [ERROR] [1798092631.775800390] [fsm_node]:  -- [SUPER] COMMITTED-BRAKE: no verified full stop, braking continuously (occupied sample in 0.47 s).
510: [ERROR] [1798092632.124683486] [fsm_node]:  -- [SUPER] Path search failed with [NO_PATH], force return.
527: [ERROR] [1798092632.774232081] [fsm_node]:  -- [SUPER] Path search failed with [NO_PATH], force return.
```

## final18-20261224-140738-f-forest_rect14x10_dense-4ms-r3

本机原始文件：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.runs/missionA-final18-20261224-140738-f-forest_rect14x10_dense-4ms-r3-01-01/traj.log`

```text
454: [WARN] [1798093799.898578205] [fsm_node]:  -- [SUPER] BODY-CLEARANCE: blocked full trajectory at 1.48 s p=[-1.95,2.06,1.88], radius=0.25 m, grid=UNKNOWN.
455: [WARN] [1798093799.899361185] [fsm_node]:  -- [SUPER] in [PlanFromRest] GenerateExpTrajectory failed with FAILED.
459: [WARN] [1798093799.965752489] [fsm_node]:  -- [SUPER] in [PlanFromRest] GenerateExpTrajectory failed with FAILED.
505: [WARN] [1798093800.963807146] [fsm_node]:  -- [SUPER] BODY-CLEARANCE: blocked full trajectory at 1.47 s p=[-1.88,2.14,1.88], radius=0.25 m, grid=UNKNOWN.
```

## final18-20261224-140738-f-forest_rect14x10_dense-4ms-r1

本机原始文件：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.runs/missionA-final18-20261224-140738-f-forest_rect14x10_dense-4ms-r1-01-01/traj.log`

```text
532: [WARN] [1798093344.121336842] [fsm_node]:  -- [SUPER] Replan over time(0.14986681938171387 s) > limit(0.12 s)!!!! Return FAILED
537: [WARN] [1798093344.262181792] [fsm_node]:  -- [SUPER] Replan over time(0.14040660858154297 s) > limit(0.12 s)!!!! Return FAILED
826: [WARN] [1798093360.461588515] [fsm_node]:  -- [ExpOpt] Constraint violation: position 3.251, acceleration 0.185, angular rate 0.000, thrust 0.000
832: [WARN] [1798093360.557768231] [fsm_node]:  -- [ExpOpt] Constraint violation: position 771.802, acceleration 3011555.678, angular rate 0.000, thrust 0.000
```

## boundaryprobe-20261224-213747

本机原始文件：`/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.runs/missionA-boundaryprobe-20261224-213747-01-01/traj.log`

```text
434: [WARN] [1798119512.649487169] [fsm_node]:  -- [SUPER] Replan over time(0.2342674732208252 s) > limit(0.12 s)!!!! Return FAILED
439: [WARN] [1798119512.770177037] [fsm_node]:  -- [SUPER] Replan over time(0.12001442909240723 s) > limit(0.12 s)!!!! Return FAILED
464: [WARN] [1798119513.617665230] [fsm_node]:  -- [SUPER] BODY-CLEARANCE: blocked full trajectory at 2.22 s p=[-1.93,2.13,1.88], radius=0.25 m, grid=UNKNOWN.
498: [WARN] [1798119514.702392627] [fsm_node]:  -- [SUPER] BODY-CLEARANCE: blocked full trajectory at 2.22 s p=[-1.93,2.13,1.88], radius=0.25 m, grid=UNKNOWN.
```

## 原矩形2m/s第二次雷达异常

scans.csv中对应原始行：

```csv
t_start_us,cast_ms,points,reason,cast_cpu_ms
54800000,209.201,20000,ok,208.798
```

该帧离线重建未复现，根因未解决；不能由线程CPU时间直接证明全部因果。
