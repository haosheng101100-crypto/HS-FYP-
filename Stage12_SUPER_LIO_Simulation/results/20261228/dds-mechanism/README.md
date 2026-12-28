# DDS IMU root-cause evidence, 2026-12-27

No ROOT production files were changed. No SITL/RViz, package installation, sysctl, system permission, or network setting changes. All ROS tests used domain180..200 and only own child processes. The original340ms ROS event remains unproven.

## What is proven

Exact Fast DDS v2.14.7 internal header component, linked against the installed2.14.7 library, genuinely reproduced a339.305ms `SharedMemGlobal::open_port` operation. Parent strace captured an actual333ms `clock_nanosleep`, measured333.226ms. The symbolized chain is `sleep_for -> SharedMemGlobal::Port::healthy_check -> open_port_internal -> open_port -> main`.

This component creates a unique `ddsdiag<PID>` SharedMemGlobal namespace and its own high port; no ROS participant is created. A normal real listener and the actual component watchdog produce the counter-check condition. There is no injected fault sleep. The10ms condition-variable pacing only determines when the next open is attempted. The333ms sleep is unmodified upstream component code. This demonstrates the mechanism, not that the historical Publisher was blocked there; it does not establish the historical lock owner or rule out scheduler delay.

See `component.summary.json`, `component.events.jsonl`, `component.native-stack.txt`. Exact selected upstream headers and their hashes are retained; the rebuildable3MB executable was removed. Rebuild with `bash build_component.sh`, then run `timeout 10s strace -f -ttt -T -k -e trace=clock_nanosleep,nanosleep ./component_probe`.

## Real ROS trials and negative evidence

Each completed ROS trial published400 actual sensor_msgs/Imu messages with BEST_EFFORT/KEEP_LAST10 QoS. No333ms publish interval was captured. Normal, whole-subscriber SIGSTOP, and own SHM-listener ptrace stops were tried. One six-subscriber trial failed its exact-match precondition and is recorded separately (`default-paused-d196.summary.json`); its lack of publication result is not a passing run. The first domain194 summary was superseded by domain195 while the harness was being developed; the retained `default-paused.summary.json` is domain195.

Default SHM fault experiments were stopped when mappings included generic `fastrtps_port7000/7001` in addition to domain-specific ports. Domain separation alone does not prove exclusive SHM-file isolation. No DDS file was manually edited or deleted, and only own processes/threads were signaled. The harness now refuses default SHM mode. Use the private-namespace component mechanism instead.

The100ms native sleeps seen in ROS traces were in exit handlers, outside the publish loop. They are not the333ms mechanism and are not evidence of publish stalls. Repeated copies of those stacks were removed; their summary counts remain.

## Local reversible UDP candidate and actual compatibility

The `udp_only.xml` profile supplies only UDPv4 on127.0.0.1 and disables built-in transports. In the sensor process only, before rclpy init, set:

```
FASTRTPS_DEFAULT_PROFILES_FILE=/absolute/path/to/udp_only.xml
ROS_LOCALHOST_ONLY=0
ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
```

Keep other nodes on their existing LOCALHOST configuration. `rmw_fastrtps8.4.4` explicitly appends SHM+UDP in LOCALHOST discovery mode; XML `useBuiltinTransports=false` alone does not disable that appended SHM. Therefore all the listed process-local settings matter. The UDP interface whitelist prevents traffic beyond loopback despite SYSTEM_DEFAULT discovery mode.

Domain182 mixed test used this UDP-only ASYNCHRONOUS publisher against an unchanged LOCALHOST subscriber.400/400 messages were received; maximum publish-call duration0.980641ms; no publish call exceeded50ms. The publisher's mappings contained only lttng shared mappings, no `fastrtps_` mapping. See `udp-mixed-normal-d182.summary.json`. Domain180 separately verified synchronous UDP-only matching and publication, but was before receive-count reporting was added.

Rerun from this directory:

```
python3 run_bench.py --domain 182 --transport udp --subscriber-default-localhost --publication-mode ASYNCHRONOUS
```

The runner checks exact own subscriber count, uses its parent strace (ptrace_scope1 compatible), caps temporary trace files at2MiB, keeps at most two slow native stacks per new run and top-eight publish events, removes full temporary traces, and terminates only its own children. Before claiming a deployed transport change works, verify actual receive counts/source stamps, publisher mappings have no `fastrtps_`, actual subscriber compatibility, cloud payload throughput, and full flight gates. This IMU-only short test does not prove point-cloud throughput or flight safety and does not establish a final root-cause fix.

## Sources and limits

- [rclpy7.1.12 publisher.cpp](https://raw.githubusercontent.com/ros2/rclpy/7.1.12/rclpy/src/rclpy/publisher.cpp): publish retains GIL across rcl_publish. A blocking native publish can prevent reader Python progress.
- [Fast DDS2.14.7 SharedMemGlobal.hpp](https://raw.githubusercontent.com/eProsima/Fast-DDS/v2.14.7/src/cpp/rtps/transport/shared_mem/SharedMemGlobal.hpp): health-check interval is healthy_check_timeout_ms/3, default1000ms ->333ms.
- Fast DDS2.14.7 `DataWriterImpl.cpp` and `FlowControllerImpl.hpp`: this installed build's HAVE_STRICT_REALTIME=0 permits blocking writer/locator locks. Async still acquires writer locks.
- [rmw_fastrtps8.4.4 participant.cpp](https://raw.githubusercontent.com/ros2/rmw_fastrtps/8.4.4/rmw_fastrtps_shared_cpp/src/participant.cpp): LOCALHOST discovery appends SHM transport.

Current perf_event_paranoid4, sched_schedstats0, task_delayacct0, restricted tracefs prevent an ordinary-user exact runqueue trace. `/proc` state samples cannot be reported as exact runqueue duration. No scheduler/security settings were changed.
