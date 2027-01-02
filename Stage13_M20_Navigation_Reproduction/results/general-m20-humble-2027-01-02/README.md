# Stage 13 · ROS 2 Humble 用户态构建

上游 wangfanxin/general_m20_nav 固定 40daf6d90f5e4f07dc82155fbe225b6ab4b0de09。Ubuntu 26.04 x86_64，micromamba 2.10.0，RoboStack Humble 和 conda-forge 共 594 个锁定包，复用已有 GCC 15.3 和 make。环境位于 /dev/shm，重启后需联网重建。不要把临时环境当作系统安装。未修改上游代码、算法或参数。

设置 MICROMAMBA_EXE 为 micromamba 路径、GENERAL_M20_SOURCE_DIR 为上游源码绝对路径、M20_TOOLCHAIN 为含 bin/gcc、bin/g++、bin/make 的工具链目录。脚本在本机有默认路径。请在可写目录运行，内存盘须允许执行并留有足够容量，本机容量约 12 GiB。

- bash start.sh python smoke.py 检查 Humble 下两个本机节点经 DDS 收发 PoseStamped。
- bash build.sh 在内存盘调用 colcon 构建 m20 和 scan_planner。关闭 BUILD_TESTING。CMake 最低策略版本设为 3.5。
- bash probe.sh 在本机独立 ROS 域短时探测节点。无传感器输入、无真机、无底盘接管。

官方脚本依赖 /opt/ros/humble/setup.bash。本方案单独验证用户态构建，未验证 Jammy 容器、原生 GPMP 优化器或完整导航闭环。Docker 权限与本方案相互独立。

## 实测与复现顺序

请依次执行 bash build.sh、bash fix.sh、bash probe.sh。完成后用 bash run.sh 进入已加载工作区的终端，或 bash run.sh ros2 pkg prefix scan_planner。重启后重新执行前三步。fix.sh 通过 pip 在内存盘装 patchelf 0.17.2.4，仅去除本次 install/lib 下构建产物的 RPATH，避免旧编译器前缀优先加载其他 ROS 和 Qt 库。运行时显式加入 Humble lib。

实测重启后按锁文件重建成功。首次构建缺 cv_bridge，补齐了依赖。安装中 GTK 工具曾遇到 expat 符号错误，安装完成后复跑返回 0。7 个包均完成构建，有 CMake 和编译器警告。原始启动曾缺动态库、Qt 符号冲突，未加载配置时规划器因 navi_mode 无效退出。修复后使用原版 planner.yaml、planner_m20.yaml 及 controllers.yaml，分别短时启动并在 ROS 图中发现两个节点，随后中断。规划器等待里程计和目标，控制器就绪。未发送运动指令。validation.txt 为复测摘录。
