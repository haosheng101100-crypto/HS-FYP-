ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export E="${M20_ROS_PREFIX:-${CONDA_PREFIX:-}}"
if [[ -z "$E" || ! -f "$E/setup.bash" ]]; then
    echo "Set M20_ROS_PREFIX to the RoboStack Jazzy environment." >&2
    return 1
fi
export ROOT
mkdir -p "$ROOT/state"
export CONDA_PREFIX="$E" PATH="$E/bin:$PATH" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$ROOT/state/ros" COLCON_HOME="$ROOT/state/colcon" MPLCONFIGDIR="$ROOT/state/mpl" XDG_CACHE_HOME="$ROOT/state/cache"
unset ROS_DISTRO AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source "$E/setup.bash" || return 1
export AMENT_PREFIX_PATH="$E" CMAKE_PREFIX_PATH="$E" LD_LIBRARY_PATH="$E/lib" PKG_CONFIG_PATH="$E/lib/pkgconfig"
export CC=$E/bin/x86_64-conda-linux-gnu-gcc CXX=$E/bin/x86_64-conda-linux-gnu-g++
export ROS_DOMAIN_ID=183 ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 OPENBLAS_NUM_THREADS=1
cd "$ROOT/m20"
export CMAKE_PREFIX_PATH="$ROOT/compat:$E"
D=$ROOT/deps
if [[ -f "$D/.ready" ]]; then
 export CMAKE_PREFIX_PATH="$D:$CMAKE_PREFIX_PATH" AMENT_PREFIX_PATH="$D:$E"
 export PYTHONPATH="$D/lib/python3.12/site-packages:${PYTHONPATH:-}" LD_LIBRARY_PATH="$D/lib:$E/lib"
 export PKG_CONFIG_PATH="$D/lib/pkgconfig:$PKG_CONFIG_PATH"
fi
