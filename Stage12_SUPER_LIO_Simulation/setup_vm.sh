#!/usr/bin/env bash
# HS-FYP Stage 12, Ubuntu 22.04 amd64, simulation only.
set -Ee -o pipefail
phase=preflight
trap 'echo "Stopped at $phase (line $LINENO). See $HOME/stage12-setup.log" >&2' ERR
if [[ $EUID == 0 ]]; then echo "Run as a normal user, not root."; exit 1; fi
. /etc/os-release
echo "$PRETTY_NAME $(uname -m)"
df -h "$HOME"
free -h
if [[ $ID != ubuntu || $VERSION_ID != 22.04 || $(uname -m) != x86_64 ]]; then
  echo "Expected Ubuntu 22.04 amd64. No changes made."; exit 1
fi
if [[ ${1:-} == --check-only ]]; then exit 0; fi
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV ROS_DISTRO AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_VERSION ROS_PACKAGE_PATH ARDUPILOT_ROOT WS_SUPER LIO_WS ARDUPILOT_REPO
export MODE=sim JOBS=2 CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 PYTHONNOUSERSITE=1
repo=https://github.com/wangfanxin/super_super_apm.git
pin=16d40cb63d73c996e641eca7b4d34a5b08f79c8b
dest="$HOME/super_super_apm_stage12"
if [[ -e "$dest" ]]; then
  if [[ ! -d "$dest/.git" || $(git -C "$dest" remote get-url origin) != "$repo" || $(git -C "$dest" rev-parse HEAD) != "$pin" ]]; then
    echo "Existing directory is not the pinned checkout. Preserved $dest"; exit 1
  fi
  if [[ -n $(git -C "$dest" status --porcelain) ]]; then echo "Preserved local changes in $dest"; exit 1; fi
fi
exec > >(tee "$HOME/stage12-setup.log") 2>&1
phase=dependencies
sudo -v
sudo apt-get update
sudo apt-get install -y --no-remove ca-certificates curl git software-properties-common
if ! apt-cache show python3-venv >/dev/null 2>&1; then sudo add-apt-repository -y universe; fi
if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
  phase=ros-source
  tmp=$(mktemp -d)
  curl -fsSL --retry 3 https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb -o "$tmp/ros2.deb"
  echo "110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76  $tmp/ros2.deb" | sha256sum -c -
  sudo dpkg -i "$tmp/ros2.deb"
  sudo apt-get update
fi
phase=ros-packages
sudo apt-get install -y --no-remove ros-humble-ros-base ros-humble-pcl-ros ros-humble-pcl-conversions \
  ros-humble-ament-cmake-auto ros-humble-rosbag2-storage-default-plugins build-essential cmake make \
  pkg-config python3-venv python3-colcon-common-extensions libeigen3-dev libpcl-dev libyaml-cpp-dev \
  libgoogle-glog-dev libgflags-dev libdw-dev python3-dev python3-empy python3-future python3-lxml python3-pexpect python3-serial
phase=source
if [[ ! -e "$dest" ]]; then
  stage=$(mktemp -d "$HOME/.stage12-source.XXXXXX")
  git init -q "$stage"
  git -C "$stage" remote add origin "$repo"
  git -C "$stage" fetch --depth 1 origin "$pin"
  git -C "$stage" checkout --detach "$pin"
  mv -T -n "$stage" "$dest"
fi
cd "$dest"
test "$(git rev-parse HEAD)" = "$pin"
phase=python
source /opt/ros/humble/setup.bash
python3 -m venv --system-site-packages .build/venv
source .build/venv/bin/activate
python3 -m pip install -r requirements.txt
phase=build
make deploy MODE=sim
phase=verify
make verify MODE=sim
make check MODE=sim
bash scripts/check_static.sh
echo "STAGE12_SETUP_OK | $dest | no flight started"
