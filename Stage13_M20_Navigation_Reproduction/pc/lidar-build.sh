#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/env.sh"
python ../verify.py
source install/local_setup.bash
mkdir -p ../lidar/src
cd ../lidar
if [ ! -f .prepared ]; then
cp -r ../m20/src/planner/{plan_env,path_searching,bspline_opt,traj_utils,plan_manage} src/
python - <<'PY'
from pathlib import Path
p=Path("src/plan_env")
h=p/'include/plan_env/grid_map.h'
s=h.read_text()
h.write_text((s[:s.index('#if __has_include(<cv_bridge')]+'#include <stdexcept>\n'+s[s.index('#include <cmath>'):]).replace('  cv::Mat depth_image_;',''))
c=p/'src/grid_map.cpp'
s=c.read_text()
for start,end in [('void GridMap::projectDepthImage()', 'void GridMap::recheckFrontRays()'),('void GridMap::depthPoseCallback(', 'void GridMap::sensorPoseCallback('),('if (mp_.sensor_type_ == "depth")','else if (mp_.sensor_type_ == "lidar")')]:
 a=s.index('{',s.index(start)); b=s.index(end,a)
 s=s[:a]+'{ throw std::logic_error("LiDAR-only PC build: depth camera unavailable"); }\n'+s[b:]
c.write_text(s)
m=p/'CMakeLists.txt'
m.write_text(m.read_text().replace('find_package(cv_bridge REQUIRED)','').replace('find_package(OpenCV REQUIRED)','').replace('cv_bridge ','').replace('${OpenCV_INCLUDE_DIRS}','').replace('${OpenCV_LIBS}',''))
PY
touch .prepared
fi
exec bash "$ROOT/pc-build.sh"
