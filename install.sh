#!/usr/bin/env bash
# Install only missing Debian packages. Never source or change the user's shell profile.
set -eo pipefail
cd "$(dirname -- "$0")"
check=0; yes=(); build=1; extra=0
for arg in "$@"; do
    case "$arg" in
        --check) check=1; build=0 ;;
        --yes) yes=(-y) ;;
        --no-build) build=0 ;;
        --render) extra=1 ;;
        -h|--help) echo 'bash install.sh [--check] [--yes] [--no-build] [--render]'; exit 0 ;;
        *) echo "未知选项 $arg" >&2; exit 2 ;;
    esac
done
stop() { echo "✗  $*" >&2; exit 1; }
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || stop "当前系统为 $PRETTY_NAME。仿真要求 Ubuntu 22.04。离线回放请打开 docs/index.html。"
[[ "$PWD" != *' '* ]] || stop '请把项目放在路径不含空格的目录下，例如 ~/WheelLeg-ROS2。'
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '请先安装 ROS 2 Humble Desktop，再运行此脚本。'
    echo 'https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html'
    exit 1
fi
export PATH=/usr/bin:/bin:/usr/sbin:/sbin:$PATH
packages=(build-essential cmake gazebo libgazebo-dev python3-colcon-common-extensions
  ros-humble-gazebo-dev ros-humble-gazebo-ros-pkgs ros-humble-navigation2
  ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-xacro
  ros-humble-robot-state-publisher ros-humble-cv-bridge ros-humble-rviz2
  ros-humble-rqt-graph graphviz python3-opencv python3-numpy python3-yaml
  python3-matplotlib python3-scipy python3-pil fonts-noto-cjk xdg-utils)
if ((extra)); then packages+=(python3-vtk9 ffmpeg); fi
missing=()
for package in "${packages[@]}"; do
    if [[ $(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null || :) != installed ]]; then
        missing+=("$package")
    fi
done
if ((${#missing[@]})); then
    printf '需安装 %s\n' "${missing[*]}"
    (( !check )) || stop '运行 bash install.sh 安装缺少的包。'
    admin=()
    if [[ $EUID != 0 ]]; then admin=(sudo); fi
    "${admin[@]}" apt-get update
    "${admin[@]}" apt-get install --no-remove "${yes[@]}" "${missing[@]}"
fi
source /opt/ros/humble/setup.bash
for cmd in colcon ros2 gzserver gzclient gz rviz2 dot rqt_graph; do
    command -v "$cmd" >/dev/null || stop "找不到 $cmd"
done
dpkg-query -W gazebo
python3 - "$extra" <<'PY'
import sys
import numpy, cv2, scipy, yaml, matplotlib, rclpy, cv_bridge, xacro, rqt_graph.ros_graph
from ament_index_python.packages import get_package_share_directory as share
for pkg in ('slam_toolbox','nav2_bringup','nav2_map_server','nav2_navfn_planner',
            'nav2_regulated_pure_pursuit_controller','nav2_velocity_smoother',
            'gazebo_ros','gazebo_plugins','robot_state_publisher'):
    share(pkg)
if not hasattr(cv2, 'aruco') or not hasattr(cv2.aruco,'detectMarkers'):
    raise SystemExit('需要带 aruco.detectMarkers 的 OpenCV。请检查 Python 环境，优先使用 Ubuntu 的 python3-opencv。')
if sys.argv[1] == '1': import vtk
print('✓  Python', sys.version.split()[0], '· OpenCV', cv2.__version__, '· ArUco · ROS 2 Humble')
PY
bash show_graph.sh --check
if [[ -z "$DISPLAY" ]]; then echo '提示：Gazebo 相机需要可用的 X11 或 XWayland 桌面。'; fi
if ((build)); then
    export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
    # Some ZIP extractors discard Unix permissions. ros2 run resolves
    # symlinks directly to these entry points in a symlink-install build.
    for entry in src/wheelleg_nav/scripts/{activate,mission,scan,scene,stereo}.py; do
        if [[ ! -x "$entry" ]]; then chmod u+x "$entry"; fi
    done
    colcon list
    colcon build --symlink-install --packages-up-to wheelleg_nav
    source install/setup.bash
    python3 -B -m unittest discover -s src/wheelleg_nav/test
    echo '✓  编译和测试完成。运行 bash demo.sh 选择实验。'
else
    echo '✓  依赖检查完成。'
fi
