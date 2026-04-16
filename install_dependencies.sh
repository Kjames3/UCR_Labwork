#!/bin/bash
# install_dependencies.sh
# Installs all system and Python dependencies for the ros2_kortex_ws workspace.
# Assumes ROS2 Humble base and dev tools are already installed.
# Run from any directory: bash ~/workspace/ros2_kortex_ws/install_dependencies.sh

set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "============================================================"
echo "  ros2_kortex_ws dependency installer"
echo "  Workspace: $WS_DIR"
echo "============================================================"

# ---------------------------------------------------------------------------
# 0. Sanity check
# ---------------------------------------------------------------------------
if ! command -v ros2 &>/dev/null; then
    echo "[ERROR] ros2 not found. Source ROS2 Humble first:"
    echo "  source /opt/ros/humble/setup.bash"
    exit 1
fi

source /opt/ros/humble/setup.bash

# ---------------------------------------------------------------------------
# 1. Ensure pip3 is available
# ---------------------------------------------------------------------------
echo ""
echo "[0/5] Ensuring pip3 is installed..."
echo "------------------------------------------------------------"
sudo apt-get install -y python3-pip

echo ""
echo "[1/5] Installing apt packages..."
echo "------------------------------------------------------------"
sudo apt-get update

# --- MoveIt 2 (fixes 'No module named moveit_configs_utils') ---
sudo apt-get install -y \
    ros-humble-moveit \
    ros-humble-moveit-setup-assistant \
    ros-humble-moveit-visual-tools \
    ros-humble-moveit-ros-perception

# --- RViz2 ---
sudo apt-get install -y \
    ros-humble-rviz2 \
    ros-humble-rviz-visual-tools \
    ros-humble-rviz-common \
    ros-humble-rviz-default-plugins

# --- Gazebo (Classic) + ros2_control integration ---
sudo apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control

# --- Core ROS2 utilities ---
sudo apt-get install -y \
    ros-humble-xacro \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-robot-state-publisher \
    ros-humble-tf2-ros \
    ros-humble-tf2-tools \
    ros-humble-tf2-eigen \
    ros-humble-tf2-geometry-msgs \
    ros-humble-tf2-sensor-msgs

# --- Vision / camera support ---
sudo apt-get install -y \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-image-geometry \
    ros-humble-camera-info-manager \
    ros-humble-camera-calibration-parsers \
    ros-humble-vision-msgs \
    python3-opencv \
    libopencv-dev

# --- GStreamer (kinova_vision camera streaming) ---
sudo apt-get install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-tools \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-libav

# --- rclcpp / rclpy extras ---
sudo apt-get install -y \
    ros-humble-rclcpp-components \
    ros-humble-rclcpp-lifecycle \
    ros-humble-std-srvs \
    ros-humble-geometry-msgs \
    ros-humble-sensor-msgs \
    ros-humble-visualization-msgs \
    ros-humble-message-filters \
    ros-humble-lifecycle-msgs

# --- rqt plugins ---
sudo apt-get install -y \
    ros-humble-rqt \
    ros-humble-rqt-gui \
    ros-humble-rqt-gui-py \
    python3-pyqt5 \
    qtbase5-dev \
    libqt5core5a \
    libqt5gui5 \
    libqt5widgets5

# --- Eigen, Boost, misc build deps ---
sudo apt-get install -y \
    libeigen3-dev \
    libboost-all-dev \
    libusb-1.0-0-dev \
    cmake \
    ninja-build

# --- Python Qt binding (easy_handeye2) ---
sudo apt-get install -y \
    ros-humble-python-qt-binding

echo ""
echo "[2/5] Setting up rosdep..."
echo "------------------------------------------------------------"
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

echo ""
echo "[3/5] Running rosdep install for all workspace packages..."
echo "  (--ignore-src skips packages that exist in src/)"
echo "------------------------------------------------------------"
cd "$WS_DIR"
rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro humble \
    -r -y \
    --skip-keys "depthai depthai-core python-transforms3d-pip"

echo ""
echo "[4/5] Installing Python pip packages..."
echo "------------------------------------------------------------"

# transforms3d — required by easy_handeye2 (rosdep key python-transforms3d-pip)
pip3 install --user transforms3d

# open3d — required by aruco_pose_estimation
# Use the CPU-only build; the GPU version requires CUDA and a compatible wheel
pip3 install --user open3d

# ultralytics — required by yolo_ros at runtime
pip3 install --user ultralytics

# pymoveit2 has no extra pip deps beyond rclpy, but numpy is always useful
pip3 install --user numpy

echo ""
echo "[5/5] DepthAI note..."
echo "------------------------------------------------------------"
echo "  The workspace includes depthai-core (C++ library) and depthai-ros"
echo "  as source packages — they will be compiled during colcon build."
echo "  If the build fails for depthai, install these extra libs:"
echo "    sudo apt-get install -y libusb-1.0-0-dev libopencv-dev"
echo "  and optionally add udev rules for the OAK camera USB:"
echo "    echo 'SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"03e7\", MODE=\"0666\"' | sudo tee /etc/udev/rules.d/80-movidius.rules"
echo "    sudo udevadm control --reload-rules && sudo udevadm trigger"

echo ""
echo "============================================================"
echo "  All dependencies installed successfully."
echo ""
echo "  Next steps:"
echo ""
echo "  1. Build the workspace:"
echo "       cd $WS_DIR"
echo "       colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"
echo ""
echo "  2. Source the workspace (add to ~/.bashrc to make permanent):"
echo "       echo \"source $WS_DIR/install/setup.bash\" >> ~/.bashrc"
echo "       source $WS_DIR/install/setup.bash"
echo ""
echo "  3. Launch the robot:"
echo "       ros2 launch kinova_gen3_7dof_robotiq_2f_140_moveit_config robot.launch.py \\"
echo "           robot_ip:=192.168.1.10 use_fake_hardware:=false"
echo "============================================================"
