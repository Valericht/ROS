#!/usr/bin/env bash
# R-R1 Fase 0: siapkan Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy). Jalankan sebagai user biasa dengan sudo.
set -euo pipefail
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || { echo "PERINGATAN: Ubuntu $VERSION_ID, yang diuji 24.04 (Jazzy)"; }
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy belum terpasang: ikuti https://docs.ros.org/en/jazzy/Installation.html"; exit 1; }

sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller ros-jazzy-nav2-collision-monitor \
  ros-jazzy-robot-localization ros-jazzy-apriltag-ros ros-jazzy-camera-ros ros-jazzy-v4l2-camera \
  ros-jazzy-cv-bridge ros-jazzy-vision-msgs ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-diagnostic-msgs ros-jazzy-tf2-ros-py ros-jazzy-rosbag2 \
  python3-serial python3-opencv python3-numpy python3-yaml python3-colcon-common-extensions python3-rosdep

sudo usermod -aG dialout "$USER"
sudo install -m 644 "$(dirname "$0")/../udev/99-omni-esp.rules" /etc/udev/rules.d/99-omni-esp.rules
sudo udevadm control --reload-rules && sudo udevadm trigger

echo "== pemeriksaan =="
[ -e /dev/omni_esp ] && echo "OK /dev/omni_esp -> $(readlink -f /dev/omni_esp)" || echo "BELUM ada /dev/omni_esp (colok ESP32 / sesuaikan aturan udev)"
command -v rpicam-hello >/dev/null && rpicam-hello --list-cameras || echo "rpicam-apps tidak ada / kamera CSI belum terdeteksi (coba driver v4l2_camera untuk USB)"
source /opt/ros/jazzy/setup.bash
ros2 doctor --report | head -40 || true
echo "Selanjutnya: colcon build --symlink-install; lalu ros2 run omni_bringup phase0_monitor --minutes 30"
echo "Keluar-masuk (logout/login) agar grup dialout berlaku."
