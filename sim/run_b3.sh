#!/bin/bash
# Uji B3 di Gazebo: ./run_b3.sh   (HEADLESS=1 ./run_b3.sh untuk tanpa jendela)
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash
export IGN_PARTITION=${IGN_PARTITION:-uji_b3} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-43} DISPLAY=${DISPLAY:-:0}  # lidar (gpu_lidar) butuh layar, juga saat HEADLESS
trap 'trap - EXIT INT TERM; kill 0' EXIT INT TERM
ign gazebo -r ${HEADLESS:+-s} world_b3.sdf &
GZ=$!
ros2 run ros_gz_bridge parameter_bridge '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist' '/truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry' '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan' &
python3 b3_nav.py --out hasil_b3 "$@"
[ -z "$HEADLESS" ] && echo "Selesai. Tutup jendela Gazebo untuk keluar." && wait $GZ
