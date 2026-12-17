#!/usr/bin/env bash
# Pakai: ./run.sh lurus|putar|lingkaran [opsi uji_gerak.py]
#   HEADLESS=1 ./run.sh lurus   -> tanpa jendela Gazebo
#   ./run.sh lingkaran --trials 5
test=${1:?pakai: ./run.sh lurus atau putar atau lingkaran}; shift
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash
# terpisah dari Gazebo/ROS lain yang mungkin sedang jalan
export IGN_PARTITION=${IGN_PARTITION:-uji_gerak} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
trap 'trap - EXIT INT TERM; kill 0' EXIT INT TERM
ign gazebo -r ${HEADLESS:+-s} "world_$test.sdf" &
GZ=$!
ros2 run ros_gz_bridge parameter_bridge \
  '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist' \
  '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry' \
  '/truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry' &
python3 uji_gerak.py --test "$test" --out hasil "$@"
[ -z "$HEADLESS" ] && echo "Selesai. Tutup jendela Gazebo untuk keluar." && wait $GZ
