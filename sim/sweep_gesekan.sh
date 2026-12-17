#!/usr/bin/env bash
# Uji pilihan gesekan roda pada tes putar 360 derajat (chassis tidak diubah). Jalankan di VM:  bash sweep_gesekan.sh
# Hasil: sudut putar yang tercapai per varian. Gesekan sama ke semua arah -> robot tidak berputar.
cd "$(dirname "$0")" || exit 1
source /opt/ros/humble/setup.bash
export IGN_PARTITION=sweep ROS_DOMAIN_ID=44
mkdir -p sweep
for v in "iso1.0:1.0:--isotropic" "iso0.5:0.5:--isotropic" "iso0.3:0.3:--isotropic" "iso0.1:0.1:--isotropic" \
         "lat0.3:0.3:" "lat0.1:0.1:" "lat0.05:0.05:"; do
  IFS=: read -r nama mu flag <<< "$v"
  python3 buat_world.py --mu-lat "$mu" $flag --prefix "sweep/${nama}_" >/dev/null
  ign gazebo -r -s "sweep/${nama}_putar.sdf" >/dev/null 2>&1 &
  G=$!
  ros2 run ros_gz_bridge parameter_bridge \
    '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist' \
    '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry' \
    '/truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry' >/dev/null 2>&1 &
  B=$!
  python3 uji_gerak.py --test putar --out "sweep/$nama" >/dev/null 2>&1
  kill $G $B 2>/dev/null; pkill -f "ign gazebo -r -s sweep" 2>/dev/null; sleep 3
  echo "== $nama: $(grep truth "sweep/$nama/ringkasan_putar.csv" | cut -d, -f7,10 | sed 's/,/ derajat, z_cm /')"
done
