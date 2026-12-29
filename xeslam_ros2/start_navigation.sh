#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Phan tich tham so: ho tro ca ./start_navigation.sh, ./start_navigation.sh ten_map, va ./start_navigation.sh use_ekf:=true
MAP_FILE="$DIR/maps/my_map.yaml"
EXTRA_ARGS=("$@")

if [ $# -gt 0 ] && [[ "$1" != *":="* ]]; then
  if [ -f "$1" ]; then
    MAP_FILE="$(realpath "$1")"
  elif [ -f "$DIR/maps/$1.yaml" ]; then
    MAP_FILE="$DIR/maps/$1.yaml"
  elif [ -f "$DIR/maps/$1" ]; then
    MAP_FILE="$DIR/maps/$1"
  else
    MAP_FILE="$1"
  fi
  EXTRA_ARGS=("${@:2}")
fi

if [ ! -f "$MAP_FILE" ]; then
  echo "[LỖI] Không tìm thấy file bản đồ: $MAP_FILE"
  echo "Hãy chạy ./start_mapping.sh quét phòng trước (đóng cửa sổ RViz2 bản đồ sẽ tự động lưu)!"
  exit 1
fi

# Don sach micro_ros_agent cu (neu bi treo ngam chiem cong UDP 8888)
pkill -f "micro_ros_agent udp4 --port 8888" 2>/dev/null || true

PC_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo "================================================================"
echo " [XESLAM] CHẠY TỰ HÀNH NAVIGATION (Nav2)"
echo " Bản đồ sử dụng     : $MAP_FILE"
echo " IP Ubuntu hiện tại : ${PC_IP:-unknown} (UDP Port 8888)"
echo "================================================================"

source /opt/ros/humble/setup.bash
if [ -f "$HOME/microros_ws/install/setup.bash" ]; then
  source "$HOME/microros_ws/install/setup.bash"
fi

exec ros2 launch "$DIR/launch/navigation.launch.py" map:="$MAP_FILE" "${EXTRA_ARGS[@]}"
