#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Don sach micro_ros_agent cu (neu bi treo ngam chiem cong UDP 8888)
pkill -f "micro_ros_agent udp4 --port 8888" 2>/dev/null || true

PC_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo "================================================================"
echo " [XESLAM] CHAY TAO BAN DO SLAM (Tự động lưu map khi đóng RViz2)"
echo " IP Ubuntu hiện tại : ${PC_IP:-unknown} (UDP Port 8888)"
echo " (Nếu đổi Wi-Fi, kiểm tra Ubuntu Agent IP trên Web của ESP32)"
echo "================================================================"

source /opt/ros/humble/setup.bash
if [ -f "$HOME/microros_ws/install/setup.bash" ]; then
  source "$HOME/microros_ws/install/setup.bash"
fi

exec ros2 launch "$DIR/launch/mapping.launch.py" "$@"
