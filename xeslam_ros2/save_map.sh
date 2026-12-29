#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP_NAME="${1:-my_map}"
mkdir -p "$DIR/maps"
source /opt/ros/humble/setup.bash
echo "Dang luu ban do vao: $DIR/maps/$MAP_NAME (.yaml + .pgm)..."
ros2 run nav2_map_server map_saver_cli -f "$DIR/maps/$MAP_NAME"
echo "Luu ban do THANH CONG!"

