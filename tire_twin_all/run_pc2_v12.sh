#!/usr/bin/env bash
# PC2 (비전): v12 비전 노드 실행.  사용법:  bash run_pc2_v12.sh [--show]
#   --show : OpenCV 창에 검출 결과 표시
# ROS 도메인 번호는 PC1 과 같아야 함 (기본 136):  ROS_DOMAIN_ID=번호 bash run_pc2_v12.sh
# v12 에서는 PC1(Isaac) 이 비전을 직접 계산하지 않으므로, 이 노드가 꺼져 있으면 PC1 로봇이 기다립니다. PC1 보다 먼저 켜세요.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy 를 찾지 못했습니다 (/opt/ros/jazzy/setup.bash)"
  exit 1
fi
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}
echo "PC2 vision node v12 | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | $HERE/tire_cell_v12/vision_node.py"
exec python3 "$HERE/tire_cell_v12/vision_node.py" "$@"
