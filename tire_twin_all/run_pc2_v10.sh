#!/usr/bin/env bash
# PC2 (비전): ROS 2 비전 노드 실행.  사용법:  bash run_pc2_v10.sh [--show]
#   --show : OpenCV 창에 검출 결과 표시
# ROS 도메인 번호는 PC1 과 같아야 함 (기본 136):  ROS_DOMAIN_ID=번호 bash run_pc2_v10.sh
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DISTRO=${ROS_DISTRO:-jazzy}
if [ ! -f "/opt/ros/$DISTRO/setup.bash" ]; then
  echo "/opt/ros/$DISTRO/setup.bash 가 없습니다. ROS 2 Jazzy 를 설치하거나 ROS_DISTRO=<배포판> 으로 지정하세요."
  exit 1
fi
source "/opt/ros/$DISTRO/setup.bash"
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}
python3 -c "import cv2, numpy" 2>/dev/null || { echo "python3 에 opencv / numpy 가 없습니다:  sudo apt install python3-opencv python3-numpy"; exit 1; }
echo "ROS $DISTRO | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | RMW=$RMW_IMPLEMENTATION"
exec python3 "$HERE/tire_cell_v10/vision_node.py" "$@"
