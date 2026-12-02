#!/usr/bin/env bash
# PC2 (비전): v14 비전 노드 실행.  사용법:  bash run_pc2_v14.sh [--show] [--yolo]
#   --show : OpenCV 창에 검출 결과 표시
#   --yolo : YOLO 인식 (휠 = YOLO A안, 허브 = YOLO+기하 B안, 3D 계산은 기존 그대로). ~/yolo_env 의 파이썬으로 실행
#            --fallback 을 같이 주면 YOLO 가 못 찾은 촬영만 OpenCV 로 다시 계산
#            다른 가상환경이면 YOLO_PY=/경로/python bash run_pc2_v14.sh --yolo
# ROS 도메인 번호는 PC1 과 같아야 함 (기본 136):  ROS_DOMAIN_ID=번호 bash run_pc2_v14.sh
# v14 에서는 PC1(Isaac) 이 비전을 직접 계산하지 않으므로, 이 노드가 꺼져 있으면 PC1 로봇이 기다립니다. PC1 보다 먼저 켜세요.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy 를 찾지 못했습니다 (/opt/ros/jazzy/setup.bash)"
  exit 1
fi
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}
echo "PC2 vision node v14 | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | $HERE/tire_cell_v14/vision_node.py"
PY=python3
ARGS=()
for a in "$@"; do
  if [ "$a" = "--yolo" ]; then
    PY="${YOLO_PY:-$HOME/yolo_env/bin/python}"
    ARGS+=("--detector" "yolo")
  else
    ARGS+=("$a")
  fi
done
if [ "$PY" != "python3" ] && [ ! -x "$PY" ]; then
  echo "YOLO 용 파이썬을 찾지 못했습니다: $PY  (YOLO_PY=/경로/python 으로 지정)"
  exit 1
fi
echo "detector: $([ "$PY" = python3 ] && echo opencv || echo "yolo ($PY)")"
exec "$PY" "$HERE/tire_cell_v14/vision_node.py" "${ARGS[@]}"
