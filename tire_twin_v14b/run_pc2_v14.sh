#!/usr/bin/env bash
# PC2 (비전): v14 비전 노드 실행.  사용법:  bash run_pc2_v14.sh [--show] [--opencv] [--fallback]
#   기본   : YOLO 인식 (휠 = YOLO A안, 허브 = YOLO+기하 B안, 3D 계산은 기존 그대로). ~/yolo_env 의 파이썬으로 실행
#            다른 가상환경이면 YOLO_PY=/경로/python bash run_pc2_v14.sh
#   --show    : 창에 검출 결과 표시
#   --opencv  : 예전 방식 (OpenCV 인식만, YOLO 환경 없이 시스템 python3 로 실행)
#   --fallback: YOLO 가 못 찾은 촬영만 OpenCV 로 다시 계산 (기본 끔)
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
PY="${YOLO_PY:-$HOME/yolo_env/bin/python}"
DET=yolo
ARGS=()
for a in "$@"; do
  case "$a" in
    --opencv) DET=opencv; PY=python3 ;;
    --yolo) ;;                                   # 예전 사용법 호환 (이제 기본)
    *) ARGS+=("$a") ;;
  esac
done
if [ "$DET" = yolo ] && [ ! -x "$PY" ]; then
  echo "YOLO 용 파이썬을 찾지 못했습니다: $PY"
  echo "  설치: tire_twin_v14/tire_cell_v14/yolo/README_YOLO.md 의 '3. 학습' 설치 부분 (~/yolo_env)"
  echo "  다른 위치면: YOLO_PY=/경로/python bash run_pc2_v14.sh"
  echo "  예전 OpenCV 로 돌리려면: bash run_pc2_v14.sh --opencv"
  exit 1
fi
echo "detector: $DET ($PY)"
exec "$PY" "$HERE/tire_cell_v14/vision_node.py" --detector "$DET" "${ARGS[@]}"
