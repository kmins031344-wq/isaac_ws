#!/usr/bin/env bash
# PC1 (Isaac Sim): v10 물리 실행.  사용법:  bash run_pc1_v10.sh [run_v10.py 옵션...]
#   예) bash run_pc1_v10.sh --car grandeur_gn7 --exit
#       bash run_pc1_v10.sh --car k5_dl3 --headless --exit --stream off
# Isaac Sim 설치 위치가 ~/isaacsim 이 아니면:   ISAACSIM_PATH=/경로/isaacsim bash run_pc1_v10.sh ...
# ROS 도메인 번호는 PC2 와 같아야 함 (기본 136):  ROS_DOMAIN_ID=번호 bash run_pc1_v10.sh ...
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for d in "$ISAACSIM_PATH" "$HOME/isaacsim" "$HOME/isaac-sim" "$HOME/IsaacSim" "/isaac-sim" "/opt/isaacsim"; do
  if [ -n "$d" ] && [ -x "$d/python.sh" ]; then ISAAC="$d"; break; fi
done
if [ -z "$ISAAC" ]; then
  echo "Isaac Sim 의 python.sh 를 찾지 못했습니다.  ISAACSIM_PATH=/경로/isaacsim bash run_pc1_v10.sh"
  exit 1
fi
# 시스템 ROS 2 환경이 source 돼 있으면 Isaac 내장 ROS 2(Jazzy) 와 섞여서 브리지가 깨지므로 지움
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}
export LD_LIBRARY_PATH="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export TIRE_V10_DIR="$HERE/tire_cell_v10"
echo "Isaac Sim: $ISAAC | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | $TIRE_V10_DIR"
cd "$ISAAC" && exec ./python.sh "$HERE/tire_cell_v10/run_v10.py" "$@"
