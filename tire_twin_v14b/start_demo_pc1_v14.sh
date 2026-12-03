#!/usr/bin/env bash
# PC1 시연용 한 번에 켜기:  bash start_demo_pc1_v14.sh
#   Isaac Sim 창 -> 작업 장면(그랜저, 작업 시작 대기) -> PC2 웹 서버와 ROS 2 연결까지 자동.
#   웹 서버·비전 노드는 PC2 에서:  bash start_pc2_v14.sh   (브라우저: http://<PC2 주소>:8014)
#   예전처럼 PC1 에서 웹까지 띄우려면:  TIRE_WEB_LOCAL=1 bash start_demo_pc1_v14.sh
#   (창만 띄우려면 start_isaac_gui_pc1_v14.sh)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$HERE/start_isaac_gui_pc1_v14.sh" --exec "$HERE/tire_cell_v14/autostart_v14.py" "$@"
