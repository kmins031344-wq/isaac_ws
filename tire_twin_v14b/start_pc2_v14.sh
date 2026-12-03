#!/usr/bin/env bash
# PC2 한 번에 켜기:  bash start_pc2_v14.sh  [--show] [--opencv]
#   1) 비전 노드 (run_pc2_v14.sh 와 같음)
#   2) 웹 서버 (web_pc2_v14.py, 이 PC :8014) - PC1 Isaac 과는 ROS 2 로만 주고받음
#   3) 이 PC 브라우저로 http://localhost:8014 엶 (PC1 이 아직 안 켜졌으면 화면에 '연결 안 됨', 켜지면 자동으로 이어짐)
#   PC1 은 따로:  bash start_demo_pc1_v14.sh
#   끄기: 이 터미널에서 Ctrl+C (비전 노드·웹 서버 같이 꺼짐)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT=${WEB_PORT:-8014}
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ROS 2 Jazzy 를 찾지 못했습니다 (/opt/ros/jazzy/setup.bash)"; exit 1
fi
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}

bash "$HERE/run_pc2_v14.sh" "$@" &
VPID=$!
python3 "$HERE/tire_cell_v14/web_pc2_v14.py" --port "$PORT" &
WPID=$!
stop_all() { echo; echo "끄는 중..."; kill -INT $VPID $WPID 2>/dev/null; wait $VPID $WPID 2>/dev/null; exit 0; }
trap stop_all INT TERM

for i in $(seq 1 30); do
  curl -s -m 1 -o /dev/null "http://localhost:$PORT/api/state" && break
  sleep 0.5
done
echo "웹 UI: http://localhost:$PORT  (다른 기기: http://<이 PC 주소>:$PORT)"
[ -z "$NO_BROWSER" ] && (xdg-open "http://localhost:$PORT" >/dev/null 2>&1 &)
wait $VPID $WPID
