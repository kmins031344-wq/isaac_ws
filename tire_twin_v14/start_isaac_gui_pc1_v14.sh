#!/usr/bin/env bash
# PC1 (Isaac Sim): 창을 띄워 Script Editor 에서 시연 재생 / 물리 실행을 할 때.  사용법:  bash start_isaac_gui_pc1_v14.sh
# (Script Editor 에 붙여 넣을 코드는 README_PC1.md 참고)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for d in "$ISAACSIM_PATH" "$HOME/isaacsim" "$HOME/isaac-sim" "$HOME/IsaacSim" "/isaac-sim" "/opt/isaacsim"; do
  if [ -n "$d" ] && [ -x "$d/isaac-sim.sh" ]; then ISAAC="$d"; break; fi
done
if [ -z "$ISAAC" ]; then
  echo "Isaac Sim 의 isaac-sim.sh 를 찾지 못했습니다.  ISAACSIM_PATH=/경로/isaacsim bash start_isaac_gui_pc1_v14.sh"
  exit 1
fi
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-136}
export LD_LIBRARY_PATH="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export TIRE_V14_DIR="$HERE/tire_cell_v14"
echo "Isaac Sim: $ISAAC | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | $TIRE_V14_DIR"
MCP=""
if [ -f "$HOME/isaacsim-mcp-server/isaac.sim.mcp_extension/config/extension.toml" ]; then   # Claude 용 MCP 확장이 있으면 같이 켬 (없으면 그냥 실행)
  MCP="--ext-folder $HOME/isaacsim-mcp-server --enable isaac.sim.mcp_extension"
fi
cd "$ISAAC" && exec ./isaac-sim.sh --enable isaacsim.ros2.bridge $MCP "$@"
