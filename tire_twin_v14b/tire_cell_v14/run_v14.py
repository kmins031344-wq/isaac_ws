# -*- coding: utf-8 -*-
"""
v14 실행:   cd ~/isaacsim && ./python.sh ~/isaac_ws/tire_twin_v14/tire_cell_v14/run_v14.py [--car random|avante_cn7|k5_dl3|grandeur_gn7|k9_rj] [--wheels 2|4] [--headless] [--exit] [--runs N]
        [--stream events|always|off] [--stream-res 320x200] [--stream-hz 5] [--photos viewport|all|off] [--rec-dt 0.1] [--vision-local-too]
        [--fit ransac|ls] [--no-vision] [--depth-noise 1.0] [--car-offset dx,dy,yaw | random]

  씬을 열고 구동기(cell_v14)를 등록한 뒤 Play. Stop -> Play 하면 차량이 무작위로 바뀜.
  --exit: 끝나면 종료 (--runs N 이면 차를 바꿔 가며 N 번 실행 후 종료). 결과: v14_summary.json, v14_log.csv, v14_contacts.csv, v14_events.csv
  MCP 창에서 쓰려면: Isaac Sim 스크립트 창에서
      import sys; sys.path.insert(0, "<이 폴더>"); import cell_v14; omni.usd.get_context().open_stage("<이 폴더>/tire_cell_v14.usdc"); cell_v14.install()
"""
import argparse
import os
import sys

sys.stdout.reconfigure(line_buffering=True)
ap = argparse.ArgumentParser()
ap.add_argument("--car", default="random")
ap.add_argument("--wheels", type=int, default=2, choices=[1, 2, 4], help="1 = 뒷바퀴만, 2 = 앞바퀴, 4 = 앞·뒤")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--exit", action="store_true")
ap.add_argument("--runs", type=int, default=1)
ap.add_argument("--fast", action="store_true", help="실시간 제한 없이 최대 속도로 (점검용)")
ap.add_argument("--stream", choices=["events", "always", "off"], default="events", help="실시간 카메라 송출(rqt 보기용): 촬영 앞뒤만 / 계속 / 끔")
ap.add_argument("--stream-res", default="320x200", help="실시간 송출 해상도 (D455 비율 16:10)")
ap.add_argument("--stream-hz", type=float, default=5.0)
ap.add_argument("--photos", choices=["viewport", "all", "off"], default="viewport", help="이벤트 사진: 뷰포트만 / 뷰포트+전체화면+로봇카메라 / 안 찍음")
ap.add_argument("--rec-dt", type=float, default=0.1, help="재생 기록 간격 [s] (0 = 기록 안 함)")
ap.add_argument("--vision-local-too", action="store_true", help="ROS 비전 노드가 있어도 Isaac 안에서도 계산 (예전 방식)")
ap.add_argument("--fit", choices=["ransac", "ls"], default="ransac", help="비전 맞춤 방식: ransac (기본) | ls (RANSAC 적용 전, 비교용). PC2 노드도 따라감")
ap.add_argument("--no-vision", action="store_true", help="비전 보정 끔 (촬영·기록만, 로봇은 TF 좌표 그대로)")
ap.add_argument("--depth-noise", type=float, default=0.0, help="촬영 깊이에 D455 잡음 (1 = 1 m 에서 2 mm). 실행끼리 같은 잡음. 기본 0 = 끔")
ap.add_argument("--car-offset", default=None, help="차를 계획 위치에서 옮겨 놓고 시작: dx,dy,yaw (m, m, deg) 예 0,0.035,0 | random (좌우 ±30 mm, 앞뒤 ±50 mm, ±1.5도)")
args, _ = ap.parse_known_args()
HERE = os.path.dirname(os.path.abspath(__file__))
try:
    from isaacsim import SimulationApp
except ImportError:
    from omni.isaac.kit import SimulationApp
app = SimulationApp({"headless": args.headless, "width": 1600, "height": 900})
import carb  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402

ctx = omni.usd.get_context()
ctx.open_stage(os.path.join(HERE, "tire_cell_v14.usdc"))
for _ in range(30):
    app.update()
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
try:
    from isaacsim.core.utils.viewports import set_camera_view
    set_camera_view(eye=[-5.5, 4.0, 4.2], target=[2.0, -2.5, 0.8])
except Exception as e:
    print("[run_v14] camera not set:", e)
_s = carb.settings.get_settings()
if not args.fast:                                            # 실제 시간과 같은 속도
    _s.set("/app/runLoops/main/rateLimitEnabled", True)
    _s.set("/app/runLoops/main/rateLimitFrequency", 60)
    _s.set("/app/player/useFixedTimeStepping", False)
sys.path.insert(0, HERE)
import cell_v14  # noqa: E402

ctl = cell_v14.install(car=args.car, wheels=args.wheels, stream=False if args.stream == "off" else args.stream,
                       stream_res=tuple(int(v) for v in args.stream_res.lower().split("x")), stream_hz=args.stream_hz,
                       photos=False if args.photos == "off" else args.photos, rec_dt=args.rec_dt, vision_local_too=args.vision_local_too,
                       fit=args.fit, vision=not args.no_vision, depth_noise=args.depth_noise,
                       car_offset=None if args.car_offset is None else ("random" if args.car_offset == "random" else tuple(float(v) for v in args.car_offset.split(","))))
tl = omni.timeline.get_timeline_interface()
for _ in range(30):                                          # 차 화면 갱신이 끝난 뒤 재생
    app.update()
tl.play()
runs = 0
while app.is_running():
    app.update()
    if ctl.done:
        runs += 1
        if args.exit and runs >= args.runs:
            break
        if args.exit:                                        # 다음 실행: Stop (-> 새 차) -> Play
            tl.stop()
            for _ in range(40):
                app.update()
            tl.play()
app.close()
