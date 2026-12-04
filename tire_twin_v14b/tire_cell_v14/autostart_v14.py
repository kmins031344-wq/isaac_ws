# -*- coding: utf-8 -*-
"""Isaac Sim 이 다 켜지면 자동으로: 작업 장면 불러오기(그랜저, 작업 시작 대기) + PC2 웹 서버로 ROS 연결.
start_demo_pc1_v14.sh 가 isaac-sim.sh --exec 로 부름.
웹 서버·비전 노드는 PC2 (start_pc2_v14.sh). PC1 에서 웹까지 띄우려면 TIRE_WEB_LOCAL=1"""
import asyncio
import os
import traceback

import carb
import omni.kit.app

D = os.environ.get("TIRE_V14_DIR") or os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("TIRE_WEB_PORT", "8014"))


async def _go():
    app = omni.kit.app.get_app()
    for _ in range(3000):                                   # 확장(ROS 브리지 등)이 다 올라올 때까지
        await app.next_update_async()
        if getattr(app, "is_app_ready", lambda: True)():
            break
    for _ in range(120):                                    # 창이 자리 잡을 시간
        await app.next_update_async()
    try:
        ns = {"__name__": "mcp_reload_auto"}
        exec(open(D + "/mcp_reload.py", encoding="utf-8").read(), ns)
        ns["reload_v14"]()                                  # 그랜저로 준비, 작업 시작 버튼 대기
        for _ in range(30):
            await app.next_update_async()
        import web_ui_v14
        if os.environ.get("TIRE_WEB_LOCAL"):                # 예전처럼 PC1 에서 웹 서버까지 (TIRE_WEB_LOCAL=1)
            url = web_ui_v14.start(port=PORT)
        else:                                               # 기본: 웹 서버는 PC2. 여기서는 ROS 로 상태·영상만 보냄
            url = web_ui_v14.start_ros()
        if os.environ.get("TIRE_VIEW", "auto") == "auto":   # (12/04) Isaac 화면 앵글 전환 켜기 (자유 시점으로 시작: TIRE_VIEW=free). Isaac 의 '화면' 창에서 바꿈
            import demo_cam_v14
            demo_cam_v14.start()
        try:                                                # 앵글 전환 / 자유 시점 버튼 창 (PC1 Isaac 에만)
            import demo_cam_v14
            demo_cam_v14.panel()
        except Exception:  # noqa: BLE001
            carb.log_warn("[autostart_v14] 화면 버튼 창 실패:\n" + traceback.format_exc())
        carb.log_warn("[autostart_v14] 준비 완료. %s" % url)
        print("[autostart_v14] ready:", url, flush=True)
    except Exception:  # noqa: BLE001
        carb.log_error("[autostart_v14] 실패:\n" + traceback.format_exc())


asyncio.ensure_future(_go())
