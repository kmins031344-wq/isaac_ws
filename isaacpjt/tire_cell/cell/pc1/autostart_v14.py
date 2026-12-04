# -*- coding: utf-8 -*-
"""Isaac Sim 이 다 켜지면 자동으로: 작업 장면 불러오기(그랜저, 작업 시작 대기) + PC2 웹 서버로 ROS 연결.
run_pc1.sh 가 isaac-sim.sh --exec 로 부름.
웹 서버·비전 노드는 PC2 (run_pc2.sh). PC1 에서 웹까지 띄우려면 TIRE_WEB_LOCAL=1"""
import asyncio
import os
import traceback

import carb
import omni.kit.app

D = os.environ.get("TIRE_V14_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/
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
        exec(open(D + "/pc1/mcp_reload.py", encoding="utf-8").read(), ns)
        ctl = ns["reload_v14"]()                            # 그랜저로 준비
        ctl.car_once, ctl.car_req = False, "grandeur_gn7"   # (12/04) 차종 고정: 정지 -> 재생 해도 그랜저
        for _ in range(30):
            await app.next_update_async()
        import web_ui_v14
        if os.environ.get("TIRE_WEB_LOCAL"):                # 예전처럼 PC1 에서 웹 서버까지 (TIRE_WEB_LOCAL=1)
            url = web_ui_v14.start(port=PORT)
        else:                                               # 기본: 웹 서버는 PC2. 여기서는 ROS 로 상태·영상만 보냄
            url = web_ui_v14.start_ros()
        import demo_cam_v14                                 # (12/04) Isaac 화면 앵글 전환 (작업 단계에 맞춰 카메라 자동)
        demo_cam_v14.start()
        carb.log_warn("[autostart_v14] ready. %s" % url)
        print("[autostart_v14] ready:", url, flush=True)
        await _warmup_and_play(app, ctl)
    except Exception:  # noqa: BLE001
        carb.log_error("[autostart_v14] failed:\n" + traceback.format_exc())


async def _wait(app, cond, frames):
    for _ in range(frames):
        if cond():
            return True
        await app.next_update_async()
    return cond()


async def _warmup_and_play(app, ctl):
    """(12/04) Isaac 을 새로 켠 뒤 첫 재생은 첫 물리 스텝에서 너트와 휠이 겹쳐 차가 튕겨 나감 (매번 같은 값).
    한 번 재생 -> 정지 한 뒤부터는 정상이므로: 예열 재생 몇 프레임 -> 정지 (같은 차 다시 불러오기) -> 준비 끝나면 자동 재생"""
    import omni.timeline
    tl = omni.timeline.get_timeline_interface()
    await _wait(app, lambda: getattr(ctl, "ready", True), 900)          # 처음 차 준비(차 프림 끄고 켜기) 끝
    for _ in range(30):
        await app.next_update_async()
    print("[autostart_v14] warm-up play ...", flush=True)
    tl.play()
    for _ in range(20):
        await app.next_update_async()
    ctl.ready = False                                                    # 정지 처리(차 다시 불러오기)가 끝나면 cell_v14 가 True 로
    tl.stop()
    ok = await _wait(app, lambda: tl.is_stopped() and getattr(ctl, "ready", False) and ctl.t == 0.0, 1800)
    for _ in range(60):
        await app.next_update_async()
    if os.environ.get("TIRE_AUTOPLAY", "1") == "1":
        print("[autostart_v14] warm-up done (%s, ready %s) -> Play" % (ctl.car_key, ok), flush=True)
        carb.log_warn("[autostart_v14] warm-up done -> Play")
        tl.play()
    else:
        print("[autostart_v14] warm-up done (%s, ready %s). Press Play." % (ctl.car_key, ok), flush=True)


asyncio.ensure_future(_go())
