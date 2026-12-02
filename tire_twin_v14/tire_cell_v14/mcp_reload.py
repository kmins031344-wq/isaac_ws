# -*- coding: utf-8 -*-
"""MCP 창(Isaac Sim 스크립트)에서: exec(open("<이 폴더>/mcp_reload.py").read()); reload_v14(car="random", wheels=2, fast=False)"""
import glob
import importlib.util
import os
import sys

import asyncio

import carb
import omni.kit.app
import omni.timeline
import omni.usd

D12 = os.environ.get("TIRE_V14_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_v14/tire_cell_v14")   # 다른 위치면 TIRE_V14_DIR 환경 변수로


def reload_v14(car="random", wheels=2, fast=False, play=True, car_offset=None, hub_spin=None, hub_spin_after=None, handling=None, vision=True, **load):
    """load: cell_v14.install 의 부하 설정 (stream, stream_res, stream_hz, photos, rec_dt, vision_local_too)"""
    tl = omni.timeline.get_timeline_interface()
    tl.stop()
    old = sys.modules.get("cell_v14")
    if old:
        for k in ("sub", "csub", "tsub"):
            old._state[k] = None
    for f in glob.glob(D12 + "/__pycache__/*"):
        os.remove(f)
    omni.usd.get_context().open_stage(D12 + "/tire_cell_v14.usdc")
    for m in ("cell_v14", "v14_layout"):
        sys.modules.pop(m, None)
    if D12 not in sys.path:
        sys.path.insert(0, D12)
    spec = importlib.util.spec_from_file_location("cell_v14", D12 + "/cell_v14.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["cell_v14"] = mod
    spec.loader.exec_module(mod)
    ctl = mod.install(car=car, wheels=wheels, car_offset=car_offset, hub_spin=hub_spin, hub_spin_after=hub_spin_after, handling=handling, vision=vision, **load)
    s = carb.settings.get_settings()
    s.set("/app/runLoops/main/rateLimitEnabled", not fast)
    s.set("/app/runLoops/main/rateLimitFrequency", 60)
    if play:
        async def _play():
            for _ in range(30):
                await omni.kit.app.get_app().next_update_async()
            tl.play()
        asyncio.ensure_future(_play())
    print("usdc", os.path.getsize(D12 + "/tire_cell_v14.usdc"), "cell", os.path.getsize(D12 + "/cell_v14.py"))
    return ctl
