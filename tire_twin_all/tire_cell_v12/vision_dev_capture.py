# -*- coding: utf-8 -*-
"""비전 개발용 캡처 (멈춘 장면): 차종마다 임시 카메라를 휠 앞 여러 자세에 놓고 컬러·깊이·정답(TF)을 logs/vision/dev_*.npz 로 저장.
MCP: exec(open(D12+"/vision_dev_capture.py").read()); 끝나면 logs/vision/dev_done.txt"""
import asyncio
import json
import math
import os
import sys

import numpy as np
import omni.kit.app
import omni.usd
import omni.replicator.core as rep
from pxr import Gf, UsdGeom

D12 = os.environ.get("TIRE_V12_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v12")   # 다른 위치면 TIRE_V12_DIR 환경 변수로
if D12 not in sys.path:
    sys.path.insert(0, D12)
import importlib
importlib.invalidate_caches()
exec(open(D12 + "/mcp_reload.py").read())
for m in ("vision_v12", "vision_capture"):
    sys.modules.pop(m, None)
import vision_capture as VC  # noqa: E402
import vision_v12 as VZ  # noqa: E402

OUTD = D12 + "/logs/vision"
os.makedirs(OUTD, exist_ok=True)
R0 = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)          # USD 카메라 축 -> 월드: 화면 오른쪽 = -y, 위 = +z, 뒤(+z_cam) = -x  => 월드 +x 를 봄


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


POSES = {  # 이름: (뒤로 [m], 옆 dy, 위 dz, yaw deg, pitch deg)
    "w_nom": (1.00, 0.00, 0.00, 0, 0), "w_off": (1.00, 0.07, -0.05, 4, -3), "w_far": (1.20, -0.05, 0.04, -3, 2),
    "n_nom": (0.45, 0.05, 0.04, 0, 0), "n_off": (0.50, 0.08, 0.06, 5, -4)}


async def run():
    app = omni.kit.app.get_app()
    import v12_layout as L
    for car in L.CARS:
        ctl = reload_v12(car=car, wheels=2, fast=False, play=False)
        for _ in range(400):
            await app.next_update_async()
            if getattr(ctl, "ready", False):
                break
        for _ in range(60):
            await app.next_update_async()
        st = omni.usd.get_context().get_stage()
        info = L.car_info(car)
        spec = json.load(open(os.path.join(L.V7, "car_specs.json")))[car]
        cam = UsdGeom.Camera.Define(st, "/World/VisionDev/cam")
        cam.CreateFocalLengthAttr(1.93)
        cam.CreateHorizontalApertureAttr(3.896)
        cam.CreateVerticalApertureAttr(2.453)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100000.0))
        xop = UsdGeom.Xformable(cam).MakeMatrixXform()
        for corner in ("FL", "RL"):
            cc = info["corners"][corner]
            Tw = cc["T_wheel"]
            axis = Tw[:3, 2] / np.linalg.norm(Tw[:3, 2])
            et = spec["front" if corner[0] == "F" else "rear"]["offset_mm"] / 1000.0
            face = Tw[:3, 3] + axis * (et + 0.050)
            rim_in = int(str(cc["tire"]).upper().split("R")[-1][:2])
            gt = {"center": face.tolist(), "axis_out": axis.tolist(), "studs": np.array(cc["studs"]).tolist(), "rim_r": rim_in * 0.0254 / 2, "tire_r": float(cc["tire_r"]), "et": et}
            for name, (back, dy, dz, yaw, pitch) in POSES.items():
                if corner == "RL" and name not in ("w_nom", "n_nom"):
                    continue
                T = np.eye(4)
                T[:3, :3] = rz(math.radians(yaw)) @ ry(math.radians(pitch)) @ R0
                T[:3, 3] = face + np.array([-back, dy, dz])
                xop.Set(Gf.Matrix4d(*[float(v) for v in T.T.reshape(-1)]))
                VC.close_cam("/World/VisionDev/cam")
                got = None
                VC.open_cam("/World/VisionDev/cam")
                for i in range(6):
                    await app.next_update_async()
                for i in range(4):
                    await rep.orchestrator.step_async()                 # 멈춘 장면에서는 이걸 불러야 어노테이터에 그림이 들어옴
                    got = VC.grab("/World/VisionDev/cam")
                    if got is not None:
                        break
                if got is None:
                    print("[vision-dev] no image", car, corner, name)
                    continue
                rgb, dep, K, T_wc = got
                np.savez_compressed("%s/dev_%s_%s_%s.npz" % (OUTD, car, corner, name), rgb=rgb, depth=dep.astype(np.float32), K=K, T_wc=T_wc, gt=json.dumps(gt))
                print("[vision-dev] saved", car, corner, name, rgb.shape, float(np.nanmin(dep)))
        VC.close_cam("/World/VisionDev/cam")
    open(OUTD + "/dev_done.txt", "w").write("ok")
    print("[vision-dev] done")


async def _safe():
    try:
        await run()
    except Exception:  # noqa: BLE001
        import traceback
        open(OUTD + "/dev_err.txt", "w").write(traceback.format_exc())


asyncio.ensure_future(_safe())
