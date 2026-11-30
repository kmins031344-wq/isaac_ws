# -*- coding: utf-8 -*-
"""차량 스캔 (할 일 1번, 멈춘 장면): 카메라를 차 옆으로 레일 방향(y)으로 20 cm 씩 옮기며 찍고, 휠이 보이는 프레임에서 휠 위치를 구해
차 한 대의 왼쪽 앞·뒤 휠 중심, 축간거리, 림 크기, 타이어 반지름, 조 여유를 뽑는다. TF 는 정답 비교에만 쓴다.
결과: logs/vision/scan_<차>.json, scan_summary.json, 끝나면 scan_done.txt. 카메라는 임시 프림 (로봇 동작에는 아직 안 넣음)"""
import asyncio
import json
import os
import sys

import numpy as np
import omni.kit.app
import omni.replicator.core as rep
import omni.usd
from pxr import Gf, UsdGeom

D10 = os.environ.get("TIRE_V10_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v10")   # 다른 위치면 TIRE_V10_DIR 환경 변수로
if D10 not in sys.path:
    sys.path.insert(0, D10)
import importlib
importlib.invalidate_caches()
exec(open(D10 + "/mcp_reload.py").read())
for m in ("vision_v10", "vision_capture"):
    sys.modules.pop(m, None)
import vision_capture as VC  # noqa: E402
import vision_v10 as VZ  # noqa: E402

OUTD = D10 + "/logs/vision"
R0 = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)
CAM_X, CAM_Z = 0.75, 1.02              # 너트 로봇 공구 카메라가 지나갈 만한 자리 (타이어 옆면에서 약 1 m)
YS = np.arange(-4.6, 1.21, 0.20)
SPECS = {"avante_cn7": (2.720, 17), "k5_dl3": (2.850, 18), "grandeur_gn7": (2.895, 18), "k9_rj": (3.105, 19)}   # 제원: 축간거리 [m], 림 [inch]


async def run():
    app = omni.kit.app.get_app()
    import v10_layout as L
    summary = {}
    for car in L.CARS:
        ctl = reload_v10(car=car, wheels=2, fast=False, play=False)
        for _ in range(400):
            await app.next_update_async()
            if getattr(ctl, "ready", False):
                break
        for _ in range(60):
            await app.next_update_async()
        st = omni.usd.get_context().get_stage()
        st.SetEditTarget(st.GetSessionLayer())
        info = L.car_info(car)
        cam = UsdGeom.Camera.Define(st, "/World/VisionDev/cam")
        cam.CreateFocalLengthAttr(1.93)
        cam.CreateHorizontalApertureAttr(3.896)
        cam.CreateVerticalApertureAttr(2.453)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100000.0))
        xop = UsdGeom.Xformable(cam).MakeMatrixXform()
        VC.open_cam("/World/VisionDev/cam")
        hits = []
        for i, y in enumerate(YS):
            T = np.eye(4)
            T[:3, :3] = R0
            T[:3, 3] = [CAM_X, float(y), CAM_Z]
            xop.Set(Gf.Matrix4d(*[float(v) for v in T.T.reshape(-1)]))
            for _ in range(6):
                await app.next_update_async()
            got = None
            for _ in range(3 if i else 5):
                await rep.orchestrator.step_async()
                got = VC.grab("/World/VisionDev/cam")
            if got is None:
                continue
            rgb, dep, K, T_wc = got
            try:
                det = VZ.detect_wheel(rgb, dep.astype(np.float64), K)
            except Exception as e:  # noqa: BLE001
                det = {"ok": False, "why": str(e)}
            if not det.get("ok") or det.get("nuts") is None or det.get("rim_inlier", 0) < 0.4 or not (0.19 < det["rim_r"] < 0.27) or det.get("pcd_res", 1) > 0.003:
                continue
            c_w = VZ.to_world(T_wc, det["center"])[0]
            n_w = T_wc[:3, :3] @ det["normal"]
            tc = VZ.tire_and_clearance(dep.astype(np.float64), K, det)
            off = float(np.hypot(*(VZ.project(det["center"], K)[0] - K[:2, 2])))        # 화면 중심에서 떨어진 정도: 작을수록 정면
            hits.append({"cam_y": float(y), "center": c_w.tolist(), "normal": n_w.tolist(), "rim_inch": VZ.rim_inch(det["rim_r"]), "off_px": off,
                         "tire_r": tc.get("tire_r"), "clearance": tc.get("clearance")})
        VC.close_cam("/World/VisionDev/cam")
        # 같은 휠(중심 y 가 0.3 m 안)끼리 묶고, 묶음마다 가장 정면에서 본 프레임을 씀
        wheels = []
        for h in sorted(hits, key=lambda h: h["center"][1]):
            if wheels and abs(wheels[-1][-1]["center"][1] - h["center"][1]) < 0.3:
                wheels[-1].append(h)
            else:
                wheels.append([h])
        best = [min(g, key=lambda h: h["off_px"]) for g in wheels]
        best.sort(key=lambda h: -h["center"][1])                                          # 앞바퀴(+y) 먼저
        res = {"car": car, "frames": len(YS), "frames_with_wheel": len(hits), "wheels_found": len(best), "wheels": []}
        for h, corner in zip(best, ("FL", "RL")):
            cc = info["corners"][corner]
            ax = cc["T_wheel"][:3, 2] / np.linalg.norm(cc["T_wheel"][:3, 2])
            face = cc["T_wheel"][:3, 3] + ax * (info["pad1"][corner] - 0.012 + 0.050)
            d = np.array(h["center"]) - face
            res["wheels"].append({"corner": corner, "est_center": h["center"], "tf_center": face.tolist(), "err_mm": 1000 * float(np.linalg.norm(d)), "err_xyz_mm": (1000 * d).tolist(),
                                  "rim_inch": h["rim_inch"], "tire_r_mm": None if h["tire_r"] is None else 1000 * h["tire_r"], "tf_tire_r_mm": 1000 * float(cc["tire_r"]),
                                  "clearance_mm": None if h["clearance"] is None else {k: 1000 * v for k, v in h["clearance"].items()}, "n_frames": len([1 for g in wheels if h in g for _ in g])})
        if len(best) >= 2:
            wb = abs(best[0]["center"][1] - best[1]["center"][1])
            rim = float(np.mean([b["rim_inch"] for b in best[:2]]))
            guess = min(SPECS, key=lambda k: abs(SPECS[k][0] - wb) / 0.03 + abs(SPECS[k][1] - rim) / 0.5)
            res.update({"wheelbase_m": wb, "tf_wheelbase_m": float(info["wheelbase"]), "wheelbase_err_mm": 1000 * (wb - float(info["wheelbase"])), "car_guess": guess, "guess_ok": guess == car})
        json.dump(res, open("%s/scan_%s.json" % (OUTD, car), "w"), indent=1)
        summary[car] = res
    json.dump(summary, open(OUTD + "/scan_summary.json", "w"), indent=1)
    open(OUTD + "/scan_done.txt", "w").write("ok")


async def _safe():
    try:
        await run()
    except Exception:  # noqa: BLE001
        import traceback
        open(OUTD + "/scan_err.txt", "w").write(traceback.format_exc())


asyncio.ensure_future(_safe())
