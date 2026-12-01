# -*- coding: utf-8 -*-
"""비전 변수 시험 (멈춘 장면): 차 위치·방향과 허브 회전각을 무작위로 바꾸고, 카메라는 '계획대로의 자리'(원래 TF 기준 휠 1 m 앞)에 그대로 둔 채 촬영.
-> 비전이 TF 를 모르는 상태에서 바뀐 휠 자세를 얼마나 맞히는지 본다. logs/vision/pert_*.npz, 끝나면 pert_done.txt"""
import asyncio
import json
import math
import os
import sys

import numpy as np
import omni.kit.app
import omni.replicator.core as rep
import omni.usd
from pxr import Gf, Usd, UsdGeom

D11 = os.environ.get("TIRE_V11_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v11")   # 다른 위치면 TIRE_V11_DIR 환경 변수로
if D11 not in sys.path:
    sys.path.insert(0, D11)
import importlib
importlib.invalidate_caches()
exec(open(D11 + "/mcp_reload.py").read())
for m in ("vision_v11", "vision_capture"):
    sys.modules.pop(m, None)
import vision_capture as VC  # noqa: E402

OUTD = D11 + "/logs/vision"
R0 = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)
N_CASE = 10
CARS_T = ["k5_dl3", "avante_cn7"]


def rot(axis, a):
    axis = np.array(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def W(prim):
    return np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim), float).T


def set_world(st, path, Tw):
    prim = st.GetPrimAtPath(path)
    Tp = W(prim.GetParent())
    UsdGeom.Xformable(prim).MakeMatrixXform().Set(Gf.Matrix4d(*[float(v) for v in (np.linalg.inv(Tp) @ Tw).T.reshape(-1)]))


async def run():
    app = omni.kit.app.get_app()
    import v11_layout as L
    rng = np.random.default_rng(20261129)
    for car in CARS_T:
        ctl = reload_v11(car=car, wheels=2, fast=False, play=False)
        for _ in range(400):
            await app.next_update_async()
            if getattr(ctl, "ready", False):
                break
        for _ in range(60):
            await app.next_update_async()
        st = omni.usd.get_context().get_stage()
        st.SetEditTarget(st.GetSessionLayer())
        info = L.car_info(car)
        spec = json.load(open(os.path.join(L.V7, "car_specs.json")))[car]
        corner = "FL"
        cc = info["corners"][corner]
        Tw0 = cc["T_wheel"]
        axis0 = Tw0[:3, 2] / np.linalg.norm(Tw0[:3, 2])
        et = spec["front"]["offset_mm"] / 1000.0
        face0 = Tw0[:3, 3] + axis0 * (et + 0.050)
        studs0 = np.array(cc["studs"])
        rim_in = int(str(cc["tire"]).upper().split("R")[-1][:2])
        cam = UsdGeom.Camera.Define(st, "/World/VisionDev/cam")
        cam.CreateFocalLengthAttr(1.93)
        cam.CreateHorizontalApertureAttr(3.896)
        cam.CreateVerticalApertureAttr(2.453)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100000.0))
        Tc = np.eye(4)
        Tc[:3, :3] = R0
        Tc[:3, 3] = face0 + np.array([-1.0, 0, 0])
        UsdGeom.Xformable(cam).MakeMatrixXform().Set(Gf.Matrix4d(*[float(v) for v in Tc.T.reshape(-1)]))
        car_path = "/World/Car"
        Tcar0 = W(st.GetPrimAtPath(car_path))
        nut_paths = ["/World/Nuts/%s_%d" % (c, k) for c in ("FL", "FR", "RL", "RR") for k in range(5)]
        nut0 = {p: W(st.GetPrimAtPath(p)) for p in nut_paths}
        rot_paths = [p for p in ("/World/Car/Vehicle/Wheel_FL", "/World/Car/Vehicle/Hub_FL") if st.GetPrimAtPath(p)]
        rot0 = {p: W(st.GetPrimAtPath(p)) for p in rot_paths}
        for i in range(N_CASE):
            dx, dy = rng.uniform(-0.03, 0.03), rng.uniform(-0.05, 0.05)       # 차 위치: 좌우 ±30 mm, 앞뒤 ±50 mm
            yaw = math.radians(rng.uniform(-1.5, 1.5))                         # 차 방향 ±1.5 도
            spin = math.radians(rng.uniform(0, 72.0))                          # 허브 회전각 0~72 도 (5개 대칭)
            if i == 0:
                dx = dy = yaw = spin = 0.0
            G = np.eye(4)                                                      # 차 전체 강체 이동: 차 중심 (CX, 휠베이스 중간) 둘레 yaw + 이동
            pivot = np.array([L.CX, -info["wheelbase"] / 2, 0.0])
            G[:3, :3] = rot([0, 0, 1], yaw)
            G[:3, 3] = pivot - G[:3, :3] @ pivot + np.array([dx, dy, 0.0])
            S = np.eye(4)                                                      # 허브·휠·너트 회전: 휠 축 둘레
            S[:3, :3] = rot(axis0, spin)
            S[:3, 3] = Tw0[:3, 3] - S[:3, :3] @ Tw0[:3, 3]
            set_world(st, car_path, G @ Tcar0)
            for p in rot_paths:
                set_world(st, p, G @ S @ rot0[p])
            for p in nut_paths:
                set_world(st, p, G @ (S if "/FL_" in p else np.eye(4)) @ nut0[p])
            tf = lambda P: (np.atleast_2d(P) @ (G @ S)[:3, :3].T + (G @ S)[:3, 3])  # noqa: E731
            gt = {"center": tf(face0)[0].tolist(), "axis_out": ((G @ S)[:3, :3] @ axis0).tolist(), "studs": tf(studs0).tolist(), "rim_r": rim_in * 0.0254 / 2,
                  "pert": {"dx_mm": 1000 * dx, "dy_mm": 1000 * dy, "yaw_deg": math.degrees(yaw), "spin_deg": math.degrees(spin)}, "nominal_center": face0.tolist()}
            VC.close_cam("/World/VisionDev/cam")
            VC.open_cam("/World/VisionDev/cam")
            for _ in range(8):
                await app.next_update_async()
            if i <= 1:                                                         # 변환 연산 종류가 처음 바뀐 직후 한 프레임은 렌더러에 휠 회전이 안 실림 -> 한 번 버림
                await rep.orchestrator.step_async()
                for _ in range(10):
                    await app.next_update_async()
            got = None
            for _ in range(4):
                await rep.orchestrator.step_async()
                got = VC.grab("/World/VisionDev/cam")
                if got is not None:
                    break
            if got is None:
                continue
            rgb, dep, K, T_wc = got
            np.savez_compressed("%s/pert_%s_%02d.npz" % (OUTD, car, i), rgb=rgb, depth=dep.astype(np.float32), K=K, T_wc=T_wc, gt=json.dumps(gt))
        VC.close_cam("/World/VisionDev/cam")
    open(OUTD + "/pert_done.txt", "w").write("ok")


async def _safe():
    try:
        await run()
    except Exception:  # noqa: BLE001
        import traceback
        open(OUTD + "/pert_err.txt", "w").write(traceback.format_exc())


asyncio.ensure_future(_safe())
