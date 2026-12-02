# -*- coding: utf-8 -*-
"""
[4] Isaac Sim 에서 YOLO 학습용 촬영 모으기: 차종마다 셀을 띄우고(공정은 멈춤), 휠 앞에 D455 와 같은 카메라를
    무작위 자세로 놓고 컬러+깊이+정답을 npz 로 저장. 공정 촬영(logs/vision/run_*.npz)과 같은 형식.

  ■ 창(GUI)에서: Window -> Script Editor 에 붙여 넣고 실행
      import os; D = os.environ["TIRE_V14_DIR"]
      exec(open(D + "/mcp_reload.py").read()); exec(open(D + "/yolo/collect_yolo_data.py").read())
      start_collect(cars="all", per_corner=40)                 # 끝나면 콘솔에 'collect done'

  ■ 창 없이 (빠름):
      TIRE_V14_DIR=~/isaac_ws/tire_twin_v14/tire_cell_v14 ~/isaacsim/python.sh ~/isaac_ws/tire_twin_v14/tire_cell_v14/yolo/collect_yolo_data.py --headless --per-corner 40

  저장: tire_cell_v14/logs/yolo_collect/<차종>_<바퀴>_<wheel|hub>_<번호>.npz  (rgb, depth, K, T_wc, gt, meta)
  무작위로 바꾸는 것: 카메라 거리 0.45~1.1 m, 휠 축에서 0~25도 비스듬히, 화면 안 위치, 굴림 ±10도,
                     돔·태양 조명 세기, 너트 앞 가림 물체(공구 흉내, 기본 25 %), hub = 휠·타이어를 숨기고 허브만
  공정은 멈춰 둠 (ctl.paused): 로봇은 처음 자세 그대로. PC2 비전 노드는 없어도 됨.
"""
import json
import math
import os
import sys

import numpy as np

D_CELL = os.environ.get("TIRE_V14_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(globals().get("__file__", "x/x/x"))))
CAM_PATH = "/World/YoloCam"
OCC_PATH = "/World/YoloOccluder"
CORNERS = ("FL", "FR", "RL", "RR")


def _look_at(eye, target, roll_deg=0.0):
    """USD 카메라(-z 가 앞, +y 가 위) 월드 행렬 (열 기준 4x4)"""
    f = target - eye
    f /= np.linalg.norm(f)
    up = np.array([0.0, 0.0, 1.0])
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-6:
        r = np.array([1.0, 0.0, 0.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    a = math.radians(roll_deg)
    r, u = math.cos(a) * r + math.sin(a) * u, -math.sin(a) * r + math.cos(a) * u
    M = np.eye(4)
    M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = r, u, -f, eye
    return M


def _set_xform(prim, M):
    from pxr import Gf, UsdGeom
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTransformOp().Set(Gf.Matrix4d(M.T.tolist()))           # USD 는 행 벡터 규약 -> 전치


def _make_cam(stage, res):
    from pxr import Gf, UsdGeom
    cam = UsdGeom.Camera.Define(stage, CAM_PATH)
    cam.CreateFocalLengthAttr(1.93)                              # vision_v14.intrinsics 와 같은 값 (D455 컬러 OV9782)
    cam.CreateHorizontalApertureAttr(3.896)
    cam.CreateVerticalApertureAttr(3.896 * res[1] / res[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
    return cam.GetPrim()


def _make_occluder(stage):
    from pxr import Gf, UsdGeom
    cube = UsdGeom.Cube.Define(stage, OCC_PATH)                  # 물리 없음 (그림에만 보임)
    cube.CreateSizeAttr(1.0)
    cube.CreateDisplayColorAttr([Gf.Vec3f(0.3, 0.3, 0.32)])
    UsdGeom.Imageable(cube.GetPrim()).MakeInvisible()
    return cube.GetPrim()


def _sample_pose(rng, center, axis, rmax):
    """휠 축 바깥 방향에서 비스듬히 본 카메라 자세 (월드)"""
    for _ in range(50):
        dist = rng.uniform(0.45, 1.10)
        th, ph = math.radians(rng.uniform(0, 25)), rng.uniform(0, 2 * math.pi)
        p = np.cross(axis, [0, 0, 1.0])
        p = p / np.linalg.norm(p) if np.linalg.norm(p) > 1e-6 else np.array([1.0, 0, 0])
        q = np.cross(axis, p)
        d = math.cos(th) * axis + math.sin(th) * (math.cos(ph) * p + math.sin(ph) * q)
        eye = center + dist * d
        if eye[2] < 0.15:
            continue
        off = rng.uniform(-1, 1, 2) * rmax * dist / 1.1 * 0.5      # 화면 안에서 휠이 가운데만 있지 않게
        target = center + off[0] * p + off[1] * q
        return _look_at(eye, target, rng.uniform(-10, 10)), dist
    return None, None


def _render_now(sync, subframes=4):
    """렌더를 한 번 직접 돌림 (시간은 안 흐름). sync=True: 창 없는 실행(바로 돌림), False: GUI(비동기로 돌리고 끝날 때까지 yield)
    subframes: 카메라를 순간 이동한 뒤 RTX 누적 잔상이 남지 않게 여러 번 그림"""
    import omni.replicator.core as rep
    if sync:
        rep.orchestrator.step(rt_subframes=subframes, delta_time=0.0, pause_timeline=False)
        return
    import asyncio
    fut = asyncio.ensure_future(rep.orchestrator.step_async(rt_subframes=subframes, delta_time=0.0, pause_timeline=False))
    for _ in range(300):
        if fut.done():
            break
        yield


def _collect_steps(cars="all", per_corner=40, kinds=("wheel", "hub"), occl_p=0.25, seed=0, res=(1280, 800), out_dir=None, corners=CORNERS, sync=False):
    """한 프레임 기다릴 때마다 yield. GUI 는 async 로, 창 없음은 app.update() 로 돌림"""
    import omni.timeline
    import omni.usd
    from pxr import Gf, UsdGeom

    if D_CELL not in sys.path:
        sys.path.insert(0, D_CELL)
    import vision_capture as VC
    import v14_layout as L
    rng = np.random.default_rng(seed)
    out_dir = out_dir or os.path.join(D_CELL, "logs", "yolo_collect")
    os.makedirs(out_dir, exist_ok=True)
    car_list = list(L.CARS) if cars in ("all", None) else ([cars] if isinstance(cars, str) else list(cars))
    tl = omni.timeline.get_timeline_interface()
    n_saved = 0
    for car in car_list:
        print("[collect] car", car)
        reload_fn = globals().get("reload_v14")
        ctl = reload_fn(car=car, wheels=4, play=False, vision=False, stream=False, photos=False, rec_dt=0)
        for _ in range(30):
            yield
        for _ in range(600):                                     # 차 화면 새로 읽기(refresh_car) 끝날 때까지
            if getattr(ctl, "ready", False):
                break
            yield
        tl.play()
        for _ in range(900):                                     # 물리 뷰가 만들어질 때까지
            if getattr(ctl, "views", None) is not None:
                break
            yield
        if getattr(ctl, "views", None) is None:
            print("[collect] physics views not ready for", car, "- skipped")
            continue
        ctl.paused = True                                        # 공정 멈춤 (로봇 처음 자세, 물리는 계속)
        for _ in range(60):
            yield
        stage = omni.usd.get_context().get_stage()
        cam = _make_cam(stage, res)
        occ = _make_occluder(stage)
        lights = []
        for p in ("/World/DomeLight", "/World/SunLight"):
            pr = stage.GetPrimAtPath(p)
            if pr and pr.IsValid():
                a = pr.GetAttribute("inputs:intensity") or pr.GetAttribute("intensity")
                if a:
                    lights.append((a, float(a.Get())))
        for _ in range(5):
            yield
        VC.open_cam(CAM_PATH, res)                               # 렌더 제품을 미리 열고 몇 프레임 기다림 (cell_v14.vision_poll 과 같은 순서)
        for _ in range(15):
            yield
        for c in corners:
            if c not in ctl.info["corners"]:
                continue
            for kind in kinds:
                hide = []
                if kind == "hub":                                # 휠·타이어·너트 5개 숨김 -> 허브와 스터드만 보임 (실제 공정의 look_hub 는 너트를 이미 푼 뒤)
                    for p in ("/World/Car/Vehicle/Wheel_%s" % c, "/World/Car/Tires/%s_old" % c, "/World/Car/Tires/%s_new" % c) + tuple("/World/Nuts/%s_%d" % (c, j) for j in range(5)):
                        pr = stage.GetPrimAtPath(p)
                        if pr and pr.IsValid():
                            img = UsdGeom.Imageable(pr)
                            hide.append((img, img.ComputeVisibility()))
                            img.MakeInvisible()
                k = 0
                tries = 0
                while k < per_corner and tries < per_corner * 3:
                    tries += 1
                    gt = ctl.vision_gt({"c": c, "kind": "look_hub" if kind == "hub" else "look_wheel"})
                    center, axis = np.array(gt["center"], float), np.array(gt["axis_out"], float)
                    rmax = (float(gt["rim_r"]) if gt.get("rim_r") else 0.12)
                    M, dist = _sample_pose(rng, center, axis, rmax)
                    if M is None:
                        continue
                    _set_xform(cam, M)
                    for a, v0 in lights:
                        a.Set(v0 * float(rng.uniform(0.25, 1.6)))
                    occl = bool(rng.random() < occl_p)
                    if occl:                                     # 너트 하나 앞 5~20 cm 에 막대 (공구 흉내)
                        S = np.array(gt["studs"], float)
                        s = S[rng.integers(len(S))]
                        s = s - ((s - center) @ axis) * axis
                        pos = s + axis * rng.uniform(0.05, 0.20)
                        sc = rng.uniform([0.025, 0.025, 0.06], [0.06, 0.06, 0.18])
                        Mo = np.eye(4)
                        Mo[:3, :3] = np.diag(sc)
                        Mo[:3, 3] = pos
                        _set_xform(occ, Mo)
                        occ.GetAttribute("primvars:displayColor").Set([Gf.Vec3f(*([float(rng.uniform(0.15, 0.6))] * 3))])
                        UsdGeom.Imageable(occ).MakeVisible()
                    else:
                        UsdGeom.Imageable(occ).MakeInvisible()
                    shot = None
                    for _ in range(2):
                        yield
                    for _ in _render_now(sync):                  # 새 자세로 렌더를 직접 한 번 돌림 (재생 중에도 그림이 저절로 안 들어올 수 있음, 이전 자세 그림 방지)
                        yield
                    for _ in range(30):
                        shot = VC.grab(CAM_PATH, res)
                        if shot is not None:
                            break
                        yield
                    if shot is None:
                        print("[collect] no image", car, c, kind)
                        continue
                    rgb, dep, K, T_wc = shot
                    gt = ctl.vision_gt({"c": c, "kind": "look_hub" if kind == "hub" else "look_wheel"})   # 찍은 순간 정답
                    gtj = json.dumps({kk: np.array(v).tolist() if not isinstance(v, float) else v for kk, v in gt.items()})
                    meta = json.dumps({"car": car, "corner": c, "kind": "look_hub" if kind == "hub" else "look_wheel", "src": "collect",
                                       "dist": dist, "occluder": occl, "light": [float(a.Get()) for a, _ in lights]})
                    fn = os.path.join(out_dir, "%s_%s_%s_%04d.npz" % (car, c, kind, k))
                    np.savez_compressed(fn, rgb=rgb, depth=dep.astype(np.float32), K=K, T_wc=T_wc, gt=gtj, meta=meta)
                    k += 1
                    n_saved += 1
                    if n_saved % 20 == 0:
                        print("[collect] saved %d (%s %s %s)" % (n_saved, car, c, kind))
                for img, vis in hide:
                    if vis != UsdGeom.Tokens.invisible:
                        img.MakeVisible()
        UsdGeom.Imageable(occ).MakeInvisible()
        for a, v0 in lights:
            a.Set(v0)
        try:
            VC.close_cam(CAM_PATH, res)
        except Exception:  # noqa: BLE001
            pass
        tl.stop()
        for _ in range(10):
            yield
    print("[collect] collect done: %d shots -> %s" % (n_saved, out_dir))


def start_collect(**kw):
    """GUI(Script Editor)용: 비동기로 돌림. 끝나면 콘솔에 'collect done'"""
    import asyncio
    import omni.kit.app

    async def _run():
        for _ in _collect_steps(**kw):
            await omni.kit.app.get_app().next_update_async()
    return asyncio.ensure_future(_run())


if __name__ == "__main__" and "SimulationApp" not in globals() and "omni" not in sys.modules:   # 창 없이: python.sh collect_yolo_data.py
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--cars", default="all", help="all | 쉼표로 차종")
    ap.add_argument("--per-corner", type=int, default=40)
    ap.add_argument("--kinds", default="wheel,hub")
    ap.add_argument("--corners", default="FL,FR,RL,RR", help="찍을 바퀴 (쉼표). 예: FL = 왼쪽 앞")
    ap.add_argument("--occluder", type=float, default=0.25)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--headless", action="store_true")
    a, _ = ap.parse_known_args()
    try:
        from isaacsim import SimulationApp
    except ImportError:
        from omni.isaac.kit import SimulationApp
    app = SimulationApp({"headless": a.headless, "width": 1280, "height": 800})
    os.environ.setdefault("TIRE_V14_DIR", D_CELL)
    exec(open(os.path.join(D_CELL, "mcp_reload.py")).read())     # reload_v14 정의
    cars = "all" if a.cars == "all" else a.cars.split(",")
    for _ in _collect_steps(cars=cars, per_corner=a.per_corner, kinds=tuple(a.kinds.split(",")), occl_p=a.occluder, seed=a.seed, sync=True,
                              corners=tuple(a.corners.split(","))):
        app.update()
    app.close()
