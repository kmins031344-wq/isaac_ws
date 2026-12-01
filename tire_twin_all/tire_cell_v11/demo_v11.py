# -*- coding: utf-8 -*-
"""시연용 재생기 (물리 없음): 물리로 돌린 실행의 기록(runs/<실행>/replay.npz)을 시연 씬에서 그대로 다시 보여 줌.
 - 씬: tire_cell_v11_demo.usda (원래 씬 + 물리 전부 끔: 강체·관절·충돌 꺼짐 -> Play 를 눌러도 아무것도 떨어지거나 부딪히지 않음)
 - 왼쪽(작업한 쪽) 기록을 좌우로 뒤집어 오른쪽 로봇·휠·너트도 같이 움직임 -> 앞바퀴 양쪽 교체
 - 빠르게 보기: speed (4 = 4배속). 카메라 그림은 ROS 2 로 계속 나감 (rqt / vision_node 의 초록 표시·여유 공간 네모 그대로)

Isaac Sim 스크립트 창(또는 MCP)에서:
    import os; exec(open(os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v11/demo_v11.py")).read())
    demo = play_demo("TF시연")                  # 이름 붙여 저장한 시연 (list_demos() 로 목록). 실제 속도. 빠르게: play_demo("TF시연", speed=4.0)
    save_demo("이름", run="<실행 폴더>")         # 다른 실행 기록을 시연으로 저장 가장 최근 기록. 특정 기록: play_demo(run="20261129_221500_grandeur_gn7")
    demo.speed = 8.0 / demo.pause = True / demo.stop()
"""
import glob
import json
import os
import sys

import numpy as np
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

D11 = os.environ.get("TIRE_V11_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v11")   # 다른 위치면 TIRE_V11_DIR 환경 변수로
SCENE = D11 + "/tire_cell_v11_demo.usda"
TAG = "[demo_v11]"
_state = sys.__dict__.setdefault("_demo_v11_state", {"demo": None})     # 스크립트 창을 다시 실행해도 남아 있게 (demo = sys._demo_v11_state["demo"])


def physics_off(stage, root="/"):
    """그 아래의 물리를 모두 끔 (지금 편집 대상 층에 덮어씀)"""
    start = stage.GetPseudoRoot() if root == "/" else stage.GetPrimAtPath(root)
    joints, n = [], 0
    for p in Usd.PrimRange(start):
        if p.IsA(UsdPhysics.Joint):
            joints.append(p)
            continue
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr().Set(False)
            n += 1
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.CreateAttribute("physxArticulation:articulationEnabled", Sdf.ValueTypeNames.Bool).Set(False)
    for p in joints:
        p.SetActive(False)
    return n, len(joints)


def make_demo_scene(car=None, force=False):
    """시연 씬 파일을 만듦: 원래 씬을 그대로 불러오고(sublayer) 그 위에 '차종 선택'과 '물리 끔'만 덮어씀.
    차종마다 파일을 따로 둠 (tire_cell_v11_demo_<차종>.usda): 씬을 연 뒤에 차종을 바꾸면 화면에는 이전 차의 차체 메시가 남아 바퀴와 어긋나 보이기 때문"""
    SCENE = D11 + ("/tire_cell_v11_demo.usda" if car is None else "/tire_cell_v11_demo_%s.usda" % car)
    if os.path.exists(SCENE) and not force and os.path.getmtime(SCENE) > os.path.getmtime(D11 + "/tire_cell_v11.usdc"):
        return SCENE
    if os.path.exists(SCENE):
        os.remove(SCENE)
    old = Sdf.Layer.Find(SCENE)
    if old:
        old.Clear()
    src = Sdf.Layer.FindOrOpen(D11 + "/tire_cell_v11.usdc")
    st = Usd.Stage.CreateNew(SCENE) if not old else Usd.Stage.Open(old)
    st.GetRootLayer().subLayerPaths.append("./tire_cell_v11.usdc")
    UsdGeom.SetStageUpAxis(st, UsdGeom.GetStageUpAxis(Usd.Stage.Open(src)))
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    if src.defaultPrim:
        st.SetDefaultPrim(st.GetPrimAtPath("/" + src.defaultPrim))
    if car is not None:
        st.GetPrimAtPath("/World/Car").GetVariantSets().GetVariantSet("model").SetVariantSelection(car)
    n = physics_off(st)
    st.GetRootLayer().Save()
    print(TAG, "demo scene saved: %s (physics off: %d bodies, %d joints)" % (SCENE, n[0], n[1]))
    return SCENE


def _col(m):
    """USD 행렬(행벡터) -> numpy 열벡터 4x4"""
    return np.array(m, float).T


def _gf(T):
    return Gf.Matrix4d(*np.array(T, float).T.flatten().tolist())


def latest_run():
    c = sorted(glob.glob(D11 + "/runs/*/replay.npz"))
    return os.path.dirname(c[-1]) if c else None


class Demo:
    def __init__(self, run=None, speed=1.0, both=True, loop=False, ros=True, shots=True):
        if run is not None and not os.path.isabs(run):                 # 이름 붙여 저장해 둔 시연(demos/<이름>)이 있으면 그것, 없으면 runs/<실행 폴더>
            run = (D11 + "/demos/" + run) if os.path.exists(D11 + "/demos/" + run + "/replay.npz") else (D11 + "/runs/" + run)
        run = latest_run() if run is None else run
        if not run or not os.path.exists(run + "/replay.npz"):
            raise RuntimeError("no replay.npz (run the physics once first: reload_v11(...))")
        z = np.load(run + "/replay.npz")
        self.run, self.speed, self.loop, self.both, self.ros, self.shots, self.pause = run, float(speed), loop, both, ros, shots, False
        self.paths = [str(p) for p in z["paths"]]
        self.tt = np.array(z["t"], float)
        self.W = np.array(z["M"], float).transpose(0, 1, 3, 2)          # [샘플, 물체, 4, 4] 월드 자세 (열벡터)
        self.vis = np.array(z["vis"], bool)
        self.car, self.car_G, self.T_car = str(z["car"]), np.array(z["car_G"], float), np.array(z["T_car_nom"], float)
        self.events = json.loads(str(z["events"]))
        self.ev_i, self.t, self.k_last, self.frame, self.shot = 0, 0.0, -1, 0, None
        if D11 not in sys.path:
            sys.path.insert(0, D11)
        import v11_layout as L
        self.L = L
        self.side = L.ACTIVE_SIDES[0]
        self.other = "R" if self.side == "L" else "L"
        # --- 씬 열기
        tl = omni.timeline.get_timeline_interface()
        tl.stop()
        old = sys.modules.get("cell_v11")
        if old is not None and hasattr(old, "_state"):
            for k in ("sub", "csub", "tsub"):
                old._state[k] = None
        scene = make_demo_scene(self.car)
        omni.usd.get_context().open_stage(scene)
        self.stage = st = omni.usd.get_context().get_stage()
        self.sl = st.GetSessionLayer()
        with Usd.EditContext(st, self.sl):
            vp = st.GetPrimAtPath("/World/Car/Vehicle")
            UsdGeom.Xformable(vp).GetOrderedXformOps()[0].Set(_gf(self.car_G @ self.T_car))
            lp = st.GetPrimAtPath("/World/Car/LiftPads")
            if lp:
                xf = UsdGeom.Xformable(lp)
                ops = [o for o in xf.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTransform]
                (ops[0] if ops else xf.AddTransformOp()).Set(_gf(self.car_G))
            physics_off(st, "/World/Car")
        # --- 움직일 것들
        S = np.diag([-1.0, 1.0, 1.0, 1.0])
        S[0, 3] = 2.0 * L.CX                                            # 차 중심면(x = CX)에 대한 좌우 뒤집기
        F = np.diag([-1.0, 1.0, 1.0, 1.0])
        idx = {p: i for i, p in enumerate(self.paths)}
        xc = UsdGeom.XformCache()
        w0 = lambda prim: _col(xc.GetLocalToWorldTransform(prim))       # noqa: E731
        items = {}
        k0 = int(np.searchsorted(self.tt, 1.0))
        for p, i in idx.items():
            prim = st.GetPrimAtPath(p)
            if prim:
                items[p] = {"path": p, "prim": prim, "i": i, "mode": "own"}
        if both:
            a, o = self.side, self.other
            for p, i in idx.items():
                rp = None
                if p.startswith("/World/Side%s/" % a):
                    rp = p.replace("/World/Side%s/" % a, "/World/Side%s/" % o, 1)
                    nm = p.rsplit("/", 1)[1]
                    if "_" in nm and nm.rsplit("_", 1)[1].isdigit() and st.GetPrimAtPath(rp):     # 번호 붙은 부품(집게 jaw_0..3): 좌우를 뒤집으면 번호가 바뀌므로 뒤집은 자리에 가장 가까운 것과 짝지음
                        sib = [c for c in st.GetPrimAtPath(rp).GetParent().GetChildren() if c.GetName().rsplit("_", 1)[0] == nm.rsplit("_", 1)[0] and c.GetName().rsplit("_", 1)[-1].isdigit()]
                        tgt = (S @ w0(st.GetPrimAtPath(p)))[:3, 3]
                        rp = str(min(sib, key=lambda c: float(np.linalg.norm(w0(c)[:3, 3] - tgt))).GetPath())
                elif p.startswith("/World/Nuts/F%s_" % a) or p.startswith("/World/Car/Tires/F%s_" % a) or ("/World/Car/Vehicle/" in p and p.endswith("_F%s" % a)):
                    rp = p.replace("F%s" % a, "F%s" % o)
                if not rp:
                    continue
                prim = st.GetPrimAtPath(rp)
                if not prim:
                    continue
                if p.startswith("/World/Nuts/") or p.endswith("_old"):
                    it = {"mode": "refl"}
                elif p.endswith("_new"):
                    it = {"mode": "follow", "of": "/World/Car/Vehicle/Wheel_F%s" % o}
                else:
                    # 기준 자세: 차에 달린 것(휠)은 기록의 같은 순간(1 초 뒤, 물리가 자리 잡은 뒤) 값, 로봇·설비는 씬에 만들어 둔 대기 자세 (좌우가 정확히 대칭)
                    if rp in idx:
                        T0, TL0 = self.W[k0, idx[rp]], self.W[k0, i]
                    else:
                        T0, TL0 = w0(prim), w0(st.GetPrimAtPath(p))
                    it = {"mode": "disp", "T0": T0, "iL0": np.linalg.inv(TL0)}
                it.update({"path": rp, "prim": prim, "i": i})
                items[rp] = it
        self.S, self.F = S, F
        order = sorted(items.values(), key=lambda it: it["path"].count("/"))
        pos = {it["path"]: n for n, it in enumerate(order)}
        with Usd.EditContext(st, self.sl):
            for it in order:
                prim = it["prim"]
                par = prim.GetParent()
                Pw = w0(par) if par and par.GetPath() != Sdf.Path("/") else np.eye(4)
                anc, q = None, par
                while q and q.GetPath() != Sdf.Path("/"):
                    if str(q.GetPath()) in pos:
                        anc = q
                        break
                    q = q.GetParent()
                it["anc"] = pos[str(anc.GetPath())] if anc else None
                it["rel"] = (np.linalg.inv(w0(anc)) @ Pw) if anc else Pw
                it["vis_now"] = None
            for it in order:                                            # 변환을 4x4 하나로 (세션 층에만)
                it["op"] = UsdGeom.Xformable(it["prim"]).MakeMatrixXform()
                it["img"] = UsdGeom.Imageable(it["prim"])
        self.order = order
        chk = "/World/Side%s/RobotW" % self.side
        cl = [p for p in self.paths if p.startswith(chk)]
        if cl and both:
            pr = st.GetPrimAtPath(cl[0].replace("/World/Side%s/" % self.side, "/World/Side%s/" % self.other, 1))
            if pr:
                e = float(np.linalg.norm((S @ self.W[0, idx[cl[0]]])[:3, 3] - w0(pr)[:3, 3]))
                print(TAG, "left-right mirror check: %s differs %.1f mm from the mirrored left part" % (pr.GetName(), 1000 * e))
        print(TAG, "replay %s: %s, %.0f s, %d samples, %d moving parts (%d mirrored to side %s), speed x%.1f" % (
            os.path.basename(run), self.car, self.tt[-1], len(self.tt), len(order), sum(1 for it in order if it["mode"] != "own"), self.other, self.speed))
        self.k_min = int(np.searchsorted(self.tt, 0.5))                # 맨 앞 기록(물리가 자세를 쓰기 전)은 차체·휠·공구 자세가 어긋나 있으므로 건너뜀
        self.t = float(self.tt[self.k_min])
        self.apply(self.k_min)
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.on_update, name="demo_v11")
        tl.play()                                                       # 물리는 꺼져 있음. 카메라 그림이 계속 나오게 재생 상태로 둠

    # ------------------------------------------------------------------
    def pose_at(self, k, a):
        """기록 k-1 과 k 사이를 a(0~1) 만큼 보간한 월드 자세 [물체, 4, 4]. 기록 간격(cell_v11 rec_dt, 기본 0.1 s)보다 화면이 자주 그려져도 부드럽게"""
        if a is None or k <= 0 or a >= 1.0:
            return self.W[k]
        A, B = self.W[k - 1], self.W[k]
        M = A + (B - A) * a
        Ra, Rb, R = A[:, :3, :3], B[:, :3, :3], M[:, :3, :3]
        s = np.linalg.norm(Ra, axis=1) * (1 - a) + np.linalg.norm(Rb, axis=1) * a       # 열마다 크기(스케일) 보간
        c0 = R[:, :, 0] / np.linalg.norm(R[:, :, 0], axis=1, keepdims=True)              # 회전은 직교화 (간격이 짧아 각도가 작음)
        c1 = R[:, :, 1] - (c0 * R[:, :, 1]).sum(1, keepdims=True) * c0
        c1 /= np.linalg.norm(c1, axis=1, keepdims=True)
        c2 = np.cross(c0, c1) * np.sign((np.cross(Ra[:, :, 0], Ra[:, :, 1]) * Ra[:, :, 2]).sum(1, keepdims=True))
        M[:, :3, :3] = np.stack([c0, c1, c2], axis=2) * s[:, None, :]
        return M

    def apply(self, k, a=None):
        Wk = self.pose_at(k, a)
        Wn = [None] * len(self.order)
        with Usd.EditContext(self.stage, self.sl):
            with Sdf.ChangeBlock():
                for n, it in enumerate(self.order):
                    TL = Wk[it["i"]]
                    if it["mode"] == "own":
                        T = TL
                    elif it["mode"] == "disp":
                        T = self.S @ (TL @ it["iL0"]) @ self.S @ it["T0"]
                    elif it["mode"] == "refl":
                        T = self.S @ TL @ self.F
                    else:
                        j = next((m for m, o in enumerate(self.order) if o["path"] == it["of"]), None)
                        T = Wn[j] if j is not None and Wn[j] is not None else self.S @ TL @ self.F
                    Wn[n] = T
                    Pw = (Wn[it["anc"]] @ it["rel"]) if it["anc"] is not None else it["rel"]
                    it["op"].Set(_gf(np.linalg.inv(Pw) @ T))
                    v = bool(self.vis[k, it["i"]])
                    if v != it["vis_now"]:
                        (it["img"].MakeVisible if v else it["img"].MakeInvisible)()
                        it["vis_now"] = v
        self.k_last = k

    CAMS = {"gripper": "/World/Side%s/RobotW/WheelGripper/base/D455/Camera_OmniVision_OV9782_Color", "nutrunner": "/World/Side%s/RobotN/Tool/D455/Camera_OmniVision_OV9782_Color"}

    def on_update(self, e):
        try:
            self.frame += 1
            try:
                dt = float(e.payload["dt"])
            except Exception:  # noqa: BLE001
                dt = 1.0 / 60.0
            if self.shot is not None:                                   # 촬영 중에는 시간을 멈춤 (그림이 흔들리지 않게)
                self.do_shot()
            elif not self.pause:
                self.t += self.speed * min(dt, 0.1)
                k = int(np.searchsorted(self.tt, self.t))
                if k >= len(self.tt):
                    if self.loop:
                        self.t, self.ev_i, k = float(self.tt[self.k_min]), 0, self.k_min
                    else:
                        self.apply(len(self.tt) - 1)
                        print(TAG, "replay finished (%.0f s of work shown)" % self.tt[-1])
                        self.stop(False)
                        return
                a = None
                if k > 0:
                    a = float((self.t - self.tt[k - 1]) / max(1e-6, self.tt[k] - self.tt[k - 1]))
                if k != self.k_last or a is not None:                  # 기록 사이도 보간해서 매 화면 갱신
                    self.apply(k, a)
                while self.ev_i < len(self.events) and float(self.events[self.ev_i][0]) <= self.t:
                    r = self.events[self.ev_i]
                    self.ev_i += 1
                    print("[cell_v11] t=%6.1f %s %s" % (float(r[0]), r[1], r[4]))
                    if self.shots and self.ros and str(r[2]).startswith("look_"):
                        self.shot = {"kind": r[2], "c": r[3], "n": 0, "cam": "nutrunner" if r[2] in ("look_nuts", "look_hub", "look_tighten") else "gripper", "t": float(r[0])}
            if self.ros and self.frame % 6 == 0 and self.shot is None:
                self.stream()
        except Exception as ex:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            print(TAG, "stopped on error:", ex)
            self.stop(False)

    def stream(self):
        try:
            import ros_bridge_v11 as RB
            import vision_capture as VC
            if not RB.init():
                self.ros = False
                return
            for camn, path in self.CAMS.items():
                got = VC.grab_rgbd(path % self.side, (640, 400))
                if got is not None:
                    RB.publish_stream(camn, got[0], self.t, got[1])
        except Exception as ex:  # noqa: BLE001
            print(TAG, "camera stream off:", ex)
            self.ros = False

    def do_shot(self):
        """기록된 촬영 순간: 큰 그림(1280x800 컬러+깊이)을 ROS 2 로 내보냄 -> 비전 노드가 인식 결과·여유 공간을 그려 돌려줌"""
        s = self.shot
        try:
            import ros_bridge_v11 as RB
            import vision_capture as VC
            path = self.CAMS[s["cam"]] % self.side
            if s["n"] == 0:
                VC.open_cam(path)
            s["n"] += 1
            if s["n"] < 12:
                return
            got = VC.grab(path)
            if got is None and s["n"] < 90:
                return
            if got is not None and RB.init():
                rgb, dep, K, T_wc = got
                self.shot_id = getattr(self, "shot_id", 0) + 1
                RB.publish_shot(s["cam"], rgb, dep, K, T_wc, s["t"], {"id": self.shot_id, "kind": s["kind"], "car": self.car, "corner": s["c"]})
            VC.close_cam(path)
        except Exception as ex:  # noqa: BLE001
            print(TAG, "shot skipped:", ex)
        self.shot = None

    def stop(self, stop_timeline=True):
        self.sub = None
        if stop_timeline:
            omni.timeline.get_timeline_interface().stop()


def save_demo(name, run=None):
    """실행 기록을 이름 붙여 따로 저장 (demos/<이름>/): 재생에 필요한 기록과 요약·이벤트·크리티컬 패스만 복사. 재생: play_demo("<이름>")"""
    import shutil
    run = latest_run() if run is None else (run if os.path.isabs(run) else D11 + "/runs/" + run)
    dst = D11 + "/demos/" + name
    os.makedirs(dst, exist_ok=True)
    for f in ("replay.npz", "summary.json", "events.csv", "critical_path.txt", "critical_path.csv", "vision.csv", "console.txt"):
        if os.path.exists(run + "/" + f):
            shutil.copy2(run + "/" + f, dst + "/" + f)
    open(dst + "/source.txt", "w").write(os.path.basename(run) + "\n")
    print(TAG, "saved demo '%s' from %s" % (name, os.path.basename(run)))
    return dst


def list_demos():
    return sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(D11 + "/demos/*/replay.npz"))


def play_demo(run=None, speed=1.0, both=True, loop=False, ros=True, shots=True):
    old = _state.get("demo")
    if old is not None:
        old.sub = None
    d = Demo(run, speed, both, loop, ros, shots)
    _state["demo"] = d
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        L = d.L
        set_camera_view(eye=[L.CX, 6.3, 5.2], target=[L.CX, -0.9, 0.6], camera_prim_path="/OmniverseKit_Persp")
    except Exception:  # noqa: BLE001
        pass
    return d
