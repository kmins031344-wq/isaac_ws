# -*- coding: utf-8 -*-
"""
타이어 교체 셀 모니터 (웹 UI) - v14

■ Isaac Sim 안에서 (셀을 불러온 뒤, Script Editor 또는 MCP):
    import web_ui_v14; web_ui_v14.start()          # 기본 포트 8014
  브라우저:  http://<PC1 주소>:8014     (같은 네트워크의 다른 PC·휴대폰에서도 열림)
  끄기:      web_ui_v14.stop()

■ Isaac 없이 화면만 미리 보기 (계획 파일을 시간대로 재생, 탑뷰 영상 없음):
    python3 web_ui_v14.py --demo [--car grandeur_gn7] [--wheels 2] [--speed 4] [--port 8014]

하는 일
  - 탑뷰 실시간 영상: 셀 위에 내려다보는 카메라(/World/WebUI/TopCam, 세션 레이어)를 만들어 JPEG 로 보냄 (보는 사람이 있을 때만 렌더링)
  - 작업 순서: 계획 단계(plans/*_steps_L.csv)가 시작·끝나는 대로, 셀 이벤트(ctl.evrows)가 생기는 대로 로그에 쌓음
  - 라이트 커튼: 빔이 켜져 있는지(펜스가 다 펴졌을 때) + 빔 면에 물체가 있는지. 감지되면 셀 정지(타임라인 일시정지), 사람이 '재개'를 눌러야 다시 움직임
      * 셀(cell_v14)에는 빔 감지 로직이 없어서 여기서 위치만 보고 판단하는 간단한 방식임 (안전 PLC 를 흉내 낸 것, 정지시간 등은 모델에 없음)
      * 감지 대상: /World/Intruder 아래 물체(침입 시험용). 휠이 컨베이어 개구부 빔을 지나가는 것은 '뮤팅'으로 표시만 함
  - 차종 선택: 고르면 지금 작업을 멈추고 그 차로 처음부터 다시 시작
  - 비상정지: 타임라인 일시정지 (로봇은 그 자리에서 멈춤). '재개'로 이어서 진행
주의: 포트가 네트워크에 열립니다. 같은 네트워크의 누구나 비상정지·차종 변경을 누를 수 있습니다.
"""
import csv
import io
import json
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = "[web_ui_v14]"

# 탑뷰 카메라가 보는 범위 [m] (정사영). 왼쪽 작업 구역(로봇 2대·컨베이어·작업자 자리)과 차량 진입부가 들어오게
TOP_VIEW = {"cx": 0.50, "cy": -2.20, "width_m": 14.4, "height_m": 11.2, "z": 15.0, "res": (900, 700), "hz": 5.0, "quality": 80}

CAR_LABEL = {"avante_cn7": "아반떼 (CN7)", "k5_dl3": "K5 (DL3)", "grandeur_gn7": "그랜저 (GN7)", "k9_rj": "K9 (RJ)"}
ACTOR = {"fence": "펜스", "nut_robot": "너트 로봇", "wheel_robot": "휠 로봇", "worker": "작업자", "conveyor": "컨베이어", "balancer": "밸런서"}
CORNER = {"FL": "앞바퀴", "RL": "뒷바퀴", "FR": "앞바퀴(오른쪽)", "RR": "뒷바퀴(오른쪽)"}

_S = globals().get("_S") or {
    "lock": threading.Lock(), "srv": None, "thread": None, "sub": None, "cmds": [], "jpg": None, "jpg_t": 0.0, "seen": 0.0,
    "state": {"connected": False, "status": "offline", "status_text": "Isaac 연결 안 됨"}, "log": [], "rev": 0, "nid": 0,
    "run": None, "ev_i": 0, "steps": [], "steps_key": None, "last_t": 0.0, "estop": False, "trip": None, "intruder": None,
    "next": 0.0, "next_jpg": 0.0, "pending": None, "cam_open": False, "demo": None,
}


# ---------------------------------------------------------------------------------------------- 로그
def _log(kind, text, actor="", state="", key=None):
    """kind: step | event | sys | alarm"""
    _S["nid"] += 1
    e = {"id": _S["nid"], "wall": time.strftime("%H:%M:%S"), "kind": kind, "actor": actor, "text": text, "state": state, "n": 1}
    last = _S["log"][-1] if _S["log"] else None
    if kind == "event" and last and last["kind"] == "event" and last["text"] == text:      # 같은 줄이 연달아 오면 (너트 5개 등) 한 줄로
        last["n"] += 1
    else:
        if key is not None:
            e["key"] = key
        _S["log"].append(e)
        del _S["log"][:-400]
    _S["rev"] += 1
    return e


def _num(pat, note):
    m = re.search(pat, note or "")
    return m.group(1) if m else None


def ev_text(kind, corner, note):
    """셀 이벤트 한 줄 -> 화면에 보일 글 (None = 안 보임)"""
    c = CORNER.get(corner, "")
    pre = (c + " ") if c else ""
    note = note or ""
    if kind == "scan_start":
        return "차량 스캔 시작"
    if kind == "scan_end":
        wb, rim = _num(r"wheelbase ([\d.]+) m", note), _num(r"rim ([\d.]+) in", note)
        return "차량 스캔 완료" + (" · 휠베이스 %s m" % wb if wb else "") + (" · 림 %s 인치" % rim if rim else "")
    looks = {"look_nuts": "너트 5개 촬영", "look_wheel": "휠 정면 촬영", "look_hub": "휠 뺀 허브 스터드 촬영", "look_in": "반입 컨베이어 위 휠 촬영",
             "look_seat": "장착 상태 촬영", "look_tighten": "조이기 직전 촬영", "look_changer": "탈착기 위 휠 촬영", "look_bal": "밸런서의 휠 촬영"}
    if kind in looks:
        return pre + looks[kind]
    if kind in ("ros_vision", "vision"):
        mx = _num(r"nuts max ([\d.]+) mm", note)
        return "PC2 비전 결과 수신" + (" · 너트 위치 오차 최대 %s mm" % mx if mx else "")
    if kind == "vision_wait":
        if "not running" in note:
            return "PC2 비전 노드가 꺼져 있음 → 셀 대기"
        if "sent again" in note:
            return "PC2 비전 응답 없음 → 촬영 다시 보냄"
        return "PC2 비전 응답 대기 중"
    if kind == "clearance":
        need, free = _num(r"need (\d+) mm", note), _num(r"is (\d+) mm min", note)
        ok = "OK" in note
        return "조 여유 공간 확인" + (" · %s mm (필요 %s mm)" % (free, need) if need and free else "") + (" → 통과" if ok else " → 부족")
    if kind == "seat_check":
        return pre + ("장착 확인: 정상" if "-> seated" in note else "장착 확인: 이상 → 정지")
    if kind == "nut_seat":
        tq = _num(r"to (\d+) N", note)
        return pre + "너트 조임" + (" %s N·m" % tq if tq else "")
    simple = {"nut_engage": "소켓이 너트를 묾", "nut_free": "너트 풀림", "clamp_off": "너트 5개 해체 완료 (휠은 스터드에 걸려 있음)",
              "clamp_on": "너트 체결 완료", "grip": "휠 파지 (조 4개)", "studs_off": "휠이 스터드에서 빠짐", "rest": "반출 컨베이어에 내려놓음",
              "change_start": "작업자: 타이어 교체 시작", "tire_swap": "탈착기: 새 타이어로 교체", "change_end": "교체 끝 → 반입 컨베이어 도착",
              "studs_on": "스터드 끝에 정렬", "seated": "휠이 허브에 장착됨", "ungrip": "그리퍼 열림", "resume": "작업 재개"}
    if kind in simple:
        return pre + simple[kind] if kind not in ("change_start", "tire_swap", "change_end", "resume", "head_set") else simple[kind]
    return None


def load_steps(car, wheels):
    key = (car, int(wheels))
    if _S["steps_key"] == key:
        return _S["steps"]
    rows = []
    p = os.path.join(HERE, "plans", "%s_%dw_steps_L.csv" % key)
    try:
        with open(p, encoding="utf-8-sig") as f:
            for i, r in enumerate(csv.DictReader(f)):
                rows.append({"i": i, "actor": r["actor"], "step": r["step"], "wheel": r.get("wheel", ""), "t0": float(r["t_start"]), "t1": float(r["t_end"]), "st": 0})
    except Exception as ex:  # noqa: BLE001
        print(TAG, "steps file not read:", p, ex)
    rows.sort(key=lambda r: (r["t0"], r["i"]))
    _S["steps"], _S["steps_key"] = rows, key
    return rows


def feed(car, wheels, t, done, evrows):
    """계획 시각 t 와 셀 이벤트로 로그를 채움 (락 안에서 부름)"""
    run = (car, int(wheels))
    if _S["run"] != run or t < _S["last_t"] - 1.0:                     # 차가 바뀌었거나 처음으로 돌아감 -> 새 작업
        _S["run"], _S["ev_i"], _S["steps_key"] = run, 0, None
        _S["log"].clear()
        _S["trip"] = None
        _log("sys", "새 작업: %s · 바퀴 %d개" % (CAR_LABEL.get(car, car), int(wheels)))
    _S["last_t"] = t
    steps = load_steps(car, wheels)
    for s in steps:
        if s["st"] == 0 and t >= s["t0"] and t > 0.0:
            s["st"] = 1
            who = ACTOR.get(s["actor"], s["actor"])
            if int(wheels) == 4 and s["wheel"] in ("0", "1"):           # 앞·뒤를 다 하는 작업이면 어느 바퀴인지 붙임
                who += " · " + ("앞" if s["wheel"] == "0" else "뒤")
            s["e"] = _log("step", s["step"], who, "run")
        if s["st"] == 1 and (t >= s["t1"] or done):
            s["st"] = 2
            s["e"]["state"] = "done"
            _S["rev"] += 1
    while _S["ev_i"] < len(evrows):
        r = evrows[_S["ev_i"]]
        _S["ev_i"] += 1
        try:
            txt = ev_text(str(r[2]), str(r[3]), str(r[4]) if len(r) > 4 else "")
        except Exception:  # noqa: BLE001
            txt = None
        if txt:
            _log("event", txt)
    n_done = sum(1 for s in steps if s["st"] == 2)
    return n_done, len(steps)


# ---------------------------------------------------------------------------------------------- HTTP
class H(BaseHTTPRequestHandler):
    def log_message(self, *a):  # noqa: D401
        pass

    def _send(self, code, body=b"", ctype="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if body:
            self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            try:
                with open(os.path.join(HERE, "web_ui", "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            except Exception as ex:  # noqa: BLE001
                return self._send(500, ("web_ui/index.html 을 못 읽음: %r" % ex).encode("utf-8"), "text/plain; charset=utf-8")
        if u.path == "/api/state":
            rev = int((parse_qs(u.query).get("rev") or ["-1"])[0])
            with _S["lock"]:
                _S["seen"] = time.time()
                st = dict(_S["state"])
                st["rev"] = _S["rev"]
                if rev != _S["rev"]:
                    st["log"] = [{k: v for k, v in e.items() if k != "key"} for e in _S["log"]]
            return self._send(200, json.dumps(st, ensure_ascii=False).encode("utf-8"))
        if u.path == "/top.jpg":
            with _S["lock"]:
                _S["seen"] = time.time()
                jpg = _S["jpg"]
            if not jpg:
                return self._send(204)
            return self._send(200, jpg, "image/jpeg")
        return self._send(404)

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n).decode("utf-8")) if n else {}
        except Exception:  # noqa: BLE001
            body = {}
        cmd = u.path.replace("/api/", "")
        if cmd not in ("estop", "resume", "car", "intrude"):
            return self._send(404)
        if cmd == "car" and body.get("car") not in CAR_LABEL:
            return self._send(400, json.dumps({"ok": False, "msg": "모르는 차종"}, ensure_ascii=False).encode("utf-8"))
        with _S["lock"]:
            _S["cmds"].append((cmd, body))
        return self._send(200, b'{"ok": true}')


def _serve(port):
    if _S["srv"] is not None:
        return
    srv = ThreadingHTTPServer(("0.0.0.0", int(port)), H)
    srv.daemon_threads = True
    th = threading.Thread(target=srv.serve_forever, daemon=True, name="web_ui_v14")
    th.start()
    _S["srv"], _S["thread"] = srv, th
    print(TAG, "http://localhost:%d  (다른 기기: http://<이 PC 주소>:%d)" % (port, port))


# ---------------------------------------------------------------------------------------------- Isaac 쪽
def _ctl():
    m = sys.modules.get("cell_v14")
    c = m._state.get("ctl") if m is not None and hasattr(m, "_state") else None
    return m, c


def _zones(L):
    """라이트 커튼 면 (왼쪽 작업 구역): 이름, 축, 면 위치, 범위"""
    return {"front": {"name": "차량 진입부", "axis": 1, "at": L.FENCE_Y[1], "lo": L.FENCE_X[0], "hi": L.FENCE_X[1], "path": "front_curtain"},
            "handover": {"name": "컨베이어 개구부", "axis": 0, "at": L.BEAM_X, "lo": -L.TUNNEL_Y[1], "hi": -L.TUNNEL_Y[0], "path": "handover_0"}}


def _in_zone(z, p, half=0.30):
    a = z["axis"]
    return abs(p[a] - z["at"]) <= half and z["lo"] <= p[1 - a] <= z["hi"] and p[2] < 2.2


def _curtains(m, ctl, stage):
    from pxr import UsdGeom
    out, hit = [], None
    xc = UsdGeom.XformCache()

    def pos(prim):
        t = xc.GetLocalToWorldTransform(prim).ExtractTranslation()
        return (float(t[0]), float(t[1]), float(t[2]))
    intr = stage.GetPrimAtPath("/World/Intruder")
    ips = [pos(c) for c in intr.GetChildren()] if intr and intr.IsValid() else []
    veh = stage.GetPrimAtPath("/World/Car/Vehicle")
    wps = [pos(c) for c in veh.GetChildren() if c.GetName().startswith("Wheel_")] if veh and veh.IsValid() else []
    for key, z in _zones(m.L).items():
        bp = next((b for b in ctl.fence.get("beams", []) if z["path"] in b), None)
        prim = stage.GetPrimAtPath(bp) if bp else None
        armed = bool(prim and prim.IsValid() and UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible)
        blocked = any(_in_zone(z, p) for p in ips)
        muted = key == "handover" and any(_in_zone(z, p, 0.40) for p in wps)
        if not armed:
            st, tx = "off", "꺼짐 (펜스 열림)"
        elif blocked:
            st, tx = "trip", "감지"
            hit = hit or key
        elif muted:
            st, tx = "mute", "휠 통과 중 (뮤팅)"
        else:
            st, tx = "ok", "정상"
        out.append({"key": key, "name": z["name"], "state": st, "text": tx})
    return out, hit


def _topcam(stage, on):
    """탑뷰 카메라를 만들고 (세션 레이어) 한 장 받아 JPEG 로. 보는 사람이 없으면 렌더 제품을 닫음"""
    import vision_capture as VC
    path, res = "/World/WebUI/TopCam", tuple(TOP_VIEW["res"])
    if not on:
        if _S["cam_open"]:
            try:
                VC.close_cam(path, res)
            except Exception:  # noqa: BLE001
                pass
            _S["cam_open"] = False
        return
    from pxr import Gf, Usd, UsdGeom
    if not stage.GetPrimAtPath(path):
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            cam = UsdGeom.Camera.Define(stage, path)
            cam.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
            cam.CreateHorizontalApertureAttr(TOP_VIEW["width_m"] * 10.0)      # 정사영: 조리개 값은 씬 단위의 1/10
            cam.CreateVerticalApertureAttr(TOP_VIEW["height_m"] * 10.0)
            cam.CreateClippingRangeAttr(Gf.Vec2f(0.5, 60.0))
            xf = UsdGeom.Xformable(cam.GetPrim())
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(TOP_VIEW["cx"], TOP_VIEW["cy"], TOP_VIEW["z"]))   # 회전 없음 = 아래(-z)를 봄, 화면 위쪽 = +y (차량 진입부)
    rgb = VC.grab_rgb(path, res)
    _S["cam_open"] = True
    if rgb is None:
        return
    try:
        from PIL import Image
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, "JPEG", quality=int(TOP_VIEW["quality"]))
        jpg = buf.getvalue()
    except Exception:  # noqa: BLE001
        import cv2
        jpg = cv2.imencode(".jpg", rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, int(TOP_VIEW["quality"])])[1].tobytes()
    with _S["lock"]:
        _S["jpg"], _S["jpg_t"] = jpg, time.time()


def set_top(cx=None, cy=None, width_m=None, height_m=None):
    """탑뷰 범위 바꾸기 (다음 프레임부터). 예: web_ui_v14.set_top(width_m=18)"""
    for k, v in (("cx", cx), ("cy", cy), ("width_m", width_m), ("height_m", height_m)):
        if v is not None:
            TOP_VIEW[k] = float(v)
    try:
        import omni.usd
        from pxr import Usd
        st = omni.usd.get_context().get_stage()
        with Usd.EditContext(st, st.GetSessionLayer()):
            st.RemovePrim("/World/WebUI/TopCam")
    except Exception as ex:  # noqa: BLE001
        print(TAG, ex)


def intruder(zone=None):
    """침입 시험: 빔 면에 사람 크기 상자를 세움 ("front" | "handover"), None = 치움"""
    with _S["lock"]:
        _S["cmds"].append(("intrude", {"zone": zone}))


def _do_intrude(m, stage, zone):
    from pxr import Gf, Usd, UsdGeom
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        if stage.GetPrimAtPath("/World/Intruder"):
            stage.RemovePrim("/World/Intruder")
        _S["intruder"] = None
        z = _zones(m.L).get(zone or "")
        if z is None:
            return
        UsdGeom.Xform.Define(stage, "/World/Intruder")
        cube = UsdGeom.Cube.Define(stage, "/World/Intruder/person")
        cube.CreateSizeAttr(1.0)
        cube.CreateDisplayColorAttr([Gf.Vec3f(0.95, 0.25, 0.2)])
        mid = 0.5 * (z["lo"] + z["hi"])
        p = [0.0, 0.0, 0.85]
        p[z["axis"]], p[1 - z["axis"]] = z["at"], mid
        xf = UsdGeom.Xformable(cube.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(*p))
        xf.AddScaleOp().Set(Gf.Vec3f(0.45, 0.45, 1.7))
        _S["intruder"] = zone


def _tick(_e=None):
    now = time.time()
    if now < _S["next"]:
        return
    _S["next"] = now + 0.2
    try:
        import omni.timeline
        import omni.usd
        m, ctl = _ctl()
        tl = omni.timeline.get_timeline_interface()
        stage = omni.usd.get_context().get_stage()
        with _S["lock"]:
            cmds, _S["cmds"] = _S["cmds"], []
            watching = now - _S["seen"] < 3.0
        if ctl is None or stage is None or not getattr(ctl, "ready", True) and ctl.car_key is None:
            with _S["lock"]:
                _S["state"] = {"connected": True, "status": "idle", "status_text": "셀을 불러오지 않음 (reload_v14 먼저)", "cars": CAR_LABEL}
            return
        # ---- 명령
        for cmd, b in cmds:
            if cmd == "estop":
                if not _S["estop"]:
                    _S["estop"] = True
                    tl.pause()
                    with _S["lock"]:
                        _log("alarm", "비상정지 눌림 → 셀 정지")
            elif cmd == "resume":
                _, hit = _curtains(m, ctl, stage)
                with _S["lock"]:
                    if hit:
                        _log("alarm", "재개 불가: 라이트 커튼에 아직 물체가 있음")
                    elif _S["estop"] or _S["trip"]:
                        _S["estop"], _S["trip"] = False, None
                        _log("sys", "작업자 확인 → 재개")
                        tl.play()
            elif cmd == "car":
                ctl.car_req = b["car"]
                if int(b.get("wheels") or 0) in (2, 4):
                    ctl.n_wheels = int(b["wheels"])
                _S["estop"], _S["trip"] = False, None
                tl.stop()                                             # 정지 -> cell_v14 가 몇 프레임 뒤 그 차를 고르고 계획을 읽음
                _S["pending"] = {"car": b["car"], "play_at": now + 2.0}
            elif cmd == "intrude":
                _do_intrude(m, stage, b.get("zone"))
        pend = _S["pending"]
        if pend and now >= pend["play_at"]:
            if ctl.car_key == pend["car"] and getattr(ctl, "ready", True):
                _S["pending"] = None
                tl.play()
            elif now > pend["play_at"] + 15.0:
                _S["pending"] = None
        # ---- 라이트 커튼
        curt, hit = _curtains(m, ctl, stage)
        if hit and tl.is_playing() and not _S["trip"]:
            tl.pause()
            nm = next(c["name"] for c in curt if c["key"] == hit)
            _S["trip"] = {"zone": hit, "name": nm, "wall": time.strftime("%H:%M:%S")}
            with _S["lock"]:
                _log("alarm", "라이트 커튼 감지: %s → 셀 정지" % nm)
        if _S["trip"]:
            for c in curt:
                if c["key"] == _S["trip"]["zone"]:
                    c["text"] = ("감지" if c["state"] == "trip" else "해제됨, 재개 대기") + " · %s · 셀 정지" % _S["trip"]["wall"]
                    c["state"] = "trip"
        # ---- 상태
        t, done = float(ctl.t), bool(ctl.done)
        playing = bool(tl.is_playing())
        hold = bool(ctl.__dict__.get("_hold"))
        with _S["lock"]:
            n_done, n_all = feed(ctl.car_key, ctl.n_wheels, t, done, ctl.evrows)
            if done and not _S.get("done_logged"):
                _S["done_logged"] = True
                _log("sys", "작업 완료")
            if not done:
                _S["done_logged"] = False
            if _S["estop"]:
                status, text = "estop", "비상정지"
            elif _S["trip"]:
                status, text = "estop", "라이트 커튼 정지"
            elif getattr(ctl, "paused", False):
                status, text = "estop", "제어기 오류로 정지"
            elif done:
                status, text = "done", "작업 완료"
            elif pend:
                status, text = "wait", "차종 바꾸는 중"
            elif playing and hold:
                status, text = "wait", "PC2 비전 대기"
            elif playing:
                status, text = "run", "진행 중"
            elif t > 0.0:
                status, text = "pause", "일시정지"
            else:
                status, text = "idle", "대기 (시작 전)"
            _S["state"] = {"connected": True, "status": status, "status_text": text, "car": ctl.car_key, "car_label": CAR_LABEL.get(ctl.car_key, ctl.car_key),
                           "wheels": int(ctl.n_wheels), "cars": CAR_LABEL, "curtains": curt, "estop": bool(_S["estop"] or _S["trip"]), "n_done": n_done, "n_all": n_all,
                           "intruder": _S["intruder"], "has_video": True}
        # ---- 탑뷰
        if watching and now >= _S["next_jpg"]:
            _S["next_jpg"] = now + 1.0 / max(1.0, float(TOP_VIEW["hz"]))
            _topcam(stage, True)
        elif not watching:
            _topcam(stage, False)
    except Exception as ex:  # noqa: BLE001
        if now - _S.get("err_t", 0.0) > 10.0:
            _S["err_t"] = now
            import traceback
            traceback.print_exc()
            print(TAG, "tick error:", ex)


def start(port=8014):
    """Isaac Sim 안에서 부름"""
    import omni.kit.app
    _serve(port)
    _S["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_tick, name="web_ui_v14")
    return "http://localhost:%d" % port


def stop():
    _S["sub"] = None
    if _S["demo"]:
        _S["demo"]["stop"] = True
    if _S["srv"] is not None:
        _S["srv"].shutdown()
        _S["srv"].server_close()
        _S["srv"] = None
    print(TAG, "stopped")


# ---------------------------------------------------------------------------------------------- 데모 (Isaac 없이)
def _demo(car, wheels, speed):
    import numpy as np
    d = _S["demo"] = {"stop": False}
    st = {"car": car, "wheels": wheels, "t": 0.0, "play": True, "estop": False, "trip": None, "intr": None, "ev": [], "evsrc": [], "t_end": 0.0}

    def load():
        z = np.load(os.path.join(HERE, "plans", "%s_%dw.npz" % (st["car"], st["wheels"])), allow_pickle=True)
        meta = json.loads(str(z["L_meta"]))
        cs = ["FL", "RL"]
        st["evsrc"] = sorted(([e["t"], "L", e["kind"], cs[int(e["w"])] if "w" in e else "", ""] for e in meta["events"]), key=lambda r: r[0])
        st["t_end"], st["marks"] = float(meta["marks"]["end"]), meta["marks"]
        st["t"], st["ev"] = 0.0, []
    load()
    last = time.time()
    while not d["stop"]:
        time.sleep(0.2)
        now = time.time()
        dt, last = now - last, now
        with _S["lock"]:
            cmds, _S["cmds"] = _S["cmds"], []
            for cmd, b in cmds:
                if cmd == "estop" and not st["estop"]:
                    st["estop"] = True
                    _log("alarm", "비상정지 눌림 → 셀 정지")
                elif cmd == "resume":
                    if st["intr"]:
                        _log("alarm", "재개 불가: 라이트 커튼에 아직 물체가 있음")
                    elif st["estop"] or st["trip"]:
                        st["estop"], st["trip"] = False, None
                        _log("sys", "작업자 확인 → 재개")
                elif cmd == "car":
                    st["car"], st["wheels"] = b["car"], int(b.get("wheels") or st["wheels"])
                    st["estop"], st["trip"] = False, None
                    load()
                    _S["last_t"] = 1e9                                   # 새 작업으로
                elif cmd == "intrude":
                    st["intr"] = b.get("zone") if b.get("zone") in ("front", "handover") else None
            done = st["t"] >= st["t_end"]
            armed = st["marks"]["deployed"] <= st["t"] < st["marks"]["parked"]
            if st["intr"] and armed and not st["trip"] and not done:
                nm = {"front": "차량 진입부", "handover": "컨베이어 개구부"}[st["intr"]]
                st["trip"] = {"zone": st["intr"], "wall": time.strftime("%H:%M:%S")}
                _log("alarm", "라이트 커튼 감지: %s → 셀 정지" % nm)
            if not (st["estop"] or st["trip"] or done):
                st["t"] = min(st["t_end"], st["t"] + dt * speed)
            while st["evsrc"] and st["evsrc"][0][0] <= st["t"]:
                st["ev"].append(st["evsrc"].pop(0))
            n_done, n_all = feed(st["car"], st["wheels"], st["t"], done, st["ev"])
            if done and not _S.get("done_logged"):
                _S["done_logged"] = True
                _log("sys", "작업 완료")
            if not done:
                _S["done_logged"] = False
            curt = []
            for k, nm in (("front", "차량 진입부"), ("handover", "컨베이어 개구부")):
                if st["trip"] and st["trip"]["zone"] == k:
                    curt.append({"key": k, "name": nm, "state": "trip", "text": ("감지" if st["intr"] == k else "해제됨, 재개 대기") + " · %s · 셀 정지" % st["trip"]["wall"]})
                elif not armed:
                    curt.append({"key": k, "name": nm, "state": "off", "text": "꺼짐 (펜스 열림)"})
                else:
                    curt.append({"key": k, "name": nm, "state": "ok", "text": "정상"})
            status, text = ("estop", "비상정지") if st["estop"] else ("estop", "라이트 커튼 정지") if st["trip"] else ("done", "작업 완료") if done else ("run", "진행 중")
            _S["state"] = {"connected": True, "demo": True, "status": status, "status_text": text + " · 데모", "car": st["car"], "car_label": CAR_LABEL[st["car"]],
                           "wheels": st["wheels"], "cars": CAR_LABEL, "curtains": curt, "estop": bool(st["estop"] or st["trip"]), "n_done": n_done, "n_all": n_all,
                           "intruder": st["intr"], "has_video": False}


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true", help="Isaac 없이 계획 파일을 재생해 화면만 확인")
    ap.add_argument("--car", default="grandeur_gn7", choices=list(CAR_LABEL))
    ap.add_argument("--wheels", type=int, default=2, choices=[2, 4])
    ap.add_argument("--speed", type=float, default=4.0)
    ap.add_argument("--port", type=int, default=8014)
    a = ap.parse_args()
    if not a.demo:
        print(__doc__)
        sys.exit(0)
    _serve(a.port)
    try:
        _demo(a.car, a.wheels, a.speed)
    except KeyboardInterrupt:
        pass
