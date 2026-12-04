# -*- coding: utf-8 -*-
"""
타이어 교체 모니터 (웹 UI) - v14

■ Isaac Sim 안에서 (셀을 불러온 뒤, Script Editor 또는 MCP):
    import web_ui_v14; web_ui_v14.start()          # 기본 포트 8014. 비전 노드도 같이 켬 (vision=False 면 안 켬)
  비전 노드: 켜고 4 초 동안 살아 있음 신호(/vision/heartbeat)를 기다려, 이미 돌고 있으면(다른 PC 등) 그대로 쓰고
            없으면 이 PC 에서 ../vision_pc2.sh 를 띄움 (창 없이, 결과는 웹 화면에) (isaacpjt/tire_cell/vision_pc2.sh). 로그 logs/vision_node_web.log
            web_ui_v14.stop() 하면 여기서 띄운 비전 노드도 끔
  브라우저:  http://<PC1 주소>:8014     (같은 네트워크의 다른 PC·휴대폰에서도 열림)
  끄기:      web_ui_v14.stop()

■ Isaac 없이 화면만 미리 보기 (계획 파일을 시간대로 재생, 탑뷰 영상 없음):
    python3 web_ui_v14.py --demo [--car grandeur_gn7] [--wheels 2] [--speed 4] [--port 8014]

하는 일
  - 그리퍼·너트러너 카메라: 로봇 D455 컬러 카메라를 480x300 으로 받아 JPEG 로 보냄 (보는 사람이 있을 때만)
  - 탑뷰 실시간 영상: 위에서 내려다보는 카메라(/World/WebUI/TopCam, 세션 레이어)를 만들어 JPEG 로 보냄 (보는 사람이 있을 때만 렌더링)
  - 작업 진행: 계획 단계(plans/*_steps_L.csv)를 6가지로만 보여 줌 (작업 시작, 로봇 이동 중, 너트러너 인식, 타이어 인식, 너트 작업 중, 너트 작업 완료)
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

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
TAG = "[web_ui_v14]"

# 탑뷰 카메라가 보는 범위 [m] (정사영). 왼쪽 작업 구역(로봇 2대·컨베이어·작업자 자리)과 차량 진입부가 들어오게
TOP_VIEW = {"cx": 0.50, "cy": -2.20, "width_m": 14.4, "height_m": 11.2, "z": 15.0, "res": (900, 700), "hz": 5.0, "quality": 80}

# 로봇 D455 컬러 카메라 (왼쪽 작업 구역). 해상도는 셀이 쓰는 것(320x200 송출, 640x400, 1280x800)과 겹치지 않게 따로
CAMS = {"gripper": "/World/SideL/RobotW/WheelGripper/base/D455/Camera_OmniVision_OV9782_Color",
        "nutrunner": "/World/SideL/RobotN/Tool/D455/Camera_OmniVision_OV9782_Color"}
CAM_RES = (480, 300)
DET_W = 640                # 마지막 촬영 결과 그림 가로 크기 (비전 노드가 보내는 1280x800 을 줄임)
ROBOT = {"wheel_robot": "그리퍼 로봇", "nut_robot": "너트러너 로봇"}

CAR_LABEL = {"avante_cn7": "아반떼 (CN7)", "k5_dl3": "K5 (DL3)", "grandeur_gn7": "그랜저 (GN7)", "k9_rj": "K9 (RJ)"}
ACTOR = {"fence": "펜스", "nut_robot": "너트 로봇", "wheel_robot": "휠 로봇", "worker": "작업자", "conveyor": "컨베이어", "balancer": "밸런서"}
CORNER = {"FL": "앞바퀴", "RL": "뒷바퀴", "FR": "앞바퀴(오른쪽)", "RR": "뒷바퀴(오른쪽)"}

_S = globals().get("_S") or {
    "lock": threading.Lock(), "srv": None, "thread": None, "sub": None, "cmds": [], "jpg": None, "jpg_t": 0.0, "seen": 0.0,
    "state": {"connected": False, "status": "offline", "status_text": "Isaac 연결 안 됨"}, "log": [], "rev": 0, "nid": 0,
    "run": None, "ev_i": 0, "steps": [], "steps_key": None, "last_t": 0.0, "estop": False, "trip": None, "intruder": None,
    "next": 0.0, "next_jpg": 0.0, "pending": None, "cam_open": False, "demo": None, "cam_jpg": {}, "cams_open": False, "det_jpg": {}, "det_until": {}, "dbg_node": None, "moverow": {}, "lastrow": {}, "started": False,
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
    simple = {"nut_engage": "소켓이 너트를 묾", "nut_store": "너트를 보관판에 조여 둠", "nut_fetch": "보관판의 너트를 소켓이 다시 묾", "nut_free": "너트 풀림", "clamp_off": "너트 5개 해체 완료 (휠은 스터드에 걸려 있음)",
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


def classify(actor, step):
    """계획 단계 -> (종류, 진행 중 글, 끝난 글). None = 안 보임"""
    if actor not in ROBOT:
        return None
    if "카메라" in step or "스캔" in step:
        lab = "너트러너 인식" if actor == "nut_robot" else "타이어 인식"
        return ("see", lab, lab)
    if "동시 풀기" in step:
        return ("nut", "너트 작업 중 · 풀기", "너트 작업 완료 · 풀기")
    if "동시 조임" in step:
        return ("nut", "너트 작업 중 · 조임", "너트 작업 완료 · 조임")
    if any(k in step for k in ("파지", "놓기", "조 간격", "PCD", "교체 대기")):
        return None
    return ("move", ROBOT[actor] + " 이동 중", ROBOT[actor] + " 이동")


def feed(car, wheels, t, done, evrows=None):
    """계획 시각 t 로 작업 진행 목록을 채움 (락 안에서 부름). 셀 이벤트는 쓰지 않음"""
    run = (car, int(wheels))
    if _S["run"] != run or t < _S["last_t"] - 1.0:                     # 차가 바뀌었거나 처음으로 돌아감 -> 새 작업
        _S["run"], _S["steps_key"], _S["started"], _S["moverow"], _S["lastrow"] = run, None, False, {}, {}
        _S["log"].clear()
        _S["trip"] = None
        _S["rev"] += 1
    _S["last_t"] = t
    if t > 0.0 and not _S["started"]:
        _S["started"] = True
        _log("sys", "작업 시작")
    steps = load_steps(car, wheels)
    for s in steps:
        if s["st"] == 0 and t >= s["t0"] and t > 0.0:
            s["st"] = 1
            c = classify(s["actor"], s["step"])
            if c is None:
                continue
            kind, txt_run, txt_done = c
            row = _S["moverow"].get(s["actor"]) if kind == "move" else None
            if row is not None and _S["lastrow"].get(s["actor"]) is row:   # 같은 로봇이 다른 표시 없이 이어서 움직이면 한 줄로
                row["_t1"] = max(row["_t1"], s["t1"])
                if row["state"] != "run":
                    row["state"], row["text"] = "run", txt_run
                _S["rev"] += 1
                continue
            e = _log("step", txt_run, "", "run")
            e["_t1"], e["_done"] = s["t1"], txt_done
            _S["lastrow"][s["actor"]] = e
            if kind == "move":
                _S["moverow"][s["actor"]] = e
    for e in _S["log"]:
        if e.get("state") == "run" and "_t1" in e and (t >= e["_t1"] or done):
            e["state"], e["text"] = "done", e["_done"]
            _S["rev"] += 1
    n_done = sum(1 for s in steps if s["st"] == 1 and t >= s["t1"])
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
                    st["log"] = [{k: v for k, v in e.items() if k != "key" and not k.startswith("_")} for e in _S["log"]]
            return self._send(200, json.dumps(st, ensure_ascii=False).encode("utf-8"))
        if u.path == "/top.jpg":
            with _S["lock"]:
                _S["seen"] = time.time()
                jpg = _S["jpg"]
            if not jpg:
                return self._send(204)
            return self._send(200, jpg, "image/jpeg")
        if u.path in ("/shot/gripper.jpg", "/shot/nutrunner.jpg"):        # 마지막 촬영 결과 (비전 노드 /<cam>/debug_image)
            with _S["lock"]:
                _S["seen"] = time.time()
                jpg = _S["det_jpg"].get(u.path[6:-4])
            if not jpg:
                return self._send(204)
            return self._send(200, jpg, "image/jpeg")
        if u.path in ("/cam/gripper.jpg", "/cam/nutrunner.jpg"):
            name = u.path[5:-4]
            with _S["lock"]:
                _S["seen"] = time.time()
                jpg = _S["cam_jpg"].get(name)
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
        if cmd not in ("estop", "resume", "car", "start", "intrude"):
            return self._send(404)
        if cmd in ("car", "start") and body.get("car") not in CAR_LABEL:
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


def _jpeg(rgb, quality):
    try:
        from PIL import Image
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, "JPEG", quality=int(quality))
        return buf.getvalue()
    except Exception:  # noqa: BLE001
        import cv2
        return cv2.imencode(".jpg", rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, int(quality)])[1].tobytes()


def _robotcams(stage, on):
    """그리퍼·너트러너 D455 컬러를 JPEG 로. 보는 사람이 없으면 렌더 제품을 닫음"""
    import vision_capture as VC
    if not on:
        if _S["cams_open"]:
            for path in CAMS.values():
                try:
                    VC.close_cam(path, CAM_RES)
                except Exception:  # noqa: BLE001
                    pass
            _S["cams_open"] = False
        return
    for name, path in CAMS.items():
        if not stage.GetPrimAtPath(path):
            continue
        rgb = VC.grab_rgb(path, CAM_RES)
        _S["cams_open"] = True
        if rgb is None:
            continue
        jpg = _jpeg(rgb, 75)
        with _S["lock"]:
            _S["cam_jpg"][name] = jpg
        _pub_jpg(name, jpg)


def _on_debug(cam, msg):
    """비전 노드의 결과 그림 (/<cam>/debug_image, rgb8) -> 줄여서 JPEG. 웹 화면 아래 칸 '마지막 촬영'에 계속 보여 줌"""
    try:
        import numpy as np
        im = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        if msg.encoding == "bgr8":
            im = im[..., ::-1]
        if im.shape[1] > DET_W:
            try:
                from PIL import Image
                h = int(im.shape[0] * DET_W / im.shape[1])
                im = np.asarray(Image.fromarray(np.ascontiguousarray(im)).resize((DET_W, h)))
            except Exception:  # noqa: BLE001
                import cv2
                im = cv2.resize(im, (DET_W, int(im.shape[0] * DET_W / im.shape[1])))
        jpg = _jpeg(np.ascontiguousarray(im), 80)
        with _S["lock"]:
            _S["det_jpg"][cam], _S["det_until"][cam] = jpg, time.time()
            _S["shot_rev"] = _S.get("shot_rev", 0) + 1
    except Exception as ex:  # noqa: BLE001
        print(TAG, "debug image skipped:", ex)


def _ros_debug():
    """셀의 ROS 2 노드(ros_bridge_v14)에 결과 그림 구독을 붙이고 메시지를 받음"""
    try:
        RB = sys.modules.get("ros_bridge_v14")
        node = RB._S.get("node") if RB is not None else None
        if node is None:
            return
        if _S["dbg_node"] != id(node):
            from sensor_msgs.msg import Image as RosImage
            for cam in CAMS:
                node.create_subscription(RosImage, "/%s/debug_image" % cam, lambda m, c=cam: _on_debug(c, m), 2)
            _S["dbg_node"] = id(node)
            print(TAG, "subscribed: /gripper/debug_image, /nutrunner/debug_image")
        RB.spin()
    except Exception as ex:  # noqa: BLE001
        if time.time() - _S.get("dbg_err", 0.0) > 10.0:
            _S["dbg_err"] = time.time()
            print(TAG, "ros debug image:", ex)


# ---------------------------------------------------------------------------------------------- (12/03) PC2 웹 서버로 분리: ROS 로 상태·영상 보내고 명령 받기
#   /webui/state  (std_msgs/String, JSON: 화면 상태 + 작업 진행 목록 + rev)   PC1 -> PC2
#   /webui/top/compressed, /webui/cam/<gripper|nutrunner>/compressed (sensor_msgs/CompressedImage, JPEG)   PC1 -> PC2
#   /webui/cmd    (std_msgs/String, JSON: {"cmd": start|estop|resume|car|intrude|seen, "body": {...}})   PC2 -> PC1
def _on_cmd(msg):
    try:
        d = json.loads(msg.data)
    except Exception:  # noqa: BLE001
        return
    cmd, body = d.get("cmd"), d.get("body") or {}
    with _S["lock"]:
        _S["seen_remote"] = time.time()                      # PC2 에서 누가 보고 있음 -> 영상 렌더
        if cmd in ("estop", "resume", "car", "start", "intrude"):
            if cmd in ("car", "start") and body.get("car") not in CAR_LABEL:
                return
            _S["cmds"].append((cmd, body))


def _ros_link():
    """셀의 ROS 2 노드(v14_cell)에 웹 UI 용 발행·구독을 붙임. 없으면 None"""
    if not _S.get("ros_mode"):
        return None
    try:
        import ros_bridge_v14 as RB
        if not RB.init():
            return None
        node = RB._S.get("node")
        if node is None:
            return None
        if _S.get("link_node") != id(node):
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String
            _S["rpub"] = {"state": node.create_publisher(String, "/webui/state", 2),
                          "top": node.create_publisher(CompressedImage, "/webui/top/compressed", 1),
                          "gripper": node.create_publisher(CompressedImage, "/webui/cam/gripper/compressed", 1),
                          "nutrunner": node.create_publisher(CompressedImage, "/webui/cam/nutrunner/compressed", 1)}
            node.create_subscription(String, "/webui/cmd", _on_cmd, 10)
            _S["link_node"], _S["sent_rev"], _S["sent_t"] = id(node), -1, 0.0
            print(TAG, "ROS link up: /webui/state, /webui/top|cam/*/compressed  <-  /webui/cmd")
        return _S["rpub"]
    except Exception as ex:  # noqa: BLE001
        if time.time() - _S.get("link_err", 0.0) > 10.0:
            _S["link_err"] = time.time()
            print(TAG, "ROS link:", ex)
        return None


def _pub_jpg(key, jpg):
    pub = (_S.get("rpub") or {}).get(key) if _S.get("ros_mode") else None
    if pub is None or not jpg:
        return
    try:
        from sensor_msgs.msg import CompressedImage
        m = CompressedImage()
        m.format = "jpeg"
        m.data = jpg
        pub.publish(m)
    except Exception as ex:  # noqa: BLE001
        print(TAG, "jpeg publish:", ex)


def _pub_state(now):
    pubs = _ros_link()
    if not pubs:
        return
    with _S["lock"]:
        if _S["rev"] == _S["sent_rev"] and now - _S["sent_t"] < 1.0:
            return
        st = dict(_S["state"])
        st["rev"] = _S["rev"]
        st["log"] = [{k: v for k, v in e.items() if k != "key" and not k.startswith("_")} for e in _S["log"]]
        st["pc1_wall"] = now
        _S["sent_rev"], _S["sent_t"] = _S["rev"], now
    from std_msgs.msg import String
    m = String()
    m.data = json.dumps(st, ensure_ascii=False)
    pubs["state"].publish(m)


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
    jpg = _jpeg(rgb, TOP_VIEW["quality"])
    with _S["lock"]:
        _S["jpg"], _S["jpg_t"] = jpg, time.time()
    _pub_jpg("top", jpg)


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
        if _S.get("ros_mode"):
            _ros_link()
            try:
                import ros_bridge_v14 as RB
                RB.spin()                                         # /webui/cmd 받기
            except Exception:  # noqa: BLE001
                pass
        with _S["lock"]:
            cmds, _S["cmds"] = _S["cmds"], []
            watching = now - max(_S["seen"], _S.get("seen_remote", 0.0)) < 3.0
        if ctl is None or stage is None or not getattr(ctl, "ready", True) and ctl.car_key is None:
            with _S["lock"]:
                _S["state"] = {"connected": True, "status": "idle", "status_text": "작업 준비 안 됨", "cars": CAR_LABEL}
            _pub_state(now)
            return
        # ---- 명령
        for cmd, b in cmds:
            if cmd == "estop":
                if not _S["estop"]:
                    _S["estop"] = True
                    tl.pause()
                    with _S["lock"]:
                        _log("alarm", "비상정지 → 작업 정지")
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
                if int(b.get("wheels") or 0) in (1, 2, 4):          # 1 = 후륜만, 2 = 전륜, 4 = 전륜·후륜
                    ctl.n_wheels = int(b["wheels"])
                _S["estop"], _S["trip"] = False, None
                tl.stop()                                             # 정지 -> cell_v14 가 몇 프레임 뒤 그 차를 고르고 계획을 읽음
                _S["pending"] = {"car": b["car"], "play_at": now + 2.0}
            elif cmd == "start" and False:                            # (12/03) 작업 시작 버튼 꺼 둠 (차를 다시 불러오다 차가 튀는 문제). 작업은 Isaac 쪽에서 시작
                # (12/03) 작업자가 차종·바퀴를 넣고 '작업 시작' -> 그 차로 준비 -> 로봇 시작. 작업 중이면 무시
                if _S["estop"] or _S["trip"] or _S["pending"] or (tl.is_playing() and not ctl.done):
                    continue
                ctl.car_req = b["car"]
                if int(b.get("wheels") or 0) in (1, 2, 4):          # 1 = 후륜만, 2 = 전륜, 4 = 전륜·후륜
                    ctl.n_wheels = int(b["wheels"])
                if tl.is_stopped():                                   # 이미 정지 상태: 정지 이벤트가 안 오므로 여기서 차를 바꿈
                    import asyncio
                    ctl.ready = False
                    with ctl.sl():
                        ctl.choose_car()
                        ctl.clean_car_xforms()
                    asyncio.ensure_future(ctl.refresh_car())
                else:                                                 # 작업 끝/일시정지: 정지 -> cell_v14 가 그 차를 고름
                    ctl.ready = False
                    tl.stop()
                _S["pending"] = {"car": b["car"], "play_at": now + 1.0}
                with _S["lock"]:
                    _S["run"] = None                                  # 작업 진행 목록을 새로
            elif cmd == "intrude":
                _do_intrude(m, stage, b.get("zone"))
        pend = _S["pending"]
        if pend and now >= pend["play_at"]:
            if ctl.car_key == pend["car"] and getattr(ctl, "ready", True) and tl.is_stopped() and not ctl.done:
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
                _log("alarm", "라이트 커튼 감지: %s → 작업 정지" % nm)
        if _S["trip"]:
            for c in curt:
                if c["key"] == _S["trip"]["zone"]:
                    c["text"] = ("감지" if c["state"] == "trip" else "해제됨, 재개 대기") + " · %s · 작업 정지" % _S["trip"]["wall"]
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
            elif done:
                status, text = "done", "작업 완료"
            elif getattr(ctl, "paused", False):
                status, text = "estop", "제어기 오류로 정지"
            elif pend:
                status, text = "wait", "작업 준비 중"
            elif playing and hold:
                status, text = "wait", "PC2 비전 대기"
            elif playing:
                status, text = "run", "진행 중"
            elif t > 0.0:
                status, text = "pause", "일시정지"
            else:
                status, text = "idle", "대기"
            _S["state"] = {"connected": True, "status": status, "status_text": text, "car": ctl.car_key, "car_label": CAR_LABEL.get(ctl.car_key, ctl.car_key),
                           "wheels": int(ctl.n_wheels), "cars": CAR_LABEL, "curtains": curt, "estop": bool(_S["estop"] or _S["trip"]), "n_done": n_done, "n_all": n_all,
                           "intruder": _S["intruder"], "has_video": True,
                           "can_start": bool(not (_S["estop"] or _S["trip"] or pend) and (done or not playing)),
                           "shot_rev": _S.get("shot_rev", 0)}
        _pub_state(now)
        _vision_check(now)
        if not _S.get("ros_mode"):
            _ros_debug()
        # ---- 탑뷰
        if watching and now >= _S["next_jpg"]:
            _S["next_jpg"] = now + 1.0 / max(1.0, float(TOP_VIEW["hz"]))
            _topcam(stage, True)
            _robotcams(stage, True)
        elif not watching:
            _topcam(stage, False)
            _robotcams(stage, False)
    except Exception as ex:  # noqa: BLE001
        if now - _S.get("err_t", 0.0) > 10.0:
            _S["err_t"] = now
            import traceback
            traceback.print_exc()
            print(TAG, "tick error:", ex)


# ---------------------------------------------------------------------------------------------- 비전 노드 같이 켜기
def _vision_running_here():
    """이 PC 에서 파이썬으로 vision_node.py 를 돌리는 프로세스 (명령 줄에 글자만 들어 있는 셸 등은 뺌)"""
    out = []
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open("/proc/%s/cmdline" % d, "rb") as f:
                argv = [a.decode("utf-8", "replace") for a in f.read().split(b"\0") if a]
        except Exception:  # noqa: BLE001
            continue
        if argv and os.path.basename(argv[0]).startswith("python") and any(x.endswith("vision_node.py") for x in argv[1:]):
            out.append(int(d))
    return out


def _spawn_vision(show=True):
    """같은 폴더 구조의 vision_pc2.sh 를 Isaac 환경과 분리된 깨끗한 환경으로 띄움"""
    import subprocess
    script = os.path.join(os.path.dirname(HERE), "vision_pc2.sh")
    if not os.path.isfile(script):
        print(TAG, "vision node script not found:", script)
        return None
    env = {k: os.environ[k] for k in ("HOME", "USER", "LOGNAME", "DISPLAY", "XAUTHORITY", "WAYLAND_DISPLAY", "XDG_RUNTIME_DIR", "LANG", "YOLO_PY")
           if k in os.environ}
    env["PATH"] = "/usr/local/bin:/usr/bin:/bin"
    env["ROS_DOMAIN_ID"] = os.environ.get("ROS_DOMAIN_ID", "136")
    env["RMW_IMPLEMENTATION"] = os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    log = open(os.path.join(HERE, "logs", "vision_node_web.log"), "ab")
    args = ["--show"] if show else []
    ypy = env.get("YOLO_PY") or os.path.join(env.get("HOME", os.path.expanduser("~")), "yolo_env", "bin", "python")
    if not os.access(ypy, os.X_OK):                                  # YOLO 파이썬(~/yolo_env)이 없는 PC: OpenCV 인식으로
        args.append("--opencv")
        print(TAG, "YOLO python not found (%s) -> vision node with OpenCV" % ypy)
    p = subprocess.Popen(["bash", script] + args, cwd=os.path.dirname(HERE), env=env,
                         stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    print(TAG, "vision node started here: pid %d (%s %s), log logs/vision_node_web.log" % (p.pid, script, " ".join(args)))
    return p


def _vision_check(now):
    v = _S.get("vis")
    if not v or v["state"] != "check":
        return
    RB = None
    try:
        import ros_bridge_v14 as RB
        RB.init()
        RB.spin()
    except Exception as ex:  # noqa: BLE001
        print(TAG, "ROS 2 not available, vision node not checked:", ex)
        v["state"] = "no_ros"
        return
    if now - v["t0"] < 4.0:                                         # 살아 있음 신호를 받을 시간
        return
    if RB.pc2_alive(4.0):
        v["state"] = "remote"
        print(TAG, "vision node already running (heartbeat) -> not started here")
    elif _vision_running_here():
        v["state"] = "local"
        print(TAG, "vision node process already on this PC -> not started again")
    else:
        v["proc"] = _spawn_vision(v["show"])
        v["state"] = "spawned" if v["proc"] else "missing"


def start_ros():
    """(12/03) PC1 용: 웹 서버 없이 ROS 로만 상태·영상을 보내고 명령을 받음. 웹 서버는 PC2 (web_pc2_v14.py)
    Isaac Sim 안에서:  import web_ui_v14; web_ui_v14.start_ros()"""
    import omni.kit.app
    _S["ros_mode"] = True
    _S["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_tick, name="web_ui_v14")
    _ros_link()
    return "ROS: /webui/state, /webui/top/compressed, /webui/cam/*/compressed  <-  /webui/cmd"


def start(port=8014, vision=True, show=False):
    """Isaac Sim 안에서 부름. vision=True: 비전 노드가 없으면 같이 켬 (show=True 면 비전 노드 자체 창도 띄움. 기본은 웹 화면만)"""
    import omni.kit.app
    if vision and not (_S.get("vis") and _S["vis"].get("state") == "spawned"):
        _S["vis"] = {"t0": time.time(), "state": "check", "show": bool(show)}
    _serve(port)
    _S["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_tick, name="web_ui_v14")
    return "http://localhost:%d" % port


def stop(vision=True):
    """웹 UI 끄기. vision=True 면 여기서 띄운 비전 노드도 끔"""
    _S["sub"] = None
    _S["ros_mode"] = False
    v = _S.get("vis") or {}
    if vision and v.get("proc") is not None and v["proc"].poll() is None:
        import signal
        try:
            os.killpg(v["proc"].pid, signal.SIGINT)
            v["proc"].wait(timeout=5)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(v["proc"].pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
        print(TAG, "vision node stopped")
        _S["vis"] = None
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
    st = {"car": car, "wheels": wheels, "t": 0.0, "play": False, "estop": False, "trip": None, "intr": None, "ev": [], "evsrc": [], "t_end": 0.0}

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
                    _log("alarm", "비상정지 → 작업 정지")
                elif cmd == "resume":
                    if st["intr"]:
                        _log("alarm", "재개 불가: 라이트 커튼에 아직 물체가 있음")
                    elif st["estop"] or st["trip"]:
                        st["estop"], st["trip"] = False, None
                        _log("sys", "작업자 확인 → 재개")
                elif cmd in ("car", "start"):
                    if cmd == "start" and st["play"] and st["t"] < st["t_end"]:
                        continue
                    st["car"], st["wheels"] = b["car"], int(b.get("wheels") or st["wheels"])
                    st["estop"], st["trip"] = False, None
                    load()
                    st["play"] = cmd == "start"
                    _S["last_t"] = 1e9                                   # 새 작업으로
                elif cmd == "intrude":
                    st["intr"] = b.get("zone") if b.get("zone") in ("front", "handover") else None
            done = st["t"] >= st["t_end"]
            armed = st["marks"]["deployed"] <= st["t"] < st["marks"]["parked"]
            if st["intr"] and armed and not st["trip"] and not done:
                nm = {"front": "차량 진입부", "handover": "컨베이어 개구부"}[st["intr"]]
                st["trip"] = {"zone": st["intr"], "wall": time.strftime("%H:%M:%S")}
                _log("alarm", "라이트 커튼 감지: %s → 작업 정지" % nm)
            if st["play"] and not (st["estop"] or st["trip"] or done):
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
                    curt.append({"key": k, "name": nm, "state": "trip", "text": ("감지" if st["intr"] == k else "해제됨, 재개 대기") + " · %s · 작업 정지" % st["trip"]["wall"]})
                elif not armed:
                    curt.append({"key": k, "name": nm, "state": "off", "text": "꺼짐 (펜스 열림)"})
                else:
                    curt.append({"key": k, "name": nm, "state": "ok", "text": "정상"})
            status, text = ("estop", "비상정지") if st["estop"] else ("estop", "라이트 커튼 정지") if st["trip"] else ("done", "작업 완료") if done else ("run", "진행 중") if st["play"] else ("idle", "대기")
            _S["state"] = {"connected": True, "demo": True, "status": status, "status_text": text + " · 데모", "car": st["car"], "car_label": CAR_LABEL[st["car"]],
                           "wheels": st["wheels"], "cars": CAR_LABEL, "curtains": curt, "estop": bool(st["estop"] or st["trip"]), "n_done": n_done, "n_all": n_all,
                           "intruder": st["intr"], "has_video": False,
                           "can_start": bool(not (st["estop"] or st["trip"]) and (done or not st["play"]))}


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true", help="Isaac 없이 계획 파일을 재생해 화면만 확인")
    ap.add_argument("--car", default="grandeur_gn7", choices=list(CAR_LABEL))
    ap.add_argument("--wheels", type=int, default=2, choices=[1, 2, 4])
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
