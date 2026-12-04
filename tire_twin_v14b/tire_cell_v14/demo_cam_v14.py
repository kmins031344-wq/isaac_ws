# -*- coding: utf-8 -*-
"""
시연 영상용 카메라 연출 (v14b, 2026-12-03)

셀이 도는 동안 작업 단계(plans/*_steps_L.csv)에 맞춰 뷰포트 카메라를 자동으로 바꿈 (부드럽게 1.2 s 이동).
펜스·로봇에 가려지지 않게 장면마다 자리를 정해 둠.

  Isaac Sim Script Editor (셀을 불러온 뒤):
      import demo_cam_v14 as DC; DC.start()      # 켜기 (재생 중이면 지금 단계 화면으로 바로 감)
      DC.stop()                                   # 끄기 (카메라는 그 자리에 둠)
      DC.cuts()                                   # 이번 실행의 화면 전환 시각표 보기
      DC.show("nut_close")                        # 화면 하나만 보기 (자리 확인용)
      DC.set_mode("auto" | "free")                # 앵글 전환 / 자유 시점
      DC.panel()                                  # Isaac 안에 [앵글 전환] [자유 시점] 버튼 창 (PC1 자동 실행 때 같이 뜸)

화면(SHOTS) 을 고치려면: eye/target 값을 바꾸고 DC.start() 다시.  anchor "wheel" = y 를 그 바퀴 중심 기준으로 (뒷바퀴 작업 때 같이 따라감)
"""
import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TAG = "[demo_cam]"
DUR = 1.2                 # 화면 전환 시간 [s] (셀 시각 기준: 녹화 속도와 상관없이 영상에서 같은 길이)
LEAD = 0.4                # 단계 시작보다 이만큼 먼저 화면을 바꿈 [s] (셀 시각)

# 이름: (eye, target, anchor).  좌표 [m]: x = 차 쪽(+)/작업자 쪽(-), y = 앞문(+)/뒷벽(-), z = 높이.  왼쪽 펜스 x = -1.0 (높이 2.0), 앞바퀴 중심 (1.82, 0, 1.03)
SHOTS = {
    "front":       ((2.63, 7.9, 2.7), (2.63, -2.0, 1.0), "world"),      # 정면 (앞문에서): 펜스 펴기·걷기
    "rail_high":   ((-4.6, -1.6, 6.6), (0.9, -2.2, 0.6), "world"),      # 옆(작업자 쪽) 펜스 위에서 내려다봄: 레일 주행
    "nut_close":   ((1.0, -1.35, 1.65), (1.74, 0.0, 1.0), "wheel"),     # 너트 로봇 가까이 (바퀴 뒤쪽에서: 앞쪽은 너트 로봇 팔꿈치에 가려짐)
    "pullback":    ((-0.7, 2.0, 3.1), (1.0, -1.3, 0.8), "wheel"),       # 뒤로 물러남: 휠 로봇이 다가오는 것
    "grip_view":   ((-0.6, 1.6, 2.6), (1.0, -0.2, 0.9), "wheel"),       # 휠 로봇 + 휠: 파지·탈거
    "carry_high":  ((-3.9, -2.2, 6.0), (0.4, -3.2, 0.8), "world"),      # 펜스 위에서 내려다봄: 휠 들고 컨베이어로
    "stud_shot":   ((-3.9, 2.8, 6.8), (0.9, -2.0, 0.8), "world"),       # 펜스 위: 컨베이어 앞 휠 로봇 + 스터드 찍는 너트 로봇
    "worker_high": ((-3.0, -0.8, 7.2), (-2.3, -5.2, 0.5), "world"),     # 위에서 살짝 기울여: 컨베이어·작업자 구역 전체
    "pickup_view": ((0.7, -3.2, 2.9), (-0.1, -5.8, 0.9), "world"),      # 반입 컨베이어 끝: 휠 로봇이 새 휠 잡기
    "mount_close": ((-0.2, 0.4, 2.4), (1.3, -0.2, 0.95), "wheel"),      # 휠 장착 가까이 (허브와 휠 사이가 보이게)
    "fence_high":  ((-3.6, 1.2, 5.6), (1.0, -0.6, 0.9), "wheel"),       # 펜스 위에서 내려다봄: 장착 뒤 물러남
}
# (누가, 단계 이름에 들어 있는 글, 시작/끝, 늦춤 s, 화면)  - 위에서부터 처음 맞는 줄 하나만 씀
RULES = [
    ("fence", "펜스 펼치기", "start", 0.0, "front"),
    ("nut_robot", "차 옆을 지나가며 스캔", "start", 0.0, "rail_high"),
    ("nut_robot", "너트 5개 동시 풀기", "start", 0.0, "nut_close"),
    ("nut_robot", "팔 접기 (너트", "start", 0.5, "pullback"),
    ("wheel_robot", "카메라로 휠 확인", "start", 0.0, "grip_view"),
    ("wheel_robot", "팔 접고 휠 눕혀 들기", "start", 0.0, "carry_high"),
    ("nut_robot", "허브 앞으로 이동 (스터드 촬영)", "start", 0.0, "stud_shot"),
    ("nut_robot", "카메라로 스터드 확인", "end", 2.5, "worker_high"),
    ("wheel_robot", "반입 컨베이어 위로 팔 내밀기", "start", 0.0, "pickup_view"),
    ("wheel_robot", "앞바퀴로 주행 (휠 든 채)", "start", 0.0, "rail_high"),
    ("wheel_robot", "뒷바퀴로 주행 (휠 든 채)", "start", 0.0, "rail_high"),
    ("wheel_robot", "휠 세워 허브 쪽으로", "end", 0.0, "mount_close"),
    ("wheel_robot", "뒤로 빠지기", "start", 0.5, "fence_high"),
    ("nut_robot", "카메라로 끼운 휠 확인", "start", -3.0, "nut_close"),
    ("nut_robot", "레일 끝으로 대피", "start", 0.0, "rail_high"),
    ("fence", "펜스 걷기", "start", 0.0, "front"),
]
_S = globals().get("_S") or {"sub": None, "key": None, "cuts": [], "cur": None, "from": None, "to": None, "t0": 0.0, "pose": None, "manual": None}


def _ctl():
    m = sys.modules.get("cell_v14")
    return m._state.get("ctl") if m is not None and hasattr(m, "_state") else None


def _wheel_y(ctl, w):
    try:
        c = ctl.sides["L"]["corners"][int(w)]
        return float(ctl.info["corners"][c]["T_wheel"][1][3])
    except Exception:  # noqa: BLE001
        return 0.0


def _pose(ctl, name, w):
    eye, tgt, anchor = SHOTS[name]
    dy = _wheel_y(ctl, w) if anchor == "wheel" else 0.0
    return (eye[0], eye[1] + dy, eye[2]), (tgt[0], tgt[1] + dy, tgt[2])


def _build(ctl):
    """이번 실행의 화면 전환 시각표: [(셀 시각, 화면 이름, 바퀴 번호)]"""
    p = os.path.join(HERE, "plans", "%s_%dw_steps_L.csv" % (ctl.car_key, ctl.n_wheels))
    out = []
    with open(p, encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            for actor, text, edge, delay, shot in RULES:
                if r["actor"] == actor and text in r["step"]:
                    t = float(r["t_start"] if edge == "start" else r["t_end"]) + delay
                    out.append((max(0.0, t - LEAD), shot, int(r["wheel"]) if r["wheel"] not in ("", None) else 0))
                    break
    out.sort(key=lambda c: c[0])
    return out


def cuts():
    ctl = _ctl()
    if ctl is None:
        print(TAG, "셀을 먼저 불러오세요 (reload_v14)")
        return []
    c = _build(ctl)
    for t, shot, w in c:
        print(TAG, "%6.1f s  %-12s (바퀴 %d)" % (t, shot, w))
    return c


def _apply(eye, tgt):
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    set_camera_view(eye=list(eye), target=list(tgt), camera_prim_path=str(get_active_viewport().camera_path))
    _S["pose"] = (tuple(eye), tuple(tgt))


def _tick(_e=None):
    import time
    try:
        ctl = _ctl()
        if ctl is None or _S["manual"]:
            return
        key = (id(ctl), ctl.car_key, ctl.n_wheels)
        if key != _S["key"]:
            _S["key"], _S["cuts"], _S["cur"] = key, _build(ctl), None
        t = float(ctl.t)
        cur = None
        for c in _S["cuts"]:
            if c[0] <= t:
                cur = c
            else:
                break
        if cur is None:
            cur = _S["cuts"][0] if _S["cuts"] else None
        if cur is None:
            return
        now = t
        if cur != _S["cur"]:
            _S["cur"] = cur
            _S["to"] = _pose(ctl, cur[1], cur[2])
            _S["from"], _S["t0"] = _S["pose"], now
            if _S["from"] is None:                          # 처음: 바로 그 자리로
                _apply(*_S["to"])
                _S["to"] = None
            return
        if _S["to"] is not None:
            u = min(1.0, (now - _S["t0"]) / DUR)
            s = u * u * (3 - 2 * u)
            (e0, g0), (e1, g1) = _S["from"], _S["to"]
            _apply([a + (b - a) * s for a, b in zip(e0, e1)], [a + (b - a) * s for a, b in zip(g0, g1)])
            if u >= 1.0:
                _S["to"] = None
    except Exception as ex:  # noqa: BLE001
        if time.time() - _S.get("err_t", 0.0) > 10.0:
            _S["err_t"] = time.time()
            print(TAG, "tick error:", repr(ex))


def start():
    """카메라 연출 켜기"""
    import omni.kit.app
    _S.update(key=None, cur=None, to=None, pose=None, manual=None)
    _S["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_tick, name="demo_cam_v14")
    print(TAG, "on: 작업 단계에 맞춰 화면이 바뀝니다 (끄기: demo_cam_v14.stop())")


def stop():
    _S["sub"] = None
    print(TAG, "off")


def show(name, wheel=0):
    """화면 하나를 바로 보여 줌 (자동 전환은 멈춤. 다시 켜려면 start())"""
    ctl = _ctl()
    _S["manual"] = name
    _apply(*_pose(ctl, name, wheel))


def mode():
    """지금 화면 모드: "auto" (앵글 전환) | "free" (자유 시점)"""
    return "auto" if _S.get("sub") is not None and not _S.get("manual") else "free"


def set_mode(m):
    """(12/04) "auto" = 앵글 전환 (작업 단계에 맞춰 카메라 자동), "free" = 자유 시점 (카메라 그대로, 마우스로 마음대로)"""
    if m == "auto":
        if mode() != "auto":
            start()
    elif m == "free":
        if _S.get("sub") is not None:
            stop()
        _S["manual"] = None
    return mode()


def panel():
    """(12/04) PC1 Isaac 안에 작은 창: [앵글 전환] [자유 시점] 버튼 (웹 UI 에는 없음)"""
    import omni.ui as ui
    if _S.get("win") is not None:
        _S["win"].visible = True
        _refresh_panel()
        return _S["win"]
    win = ui.Window("Isaac 화면", width=260, height=92)
    with win.frame:
        with ui.VStack(spacing=6, height=0):
            ui.Label("카메라", height=18)
            with ui.HStack(spacing=6, height=34):
                _S["b_auto"] = ui.Button("앵글 전환", clicked_fn=lambda: (set_mode("auto"), _refresh_panel()))
                _S["b_free"] = ui.Button("자유 시점", clicked_fn=lambda: (set_mode("free"), _refresh_panel()))
    _S["win"] = win
    _refresh_panel()
    return win


def _refresh_panel():
    on = {"background_color": 0xFF2B2F36, "color": 0xFFFFFFFF}
    off = {"background_color": 0xFF5A5D63, "color": 0xFFB0B3B8}
    m = mode()
    for k, name in (("b_auto", "auto"), ("b_free", "free")):
        b = _S.get(k)
        if b is not None:
            b.style = {"Button": on if m == name else off, "Button.Label": {"color": on["color"] if m == name else off["color"]}}
