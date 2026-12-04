# -*- coding: utf-8 -*-
"""
v7 4조 휠 그리퍼(build_scene_v2.build_gripper)를 차량 4종 타이어 범위에 맞게 치수만 키워 다시 만든다.

  v7 원본 : 225/45R17 하나 기준 (타이어 반경 0.316 m, 폭 0.225 m, 조 행정 50 mm)
  v14     : 반경 0.317~0.352 m (225/45R17 ~ 225/55R18), 폭 0.225~0.245 m (245/45R19) 를 모두 잡도록
            - 조 행정 50 -> 80 mm  : 열었을 때 턱(lip) 안쪽 끝이 가장 큰 타이어(0.352)보다 16 mm 밖, 다 닫으면 가장 작은 타이어(0.317)에 7 mm 눌림
            - 채널 폭 237 -> 257 mm: 가장 넓은 타이어(245) + 양쪽 6 mm
  구조, 질량(본체 16 kg + 조 4 x 2 kg = 24 kg), 패드 재질, 조 구동(강성 1e5, 감쇠 1e4, 최대 1,500 N)은 v7 그대로.
실행: python3 v14_gripper.py  ->  wheel_gripper_4jaw_v14.usda
"""
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
V7 = os.path.normpath(os.path.join(HERE, "..", "assets"))
_argv = sys.argv
sys.argv = [sys.argv[0], HERE]
sys.path.insert(0, V7)
import build_scene_v2 as b2  # noqa: E402

sys.argv = _argv
TIRE_R_MIN, TIRE_R_MAX, TIRE_W_MAX = 0.316, 0.3523, 0.245
STROKE = 0.080


def configure():
    """b2 의 그리퍼 치수 상수를 v14 값으로 바꾸고 파생 상수를 다시 계산한다 (b2 모듈 안에서 쓰이므로 모듈 전역을 고침)"""
    b2.TIRE_R, b2.TIRE_W, b2.STROKE = TIRE_R_MIN, TIRE_W_MAX, STROKE
    b2.HW = b2.TIRE_W / 2
    b2.R_OPEN = b2.TIRE_R - b2.SQUEEZE + b2.STROKE + b2.PAD_FACE_X
    b2.Z_TIRE_OUT = b2.Z_CARR_BOT - 0.018 - b2.LIP_T - b2.LIP_GAP
    b2.Z_TCP = b2.Z_TIRE_OUT - b2.HW
    b2.Z_TIP = b2.Z_TCP - b2.HW - b2.LIP_GAP - b2.LIP_T
    return {"R_OPEN": b2.R_OPEN, "face_open": b2.R_OPEN - b2.PAD_FACE_X, "Z_TCP": b2.Z_TCP, "stroke": b2.STROKE, "channel": b2.TIRE_W + 2 * b2.LIP_GAP}


def jaw_targets(tire_r):
    """차량 타이어 반경 -> (접근할 때 조 위치, 닫을 때 조 위치) [m]. 조 위치 0 = 다 열림"""
    face_open = b2.R_OPEN - b2.PAD_FACE_X
    approach = max(0.0, face_open - (tire_r + b2.LIP_DEPTH + 0.010))     # 턱 끝이 타이어보다 10 mm 밖
    close = min(STROKE, face_open - (tire_r - b2.SQUEEZE))               # 패드가 6 mm 눌림 -> 조당 600 N
    return approach, close


if __name__ == "__main__":
    info = configure()
    out = os.path.join(HERE, "wheel_gripper_4jaw_v14.usda")
    b2.build_gripper(out)
    print(info)
    for r in (0.3171, 0.3343, 0.3523, 0.3515):
        print("tire r %.4f -> jaw approach %.4f close %.4f" % ((r,) + jaw_targets(r)))
