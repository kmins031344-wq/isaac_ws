# -*- coding: utf-8 -*-
"""
v11 배치와 차량 기하. 차량 값은 전부 차량 USD(../tire_cell_v7_integrated/cars/*.usda)의 프림 변환(TF)에서 읽는다.

좌표
  월드  : 차 중심선 x = CX, 차 앞바퀴 허브 y = 0, 차 앞쪽 = +y, 뒤쪽 벽 y = -7.1, 위 = +z
  한쪽 기준 좌표(local): 왼쪽 = 월드 그대로. 오른쪽 = 월드를 (CX, 0) 둘레로 180도 돌린 좌표.
        이렇게 하면 양쪽 모두 허브 x 가 같고(CX - 반윤거), 휠 바깥 방향이 -x, 앞바퀴 y = 0 이다.
        다른 점은 벽 방향(back): 왼쪽 -1 (벽이 -y), 오른쪽 +1 (벽이 +y)
"""
import json
import math
import os

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
V7 = os.path.normpath(os.path.join(HERE, "..", "tire_cell_v7_integrated"))
CARS = ["avante_cn7", "k5_dl3", "grandeur_gn7", "k9_rj"]
CAR_LABEL = {"avante_cn7": "Hyundai Avante CN7", "k5_dl3": "Kia K5 DL3", "grandeur_gn7": "Hyundai Grandeur GN7", "k9_rj": "Kia K9 RJ"}

# ----------------------------------------------------------------------------- 셀 배치 (m)
CX = 2.63                    # 차 중심선 x
LIFT_TOP = 0.895             # 리프트 패드 윗면 높이 (차체 잭 포인트가 얹히는 높이)
WALL_Y = -7.1
FENCE_X = (-1.00, 2 * CX + 1.00)
FENCE_Y = (-7.00, 2.10)      # 뒤(벽) / 앞(차량 진입부, 라이트 커튼)
# 한쪽 기준 좌표 (y 는 |y|, 실제로는 back 을 곱해 쓴다)
ROBOT_X, ROBOT_Z = 0.35, 0.18          # 휠 로봇 주행축 x, 캐리지 윗면
RAIL_X, NUT_Z = 1.15, 0.20             # 너트 로봇 주행축 x, 받침 높이
DW = 1.00                              # 휠 로봇이 서는 자리: 휠에서 벽 쪽으로
NOFF = 0.80                            # 너트 로봇이 서는 자리: 휠에서 앞쪽으로
CARRY_X, CARRY_Z = -0.30, 1.15         # 휠을 눕혀 들고 다니는 TCP 위치 (펜스 안쪽)
CH_X, CH_TOP, CH_D = -1.40, 0.50, 5.00  # 휠 탈착기 턴테이블 중심 x (펜스 바깥), 높이, 벽 쪽 거리
BUF_X, BUF_TOP, BUF_D = CARRY_X, 0.55, 5.90   # 보관대 (펜스 안쪽, 탈착기 옆)
OPEN_HALF = 0.75                       # 탈착기 개구부 반폭 (라이트 커튼)
# 휠 밸런서 (가로축): 탈착기 옆 작업자 구역에 있고, 휠 로봇이 개구부로 휠을 축에 끼움. 휠 바깥면이 로봇 쪽(+x)을 봄
BAL_X, BAL_Y, BAL_Z = -1.80, 4.00, 1.00    # 끼워진 휠 중심 x, 벽 쪽 거리 |y|, 축 높이
BAL_HANG = 0.16                        # 로봇은 축 끝에 걸쳐만 줌(끝까지 밀면 조가 밸런서 몸체에 파고듦): 장착 위치에서 로봇 쪽으로 0.16 m. 나머지는 작업자가 손으로 밀어 넣음
BAL_DY = 0.30                          # 로봇이 서는 자리: 휠 중심에서 앞쪽으로 0.30 m (정면 뒤쪽은 1축 한계라 비켜 섬. 들고 다니는 자세와 같은 쪽)
OPEN_Y = (BAL_Y - 0.55, CH_D + OPEN_HALF)  # 왼쪽 펜스 개구부 |y| 범위 (밸런서 + 탈착기를 한 개구부로): 3.45 ~ 5.75
ACTIVE_SIDES = ("L",)                  # 물리로 움직이는 쪽. 오른쪽 로봇 2대는 세워 둔 더미
CX2 = CX + 8.80                        # 옆 리프트(대기 차량, 외형만) 중심 x. 오른쪽 작업 구역(탈착기·밸런서, x 6.26~8.86) 바깥으로 통로 1.1 m 를 두고 놓음
PARK_R, PARK_N = 5.75, 5.40            # 주차 위치 |y| (휠 로봇, 너트 로봇)
TOOL_LEN = 0.42                        # 너트 로봇 플랜지 -> 소켓 끝
PEG_TOP = 0.90                         # 트레이 볼트에 끼운 너트 높이
# 너트판 (너트 로봇 캐리지에 달린 세로 판): 볼트(페그)가 허브 스터드와 같은 방향(차 바깥쪽)을 보고 서 있어서
# 소켓이 방향을 바꾸지 않고 스터드 <-> 페그를 옆으로만 옮겨 다님. 판은 타이어 바깥면보다 로봇 쪽(x 가 작은 쪽)에 있음
BOARD_XTIP = 1.450                     # 페그 끝 x (판 뒷면 = +0.047 -> 차체 옆면 x 1.67~1.72 에서 17~22 cm)
BOARD_DY = (0.16, 0.22)                # 페그 열: 허브 중심에서 너트 로봇 쪽으로 떨어진 거리 [m] (0열 = 앞바퀴용, 1열 = 뒷바퀴용)
BOARD_Z0, BOARD_DZ = 1.015, 0.060      # 페그 5줄: 가운데 줄 높이(허브 높이 1.000~1.030), 줄 간격
PEG_ON = 0.014                         # 너트 자리가 페그 끝을 지나 들어가는 깊이


def board_pegs(back):
    """페그 끝 위치 [열][줄] = (x, 너트 로봇 축 기준 y, z) - 측면 로컬"""
    return [[(BOARD_XTIP, back * (NOFF - dy), BOARD_Z0 + BOARD_DZ * (i - 2)) for i in range(5)] for dy in BOARD_DY]


def tray_boxes(back, rail_y=0.0):
    """너트판(판 + 페그·너트), 기둥, 받침 팔의 상자 [(중심, 반크기)] - 측면 로컬 좌표, 너트 로봇 레일 위치 rail_y"""
    yc = rail_y + back * (NOFF - 0.5 * (BOARD_DY[0] + BOARD_DY[1]))
    hy = 0.5 * abs(BOARD_DY[1] - BOARD_DY[0]) + 0.035
    hz = 2 * BOARD_DZ + 0.035
    plate = (np.array([BOARD_XTIP + 0.016, yc, BOARD_Z0]), np.array([0.031, hy, hz]))          # x: 너트 머리 끝(-15 mm) ~ 판 뒷면(+47 mm)
    zb = BOARD_Z0 - hz
    post = (np.array([BOARD_XTIP + 0.020, yc, (0.15 + zb) / 2]), np.array([0.02, 0.02, (zb - 0.15) / 2]))
    x0 = RAIL_X + 0.20
    beam = (np.array([(x0 + BOARD_XTIP + 0.04) / 2, yc, 0.17]), np.array([(BOARD_XTIP + 0.04 - x0) / 2, 0.03, 0.025]))
    return [plate, post, beam]


SPEED = {"rail_n": 0.50, "rail_w": 0.40, "fence_s": 7.0, "robot_margin": 3.0, "robot_margin_n": 2.5,   # 관절 최대 속도의 33 % (RS080N), 40 % (RS013N)
         "v_stud": 0.02, "v_place": 0.06, "v_carry": 0.10, "v_approach": 0.12, "v_free": 0.25,   # TCP 속도 상한 [m/s] (v_free: 차에서 떨어진 직선 구간)
         # 너트 러너 (Atlas Copco QST50-150: 380 r/min, 30~150 N·m) 한 개 작업 구간 [s]
         "search_s": 0.4,       # 소켓을 대고 천천히 돌려 육각 맞춤 (30 r/min)
         "breakaway_s": 0.3,    # 풀림 시작 (정지 마찰 토크를 넘는 구간)
         "start_s": 0.5,        # 조일 때 첫 나사산 물림 (60 r/min)
         "final_s": 0.5,        # 최종 조임 (30 r/min, 목표 117 N·m: 규정 107~127 N·m)
         "peg_s": 0.3,          # 너트판 페그에 끼우거나 빼는 시간
         "bal_spin_s": 8.0, "bal_rpm": 200.0, "bal_push_s": 2.5,   # 밸런서 회전 측정
         "rpm": 380.0, "rpm_search": 30.0, "rpm_start": 60.0, "rpm_final": 30.0, "pitch": 0.0015, "jaw_s": 1.5, "tire_change_s": 0.0}   # 타이어 교체: 실제 시간 반영 안 함. 휠을 탈착기에 올리고 1 초 뒤(plan_v11 의 tR + 1.0) 바로 새 타이어로 바뀜. 이전 24.0 s
THREAD_LEN = 0.015                     # 너트가 스터드에 물린 나사 길이 [m] = 스터드 노출 27 mm - 너트 자리 12 mm -> M12x1.5 로 10 바퀴
SPEED["thread_s"] = THREAD_LEN / (SPEED["rpm"] / 60.0 * SPEED["pitch"])      # 380 r/min 으로 10 바퀴 = 1.58 s
TORQUE_TARGET = 117.0                  # N·m (현대·기아 취급설명서 107~127 N·m 의 가운데)
ORDER = [0, 2, 4, 1, 3]                # 별 모양 순서 (스터드 번호 0~4)


def side_frame(side):
    """local -> world 4x4, back 방향"""
    T = np.eye(4)
    if side == "R":
        T[:3, :3] = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]
        T[:3, 3] = [2 * CX, 0.0, 0.0]
        return T, +1.0
    return T, -1.0


def corners(side):
    """(앞바퀴, 뒷바퀴) 코너 이름"""
    return ("FL", "RL") if side == "L" else ("FR", "RR")


def _M(xc, prim):
    return np.array(xc.GetLocalToWorldTransform(prim), dtype=float).T


def car_info(key):
    """차량 USD 를 열어 차체 배치와 코너(허브, 스터드, 휠) 자세를 월드 좌표로 계산.
    차는 180도 돌려 놓고(차 앞 = 월드 +y), 앞 왼쪽 허브가 (CX - 반윤거, 0) 에 오게, 잭 포인트 아래가 LIFT_TOP 에 얹히게 둔다"""
    path = os.path.join(V7, "cars", key + ".usda")
    summ = json.load(open(os.path.join(V7, "cars", "cars_summary.json")))[key]
    st = Usd.Stage.Open(path)
    xc = UsdGeom.XformCache()
    hub_fl = _M(xc, st.GetPrimAtPath("/Vehicle/Hub_FL"))
    # 차 -> 월드: Rz(180) 후 이동
    T_car = np.eye(4)
    T_car[:3, :3] = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]
    p = T_car[:3, :3] @ hub_fl[:3, 3]
    T_car[:3, 3] = [CX, -p[1], LIFT_TOP - float(summ["jack_bottom_z"])]
    info = {"key": key, "label": CAR_LABEL[key], "file": "cars/%s.usda" % key, "T_car": T_car, "summary": summ, "corners": {}}
    spec = json.load(open(os.path.join(V7, "car_specs.json")))[key]
    info["pad1"] = {c: spec["front" if c[0] == "F" else "rear"]["offset_mm"] / 1000.0 + 0.012 for c in ("FL", "FR", "RL", "RR")}   # 너트 자리 (휠 로컬 z) = 오프셋(ET) + 12 mm. 휠 중앙 바깥면(ET + 50 mm)보다 38 mm 안쪽 = 너트 포켓 (wheel_detail.SEAT_T / FACE_T)
    for c in ("FL", "FR", "RL", "RR"):
        Th = T_car @ _M(xc, st.GetPrimAtPath("/Vehicle/Hub_" + c))
        Tw = T_car @ _M(xc, st.GetPrimAtPath("/Vehicle/Wheel_" + c))
        studs = [(T_car @ _M(xc, st.GetPrimAtPath("/Vehicle/Hub_%s/stud_%d" % (c, i))))[:3, 3] for i in range(5)]
        cs = summ["corners"][c]
        info["corners"][c] = {"T_hub": Th, "T_wheel": Tw, "studs": np.array(studs), "tire_r": float(cs["tire_radius"]),
                              "tire": cs["tire"], "wheel_mass": float(cs["wheel_mass"])}
    jp = summ["jack_points"]
    info["jacks"] = [(T_car @ np.array([x, y, float(summ["jack_bottom_z"]), 1.0]))[:3] for x, y in jp]
    # 리프트 패드는 잭 포인트에서 차 가운데 쪽으로 40 mm 옮겨 받침 (타이어와 패드 사이 틈 확보: 225/55R18 은 원래 자리에서 패드가 타이어에 닿음)
    y_mid = 0.5 * float(info["corners"]["FL"]["T_hub"][1, 3] + info["corners"]["RL"]["T_hub"][1, 3])
    for j in info["jacks"]:
        j[1] += 0.04 * (1.0 if y_mid > j[1] else -1.0)
    info["wheelbase"] = float(info["corners"]["FL"]["T_hub"][1, 3] - info["corners"]["RL"]["T_hub"][1, 3])
    return info


def body_points(key, T_car, stride=1):
    """차체 충돌체(볼록 껍질 판 900 개)의 꼭짓점을 월드 좌표로 (오프라인 간섭 검사용)"""
    st = Usd.Stage.Open(os.path.join(V7, "cars", key + ".usda"))
    xc = UsdGeom.XformCache()
    pts = []
    for p in Usd.PrimRange(st.GetPrimAtPath("/Vehicle/Body")):
        if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI):
            P = np.array(UsdGeom.Mesh(p).GetPointsAttr().Get(), dtype=float)[::stride]
            M = T_car @ _M(xc, p)
            pts.append(P @ M[:3, :3].T + M[:3, 3])
    return np.concatenate(pts, axis=0)


def to_local(side, P):
    """월드 점(들) -> 한쪽 기준 좌표"""
    T, _ = side_frame(side)
    Ti = np.linalg.inv(T)
    P = np.atleast_2d(P)
    return P @ Ti[:3, :3].T + Ti[:3, 3]


def wheel_local(info, side, which):
    """한쪽 기준 좌표에서 휠(허브) 중심, 바깥 방향 축, 스터드 위치, 타이어 반경. which = 0 앞, 1 뒤"""
    c = corners(side)[which]
    T, _ = side_frame(side)
    Ti = np.linalg.inv(T)
    cc = info["corners"][c]
    Tl = Ti @ cc["T_wheel"]
    return {"corner": c, "center": Tl[:3, 3].copy(), "axis_out": Tl[:3, 2].copy(), "R": Tl[:3, :3].copy(),
            "studs": to_local(side, cc["studs"]), "tire_r": cc["tire_r"], "mass": cc["wheel_mass"], "T": Tl, "pad1": info["pad1"][c]}


if __name__ == "__main__":
    for k in CARS:
        inf = car_info(k)
        print(k, "wheelbase %.3f" % inf["wheelbase"], "car origin", np.round(inf["T_car"][:3, 3], 3))
        for s in ("L", "R"):
            for w in (0, 1):
                wl = wheel_local(inf, s, w)
                print("  ", s, w, wl["corner"], np.round(wl["center"], 4), "axis", np.round(wl["axis_out"], 3), "r", wl["tire_r"])
        bp = body_points(k, inf["T_car"])
        print("   body points", bp.shape, "x range", np.round(bp[:, 0].min(), 3), np.round(bp[:, 0].max(), 3), "y", np.round(bp[:, 1].min(), 2), np.round(bp[:, 1].max(), 2), "z", np.round(bp[:, 2].min(), 2), np.round(bp[:, 2].max(), 2))
