# -*- coding: utf-8 -*-
"""
v14 배치와 차량 기하. 차량 값은 전부 차량 USD(../assets/cars/*.usda)의 프림 변환(TF)에서 읽는다.

좌표
  월드  : 차 중심선 x = CX, 차 앞바퀴 허브 y = 0, 차 앞쪽 = +y, 뒤쪽 벽 y = -7.1, 위 = +z
  한쪽 기준 좌표(local): 왼쪽 = 월드 그대로. 오른쪽 = 월드를 (CX, 0) 둘레로 180도 돌린 좌표.
        이렇게 하면 양쪽 모두 허브 x 가 같고(CX - 반윤거), 휠 바깥 방향이 -x, 앞바퀴 y = 0 이다.
        다른 점은 벽 방향(back): 왼쪽 -1 (벽이 -y), 오른쪽 +1 (벽이 +y)
"""
import json
import math
import os
import sys

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
V7 = os.path.normpath(os.path.join(HERE, "..", "assets"))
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
# ---- v14: 컨베이어 방식. 로봇은 펜스 안 컨베이어 끝(보관대와 같은 높이·x)에만 휠을 놓고 집음. 탈착기·공기주입기·밸런서는 작업자 쪽 U자 배치 (로봇 손 안 닿음)
#      위 CH_* / BAL_* 은 계획 코드(plan_v14)의 예전 밸런서 경로 계산이 쓰므로 값은 그대로 둠 (v14 공정에서는 쓰지 않음)
CV_X, CV_TOP = -0.55, BUF_TOP      # (11/30) -0.30 -> -0.55: 로봇 쪽 끝이 가까워 그리퍼·휠이 로봇 받침을 파고듦(계산 -6 mm) -> 23 cm 떨어짐. 펜스 침범 0, 4종 모두 계산 확인
CV_END = CV_X + 0.25                   # 컨베이어 로봇 쪽 끝 (휠이 끝 너머로 약 0.1 m 나옴)
# 작업자 쪽 흐름 (컨트롤러가 휠을 움직여 보여 줌, 시간 [s]): 반출 이동 -> 탈착기로 -> 타이어 교체 -> 밸런서로 -> 밸런싱 -> 반입으로 -> 반입 이동
WF = (("cv_out", 3.0), ("to_changer", 1.5), ("changer", 3.0), ("to_balancer", 2.0), ("balance", 5.0), ("to_in", 2.0), ("cv_in", 3.0))
#        # 컨베이어 안쪽 끝(로봇이 놓고 집는 자리) x, 윗면 높이 = 보관대와 같음 (같은 팔 자세를 씀)
CV_OUT_D, CV_IN_D = CH_D, BUF_D         # 반출(헌 타이어 휠) / 반입(새 타이어 휠) 컨베이어 |y|: 5.00 / 5.90
# (12/01) 개구부 라이트 그리드 이격 거리 (ISO 13855: S = 1600 mm/s x T + 850 mm) 를 맞추려고 작업자 쪽을 바깥으로 0.90 m 밀고
#        펜스를 컨베이어 둘레로 ㄱ자로 늘림 (터널). 빔은 펜스 면이 아니라 터널 바깥 입구(BEAM_X)에 둠. 로봇 쪽(펜스 안)은 그대로
WK_SHIFT = 0.90                         # 작업자 쪽을 바깥(-x)으로 민 양 [m]
CV_EXT = 0.60                           # (12/02) 컨베이어를 작업자 쪽으로 더 길게 뺀 양 [m]. 빔(BEAM_X)은 그대로 -2.90 (ISO 13855 거리 유지)
CV_X_OUT = -2.40 - WK_SHIFT - CV_EXT             # 컨베이어 바깥쪽 끝 x (작업자 쪽): -2.40 -> -3.30
BEAM_X = CV_X_OUT + CV_EXT + 0.40                # 라이트 그리드(빔 4줄) x: 컨베이어 바깥 끝보다 0.40 m 안쪽 (작업자가 휠을 올리는 자리는 빔 바깥) = -2.90
#                                         빔 -> 그리퍼 조 끝(펜스 안 약 0.15 m, x -0.85) = 2.05 m -> 로봇 정지까지 T <= 0.75 s 이면 충족 (T 는 미측정)
TUNNEL_Y = (0.0, 7.00)                  # 터널 |y| 범위: (아래에서 OPEN_Y[0] 로 채움) ~ 뒤쪽 벽 앞 (벽 y -7.1). 뒤쪽은 벽이 막아 ㄱ자
CV_W = 0.30                             # 롤러 폭 [m]. 휠(지름 0.63~0.70 m)보다 좁게: 눕힌 휠을 4조 그리퍼가 대각선(45°)으로 잡을 때
                                        # 아래쪽 턱(lip)이 타이어 밑면보다 18 mm 아래로 내려가므로, 턱이 지나가는 |y| >= 0.172 m 에 롤러·프레임이 없어야 함.
                                        # 롤러 |y| <= 0.14, 프레임 |y| <= 0.165 (위면은 롤러 윗면보다 40 mm 아래) -> 턱과 7 mm / 22 mm 떨어짐
OPEN_Y = (CV_OUT_D - 0.45, CV_IN_D + 0.45)  # 펜스 개구부 |y| 범위 = 컨베이어 2개가 지나가는 곳만: 4.55 ~ 6.35
TUNNEL_Y = (OPEN_Y[0], TUNNEL_Y[1])       # 터널: 앞쪽 옆벽 |y| 4.55 (펜스 -> BEAM_X 까지), 뒤쪽은 건물 벽
# 작업자 쪽 장비 (외형만, 로봇 동작과 무관). x 는 왼쪽 기준 (오른쪽은 대칭)
WK_CH = (-3.00 - WK_SHIFT, 3.95)                   # 탈착기 턴테이블 중심 (x, |y|): 반출 컨베이어 끝 앞쪽
WK_INF = (-4.00 - WK_SHIFT, 6.00)                  # 공기주입기 (x, |y|): U자 안쪽, 밸런서 옆
WK_BAL = (-2.95 - WK_SHIFT, 6.62)                  # 밸런서 축 끝 (x, |y|): 반입 컨베이어 끝 뒤쪽
WK_WORKER = (-3.25 - WK_SHIFT, 5.45)               # 작업자 자리 (x, |y|): U자 가운데
WK_PILE = (-2.15 - WK_SHIFT, 3.55)                 # 헌 타이어 더미 (x, |y|)
WK_STOCK = (-3.95 - WK_SHIFT, 3.55)                # 새 타이어 더미 (x, |y|)
WK_ZONE = (-4.40 - WK_SHIFT, 3.30, 7.00)           # 작업자 구역 바닥: x 바깥 끝, |y| 시작, |y| 끝 (안쪽 끝은 펜스)
ACTIVE_SIDES = ("L",)                  # 물리로 움직이는 쪽. 오른쪽 로봇 2대는 세워 둔 더미
CX2 = CX + 8.80 + WK_SHIFT                        # 옆 리프트(대기 차량, 외형만) 중심 x. 오른쪽 작업 구역(탈착기·밸런서, x 6.26~8.86) 바깥으로 통로 1.1 m 를 두고 놓음
PARK_R, PARK_N = 5.75, 5.40            # 주차 위치 |y| (휠 로봇, 너트 로봇)
TOOL_LEN = 0.42                        # 너트 로봇 플랜지 -> 소켓 끝
# ---------- v14: 5축 너트 헤드 (PCD 100~130 가변). 임팩트렌치 5개의 손잡이·배터리를 떼고 모터+타격부(코어)만 씀 (개념 설계, 치수는 가정값)
# 코어 5개가 72도 간격 레일 위에서 반지름 방향으로 움직임 (캠 링 하나가 5개를 같이 밀어 줌). 공구 틀 = link6 틀, 축 = +Z, 스포크 0 = +Y
# 너트 보관판은 없음: 자석 소켓이 푼 너트 5개를 문 채로 기다렸다가 같은 자리에 다시 조임 (녹슨 너트 교체는 작업자 예외 처리)
HEAD = {"pcd_min": 0.100, "pcd_max": 0.130,     # 지원 PCD [m] -> 축 반지름 50 ~ 65 mm (행정 15 mm)
        "core_d": 0.054, "core_len": 0.125,      # 코어(모터+타격부) 지름·길이 [가정: 12V 스터비급. 분해 실측 필요]
        "core_z": 0.085,                         # 코어 뒤끝의 공구 축 위치 (플랜지에서)
        "plate_r": 0.105, "plate_t": 0.012,      # 레일 판 반지름·두께
        "cam_t": 0.008, "cam_deg_per_m": 3000.0, # 캠 링 두께, 캠 링 회전각/축 이동 [deg/m] (15 mm -> 45도, 보이는 모양용)
        "stick_r": 0.008,                        # 토크 스틱(연장대) 반지름
        "socket_r": 0.014, "socket_len": 0.09,   # 21 mm 육각 얇은 벽 소켓 (바깥지름 28 mm)
        "socket_af": 0.0213, "socket_depth": 0.040,   # (12/02) 소켓 입구 육각 구멍: 너트 21 mm(맞변) + 틈 0.3 mm, 깊이 40 mm (너트 길이 31.5 mm + 여유). 모양만 (충돌체는 원통 그대로)
        "cam_r": 0.18, "cam_ang": -18.0, "cam_z": 0.10,   # D455: 헤드 축에서 0.18 m 옆 (스포크 사이), 플랜지에서 0.10 m. 소켓이 림을 가리지 않는 거리
        "core_mass": 0.65, "spindle_mass": 0.25, "base_mass": 3.0, "cam_mass": 0.5,   # [kg] 합계 = 3.0 + 0.5 + 5 x (0.65 + 0.25) = 8.0 (v12 공구 8.4 와 비슷)
        "slide_k": 2.0e5, "slide_d": 2.0e3, "slide_f": 400.0, "set_s": 0.8}           # 레일 구동 (N/m, N·s/m, N), PCD 맞추는 시간 [s]
HEAD_ANG = [90.0 + 72.0 * k for k in range(5)]        # 스포크 각도 [deg] (공구 틀 XY 평면, +X 에서 +Y 쪽으로)
# (12/02) 너트 보관판: 뒷바퀴 작업 때 앞바퀴 너트 5개를 한 번에 내려놓는 판. 너트 로봇 캐리지에 붙어 같이 움직임 (위를 보는 판, 헤드는 축을 아래로 해서 내려놓음)
#   위치는 너트 로봇 받침 틀 기준 (x: 차 쪽 +, y: 휠 반대쪽 +, z: 받침 윗면 NUT_Z 기준). 오프라인 IK: 소켓 끝 높이 0.70 m 에서 관절 여유 30.6°, 헤드-로봇 틈 0.139 m
#   (12/02 수정) 그냥 올려 두면 흔들려 다시 못 집을 수 있어서, 허브처럼 스터드 5개(M12x1.5, PCD 114.3)에 너트를 조여 보관.
#   헤드는 판 PCD 로 벌린 뒤 조이고(차와 같은 117 N·m 가 아니라 손 조임 정도면 됨), 다시 풀어서 가져감. 앞·뒤 바퀴를 같이 하는 계획(4w)에서 씀 (충돌체는 없음: 너트는 붙였다 떼는 방식)
NUT_PLATE = {"x": 0.30, "y": 0.30, "top_z": 0.70 - NUT_Z,   # 판 윗면 = 너트 시트 면 (월드 높이 0.70 m)
             "r": 0.100, "t": 0.015,                         # 원판 반지름·두께
             "pcd": 0.130, "stud_r": 0.006, "stud_len": 0.027,    # 스터드: 바깥 원 PCD, 반지름(M12), 노출 길이 (차 허브와 같은 27 mm)
             # (12/02 밤) 볼트 원 2개 = 너트 10개 보관: 헤드가 PCD 100~130 으로 오므려지고 펴지므로 바깥 원(130)과 안쪽 원(100)을 따로 씀.
             #   (PCD [m], 스포크 각도에 더하는 값 [deg]). 안쪽 원은 36도 돌려 놓음: 같은 각도면 두 원 사이가 15 mm 라 소켓(바깥지름 28 mm)이 옆 너트에 걸림.
             #   36도 어긋나면 가장 가까운 스터드끼리 38.3 mm (필요: 소켓 반지름 14 + 너트 모서리 반지름 12.1 = 26.1 mm)
             "rings": ((0.130, 0.0), (0.100, 36.0)),
             "boss_r": 0.033, "boss_h": 0.012}                # 가운데 허브 보스 (모양)
HEAD_R0 = 0.5 * HEAD["pcd_max"]                       # 대기: 다 벌린 상태
HEAD_XPRE = 1.405                                     # 휠 앞 대기 자리의 소켓 끝 x (v12 의 스터드 앞 자리와 같은 값)
PCD_STD = (0.100, 0.108, 0.110, 0.112, 0.1143, 0.115, 0.118, 0.120, 0.127, 0.130)   # 표준 PCD [m]: 카메라가 잰 값을 가장 가까운 규격으로 맞춤
N_HOME_Z = 1.015                                      # 너트 로봇 대기 자세의 소켓 높이 (허브 높이 근처)


def head_r(pcd):
    """PCD [m] -> 축 반지름 [m] (지원 범위로 자름)"""
    return 0.5 * min(max(float(pcd), HEAD["pcd_min"]), HEAD["pcd_max"])


def pcd_snap(r):
    """카메라가 잰 PCD 반지름 [m] -> 가장 가까운 표준 PCD 의 반지름"""
    return 0.5 * min(PCD_STD, key=lambda p: abs(p - 2.0 * float(r)))


def head_cam_xy():
    """D455 의 공구 틀 (x, y)"""
    a = math.radians(HEAD["cam_ang"])
    return HEAD["cam_r"] * math.cos(a), HEAD["cam_r"] * math.sin(a)


SPEED = {"rail_n": 0.50, "rail_w": 0.40, "fence_s": 7.0, "robot_margin": 3.0, "robot_margin_n": 2.5,   # 관절 최대 속도의 33 % (RS080N), 40 % (RS013N)
         "v_stud": 0.02, "v_place": 0.06, "v_carry": 0.10, "v_approach": 0.12, "v_free": 0.25,   # TCP 속도 상한 [m/s] (v_free: 차에서 떨어진 직선 구간)
         # v14: 5축 헤드 (임팩트 코어 x 5 동시). 아래 시간·회전수는 v12 너트러너 모델값을 그대로 씀 (임팩트는 실제로 더 빠름: 무부하 2000 r/min 이상)
         "search_s": 0.4,       # 소켓을 대고 천천히 돌려 육각 맞춤 (30 r/min)
         "breakaway_s": 0.3,    # 풀림 시작 (정지 마찰 토크를 넘는 구간)
         "start_s": 0.5,        # 조일 때 첫 나사산 물림 (60 r/min)
         "final_s": 0.5,        # 최종 조임 (30 r/min, 목표 117 N·m: 규정 107~127 N·m)
         "bal_spin_s": 8.0, "bal_rpm": 200.0, "bal_push_s": 2.5,   # 밸런서 회전 측정
         "rpm": 380.0, "rpm_search": 30.0, "rpm_start": 60.0, "rpm_final": 30.0, "pitch": 0.0015, "jaw_s": 1.5, "tire_change_s": 19.5}   # 타이어 교체: 실제 시간 반영 안 함. 휠을 탈착기에 올리고 1 초 뒤(plan_v14 의 tR + 1.0) 바로 새 타이어로 바뀜. 이전 24.0 s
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
