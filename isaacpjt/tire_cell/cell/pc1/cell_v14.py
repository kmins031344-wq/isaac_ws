# -*- coding: utf-8 -*-
"""
tire_cell_v14 구동기 (Isaac Sim 안에서 동작)

  import cell_v14; cell_v14.install(car="random", wheels=2)      # 씬 tire_cell_v14.usdc 를 연 뒤 (run_v14.py 가 자동으로 함)

  - Play 를 누를 때마다 차량이 4종(아반떼 CN7 / K5 DL3 / 그랜저 GN7 / K9 RJ) 중 무작위로 바뀜 (Stop 하는 순간 다음 차를 고름)
  - 계획(plans/<차>_<2|4>w.npz)은 차량 TF(허브·스터드 위치)로만 계산된 것. Play 1 초 뒤 실제 물리 허브 위치와 비교해 기록
  - 로봇 4대(휠 로봇 RS080N x2, 너트 로봇 RS013N x2): 물리 텐서 API 로 매 물리 스텝
      관절 목표 위치 + 목표 속도(앞먹임) + 중력 보상 토크. 팔 게인은 씬 USD 값(Gain Tuner, 중력 조건), 레일만 질량 행렬 공식
      관절 토크 한계: RS080N / RS013N 사양 근사 (build_v14.PHYS)
  - 그리퍼 조 4개, 너트 러너 스핀들(380 r/min, 150 N·m): USD 구동 목표
  - 휠: 차의 실제 강체. 너트 체결 관절 -> (너트 다 풀면) 스터드 안내 직선 관절 -> 그리퍼 파지 관절 -> 탈착기/보관대 위에 중력으로 놓임
        관절은 켜는 순간의 실제 상대 자세로 틀을 맞춰서 켬 (순간이동 없음)
  - 너트 20개: 키네마틱 강체. 허브 / 소켓 / 트레이 중 붙어 있는 물체의 물리 자세를 따라감
  - 접촉 기록(예정된 접촉과 예정 밖 접촉 구분, 300 N 넘는 예정 밖 접촉은 보호 정지 경고), 추종 오차, 휠 위치 -> v14_*.csv
  - 계획이 끝나면 타임라인을 멈춤 (처음으로 되감기지 않음)
"""
import csv
import json
import math
import os
import random
import sys
import time

import numpy as np
import omni.physx
import omni.timeline
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
sys.path.insert(0, HERE)
import v14_layout as L  # noqa: E402

CORR_SLEW_DEG = 0.8      # (12/04) 비전 보정(관절 각도 차)이 0.1 s 에 바뀔 수 있는 최대 [deg] = 8 deg/s
TAG = "[cell_v14]"
_state = {}
BANDWIDTH_HZ = 15.0
# 로봇 팔 관절(joint1~6) 게인은 코드에서 계산하거나 덮어쓰지 않음. 셀 씬(tire_cell_v14.usdc)의 관절 drive 에 저장된 값을 그대로 씀.
#   그 값 = Isaac Sim Gain Tuner 로 중력 켠 조건에서 강의 순서(초기값 -> 감쇠비 1.0 -> 안 맞는 관절 직접)로 찾은 값 (2026-12-01 저녁)
#   레일(track_joint)만 Gain Tuner 시험 대상이 아니어서 아래 질량 행렬 공식(대역폭 15 Hz, 임계 감쇠) 그대로
ROBOT_GRAVITY = True                                  # True = 로봇 링크에 중력 적용 (셀 씬은 꺼짐으로 저장돼 있어 install 때 켬). 중력 보상 토크는 step() 에서 계속 넣음
M_FLOOR = {"W": 2.0, "N": 0.6}                        # 손목 관절의 최소 등가 관성 [kg m^2] (그리퍼·공구·휠이 달림)
PSTOP_N = 300.0
FIT_RADIAL, FIT_TILT, FIT_AXIAL = 0.005, 2.0, 0.015      # 휠이 스터드에 걸리는 조건: 허브 축에서 5 mm, 기울기 2 deg, 허브 면에서 15 mm 이내


def _q(x, y, z, w):
    return Gf.Quatd(float(w), Gf.Vec3d(float(x), float(y), float(z)))


def tf_to_mat(t):
    """텐서 자세 [x y z qx qy qz qw] -> 4x4 (열벡터 관례)"""
    x, y, z, qx, qy, qz, qw = [float(v) for v in t]
    R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                  [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                  [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, (x, y, z)
    return T


def mat_to_tf(T):
    R = T[:3, :3]
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        qw, qx, qy, qz = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw, qx, qy, qz = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw, qx, qy, qz = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw, qx, qy, qz = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    return [T[0, 3], T[1, 3], T[2, 3], qx, qy, qz, qw]


def gf_mat(T):
    return Gf.Matrix4d(*[float(v) for v in np.array(T).T.reshape(-1)])


VISION_HDR = ["t", "car", "corner", "shot", "ok", "center_radial_mm", "center_axial_mm", "tilt_deg", "rim_r_err_mm", "nut_mean_mm", "nut_max_mm", "n_blobs", "why"]


def vision_csv_row(row):
    """v14_vision.csv 에 한 줄. 파일이 없거나 비었으면 열 이름 줄부터 (Isaac 안 계산이든 ROS 노드 답이든 같은 함수)"""
    fn = os.path.join(HERE, "v14_vision.csv")
    new = not os.path.exists(fn) or os.path.getsize(fn) == 0
    with open(fn, "a", newline="", encoding="utf-8-sig") as fh:
        wr = csv.writer(fh)
        if new:
            wr.writerow(VISION_HDR)
        wr.writerow(row)


GRIP_LOOKS = ("look_wheel", "look_changer", "look_bal", "look_seat", "look_in")   # v14: look_in = 반입 컨베이어 위 새 타이어 휠     # 그리퍼 카메라로 휠 정면을 찍는 이벤트
NUT_LOOKS = ("look_nuts", "look_hub", "look_tighten")                    # 너트 러너 카메라로 찍는 이벤트 (look_tighten = 조이기 직전, 끼운 휠)


def ck_rot(axis, ang):
    a = np.array(axis, float)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K


def rotvec_np(R):
    c = min(1.0, max(-1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    if th < 1e-9:
        return np.zeros(3)
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


class Controller:
    # ---- 부하 설정 (install() 인자나 ctl.<이름> = 값 으로 바꿀 수 있음)
    stream = "events"            # 실시간 카메라 송출(rqt 보기용): "events" = 촬영 앞뒤 몇 초만, 그 촬영 카메라 1대만 | "always" = 2대 계속 | False = 끔
    stream_res = (320, 200)      # 실시간 송출 해상도 (D455 비율 16:10). 로봇 보정용 촬영(1280x800)과는 별개
    stream_hz = 5.0              # 실시간 송출 주기 [Hz]
    stream_pre, stream_post = 3.0, 3.0   # "events" 모드: 촬영 시각 앞 / 뒤로 송출하는 시간 [s]
    vision_local_too = False     # False = ROS 비전 노드가 듣고 있으면 비전 계산은 노드만 함 (vision_remote_only=False 일 때만 의미 있음)
    vision_remote_only = True    # v14: 비전(휠·허브 좌표, 차량 스캔, 장착 확인)은 PC2 비전 노드만 계산. Isaac 안에서는 계산하지 않음.
                                 #      노드가 없거나 답이 아직 없으면 계획 시계를 멈추고(로봇 제자리) 답을 기다림. False = v10 방식 (노드 없으면 Isaac 안에서 계산)
    photos = "viewport"          # 이벤트 사진: "viewport" = 뷰포트만 | "all" = 뷰포트 + PC 전체 화면 + 로봇 카메라 | False = 안 찍음
    rec_dt = 0.1                 # 재생 기록(replay.npz) 간격 [s]. 0 이하면 기록 안 함
    depth_noise = 0.0            # 촬영 깊이에 D455 잡음 모형(1 m 에서 2 mm x 이 배수)을 더함. 0 = 끔. 난수는 차종·바퀴·촬영으로 고정 -> 실행끼리 같은 잡음

    def __init__(self, car="random", wheels=2, log_only=True):
        self.stage = omni.usd.get_context().get_stage()
        if not self.stage.GetPrimAtPath("/World/SideL/RobotW/track_joint"):
            raise RuntimeError("tire_cell_v14.usdc 가 열려 있지 않음")
        self.tl = omni.timeline.get_timeline_interface()
        self.car_req, self.n_wheels, self.log_only = car, int(wheels), log_only
        w = self.stage.GetPrimAtPath("/World")
        self.fence = json.loads(w.GetCustomDataByKey("v14:fence"))
        self.phys = json.loads(w.GetCustomDataByKey("v14:phys"))
        self.car_key = None
        self.history = []
        # 실행 중 바꾸는 값은 전부 세션 레이어에 씀 (파일은 안 바뀜). 한 레이어로 통일해야 나중 값이 먼저 값을 덮어씀
        with self.sl():
            self.choose_car(first=True)
            self.clean_car_xforms()
            self.reset_run()
            self._init_jaws()
        self.done = False

    def sl(self):
        return Usd.EditContext(self.stage, self.stage.GetSessionLayer())

    def _init_jaws(self):
        for i in range(4):
            for side in L.ACTIVE_SIDES:
                j = self.stage.GetPrimAtPath(f"/World/Side{side}/RobotW/WheelGripper/joints/jaw_{i}_joint")
                j.GetAttribute("drive:linear:physics:maxForce").Set(600.0)       # 조 하나 600 N (타이어를 찌그러뜨리지 않게)

    # ------------------------------------------------------------------ 차량 / 계획
    def choose_car(self, first=False):
        if self.car_req in L.CARS:
            key = self.car_req
            if getattr(self, "car_once", False):              # (12/03) 고른 차종은 한 번만: 다음 정지 -> 재생부터는 다른 차로
                self.car_req = "random"
        else:
            pool = [c for c in L.CARS if c != self.car_key] or list(L.CARS)
            key = random.choice(pool)
        vs = self.stage.GetPrimAtPath("/World/Car").GetVariantSets().GetVariantSet("model")
        vs.SetVariantSelection(key)
        self.car_key = key
        self.info = L.car_info(key)
        self.info_nom = L.car_info(key)                        # 계획이 가정한 자리 (명목). self.info 는 실제 자리 (정답 비교·물리용)
        self.car_G = self.make_car_offset()
        with self.sl():
            vp = self.stage.GetPrimAtPath("/World/Car/Vehicle")
            if vp:
                UsdGeom.Xformable(vp).GetOrderedXformOps()[0].Set(gf_mat(self.car_G @ np.array(self.info_nom["T_car"])))
            lp = self.stage.GetPrimAtPath("/World/Car/LiftPads")   # 리프트 패드는 차 밑 잭 포인트에 맞춰 놓는 것이므로 차와 같이 옮김
            if lp:
                xf = UsdGeom.Xformable(lp)
                ops = [o for o in xf.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTransform]
                (ops[0] if ops else xf.AddTransformOp()).Set(gf_mat(self.car_G))
        for cc in self.info["corners"].values():
            cc["T_hub"], cc["T_wheel"] = self.car_G @ np.array(cc["T_hub"]), self.car_G @ np.array(cc["T_wheel"])
            cc["studs"] = np.array(cc["studs"]) @ self.car_G[:3, :3].T + self.car_G[:3, 3]
        self.info["T_car"] = self.car_G @ np.array(self.info["T_car"])
        # 허브를 돌려 놓기 (hub_spin = None | "random"(±30도) | 각도): 브레이크 역할을 하는 축 구동의 목표각을 바꿈 -> Play 직후 허브·휠·너트가 그 각도로 돎
        hs = getattr(self, "hub_spin", None)
        self.hub_phi = 0.0
        self.turn_hub(0.0 if hs is None else (random.uniform(-30.0, 30.0) if hs == "random" else float(hs)))
        if self.hub_phi:
            print(TAG, "hub turned %.1f deg for this run" % self.hub_phi)
        self.corr, self.wheel_phi, self.hub_meas, self.clr_meas, self.grip_roll = {}, {}, {}, {}, {}
        self.load_plan()
        print(TAG, "vehicle for next Play: %s (%s), %d wheels, plan %.1f s%s" % (self.info["label"], key, self.n_wheels, self.t_end,
              "" if getattr(self, "car_offset", None) is None else "; car moved from plan by dx %.1f mm, dy %.1f mm, yaw %.2f deg" % (1000 * self.car_off[0], 1000 * self.car_off[1], self.car_off[2])))

    def make_car_offset(self):
        """차를 계획 위치에서 일부러 옮겨 놓음 (비전이 찾아가야 함). ctl.car_offset = None | "random" | (dx_m, dy_m, yaw_deg)"""
        req = getattr(self, "car_offset", None)
        G = np.eye(4)
        if req is None:
            self.car_off = (0.0, 0.0, 0.0)
            return G
        if req == "random":
            req = (random.uniform(-0.03, 0.03), random.uniform(-0.05, 0.05), random.uniform(-1.5, 1.5))
        dx, dy, yaw = float(req[0]), float(req[1]), math.radians(float(req[2]))
        self.car_off = (dx, dy, math.degrees(yaw))
        fl, rl = np.array(self.info_nom["corners"]["FL"]["T_hub"])[:3, 3], np.array(self.info_nom["corners"]["RL"]["T_hub"])[:3, 3]
        piv = np.array([L.CX, (fl[1] + rl[1]) / 2, 0.0])
        G[:3, :3] = [[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]
        G[:3, 3] = piv - G[:3, :3] @ piv + np.array([dx, dy, 0.0])
        return G

    def clean_car_xforms(self):
        """물리가 재생 중/정지 때 차 강체(차체·너클·허브·휠)에 써 둔 자세 값을 지움.
        그 값은 차종 변형(variant)보다 우선해서, 안 지우면 다음 차의 바퀴·차체가 이전 차 위치에 그려짐"""
        n = 0
        for layer in (self.stage.GetSessionLayer(), self.stage.GetRootLayer()):
            for name in ["Body"] + ["%s_%s" % (b, c) for b in ("Knuckle", "Hub", "Wheel") for c in ("FL", "FR", "RL", "RR")]:
                spec = layer.GetPrimAtPath("/World/Car/Vehicle/" + name)
                if not spec:
                    continue
                for prop in list(spec.properties):
                    if prop.name.startswith("xformOp") or prop.name in ("physics:velocity", "physics:angularVelocity"):
                        spec.RemoveProperty(prop)
                        n += 1
        if n:
            print(TAG, "cleared %d stale car transform values left by the previous run" % n)

    async def refresh_car(self):
        """차종을 바꾼 뒤 차 프림을 껐다 켬: 안 하면 화면에 이전 차의 차체·휠 메시가 남음 (렌더러가 변형 전환 때 메시를 다시 안 읽음)"""
        import omni.kit.app as kit_app
        car = self.stage.GetPrimAtPath("/World/Car")
        with self.sl():
            car.SetActive(False)
        for _ in range(4):
            await kit_app.get_app().next_update_async()
        with self.sl():
            car.SetActive(True)
        for _ in range(4):
            await kit_app.get_app().next_update_async()
        with self.sl():
            self.reset_run()
        self.ready = True

    def load_plan(self):
        d = np.load(os.path.join(HERE, "plans", "%s_%dw.npz" % (self.car_key, self.n_wheels)))
        self.hz = float(d["hz"])
        self.sides = {}
        for side in L.ACTIVE_SIDES:
            meta = json.loads(str(d[side + "_meta"]))
            sd = {k: d["%s_%s" % (side, k)] for k in ("t", "rail_w", "q_w", "jaw", "rail_n", "q_n", "spin", "head")}   # v14: head = 헤드 축 반지름 [m]
            sd["meta"] = meta
            sd["events"] = sorted(meta["events"], key=lambda e: e["t"])
            sd["corners"] = L.corners(side)
            sd["T_side"], sd["back"] = L.side_frame(side)
            # 계획 속도 (앞먹임): 중앙 차분
            for k in ("q_w", "q_n", "rail_w", "rail_n"):
                sd["d" + k] = np.gradient(sd[k], 1.0 / self.hz, axis=0)
            self.sides[side] = sd
        self.t_end = max(float(self.sides[s]["t"][-1]) for s in self.sides)
        self.marks = self.sides["L"]["meta"]["marks"]
        # 너트가 허브에 앉은 자세 (허브 좌표계): 계획의 너트 자리(TF) -> 설계 허브 자세 기준 상대값
        self.nut_seat = {}
        for side, sd in self.sides.items():
            for key, p in sd["meta"]["seat_local"].items():
                w, k = [int(v) for v in key.split("_")]
                if w not in sd["meta"].get("wheel_idx", list(range(self.n_wheels // 2))):     # (12/03) 계획에 든 바퀴만 (뒷바퀴만 = [1])
                    continue
                c = sd["corners"][w]
                Th = np.array(self.info_nom["corners"][c]["T_hub"])       # 계획의 너트 자리는 명목 차 위치 기준 -> 허브 좌표로 바꿀 때도 명목 허브로 (차를 옮겨 놓으면 너트도 허브를 따라감)
                pw = sd["T_side"] @ np.array([p[0], p[1], p[2], 1.0])
                rel = np.eye(4)
                rel[:3, 3] = (np.linalg.inv(Th) @ pw)[:3]
                self.nut_seat[(c, k)] = rel
        # 이 차의 허브 스터드 좌표 (허브 좌표계) - 계획에 안 쓰인 바퀴의 너트도 제자리에 두려고
        for c in ("FL", "FR", "RL", "RR"):
            for k in range(5):
                if (c, k) not in self.nut_seat:
                    sp = self.stage.GetPrimAtPath(f"/World/Car/Vehicle/Hub_{c}/stud_{k}")
                    rel = np.eye(4)
                    if sp:
                        m = UsdGeom.Xformable(sp).GetLocalTransformation()
                        rel[:3, 3] = [m[3][0], m[3][1], self.info["pad1"][c]]
                    self.nut_seat[(c, k)] = rel

    # ------------------------------------------------------------------ 실행 상태
    def reset_run(self):
        self.t, self.views, self.k_ev = 0.0, None, {"L": 0, "R": 0}
        self.vis_pending = None
        self.corr, self.ros_wait, self.scan = {}, {}, None
        self.stream_close_all()
        self._s_win, self._s_next = None, 0.0
        self.perf = {"vision_local_n": 0, "vision_local_ms": 0.0, "vision_remote_n": 0, "vision_fallback_n": 0, "stream_frames": 0}
        self.nut_att = {(c, k): ("hub", None) for c in ("FL", "FR", "RL", "RR") for k in range(5)}
        self.wheel_state = {c: "clamp" for c in ("FL", "FR", "RL", "RR")}
        self.new_tire, self.old_count = set(), {"L": 0, "R": 0}
        self.wf, self.wf_done = {}, set()                         # v14: 작업자 쪽 흐름 애니메이션 (휠별)
        self.pairs, self.rows, self.evrows, self.pstops, self.fails = {}, [], [], [], []
        self.nut_last, self.body0, self.body_max, self.next_flush = {}, None, (0.0, 0.0), 30.0
        self.rec = None                                               # (12/04) 차를 다시 불러오면 재생 기록도 새로 (예전 프림 목록 버림)
        self.bal_slide, self.bal_move = {}, {}                  # 밸런서 위 휠 위치(장착 위치에서 로봇 쪽으로 [m]), 작업자가 밀고 당기는 구간 (t0, t1, 시작, 끝)
        self.bal_extra = {}                                       # 휠별: 밸런서에서 더 돌릴 각도 [deg] (재장착 때 구멍-스터드 맞춤)
        self.bal_spin, self.bal_angle = {}, {}                  # 밸런서: 측정 회전 구간 (t0, t1), 현재 각도
        self.next_log, self.done, self.paused, self.tf_check = 0.0, False, False, None
        self.last_jaw, self.last_spin, self.err_max = {}, {}, {}
        self.last_head, self.head_goal = {}, {}                         # v14: 헤드 축 반지름 (보낸 값, 카메라가 잰 표준 PCD 반지름)
        self.wall0 = time.time()
        self.contact_err = None
        for c in ("FL", "FR", "RL", "RR"):
            jp = f"/World/Car/Vehicle/Joints/nut_clamp_{c}"
            self._set(jp, "physics:localPos0", Gf.Vec3f(0, 0, 0))
            self._set(jp, "physics:localRot0", Gf.Quatf(1, 0, 0, 0))
            self._set(jp, "physics:jointEnabled", True)
            self._set(f"/World/CarJoints/stud_guide_{c}", "physics:jointEnabled", False)
            self._set(f"/World/Grasp/grip_{c}", "physics:jointEnabled", False)
            self._set(f"/World/Grasp/bal_{c}", "physics:jointEnabled", False)
            for kind in ("old", "new"):
                p = self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_{kind}")
                if p:
                    UsdGeom.Imageable(p).MakeInvisible()
        self.fence_pose(0.0)
        self.write_nuts(design=True)

    def _set(self, path, attr, val):
        p = self.stage.GetPrimAtPath(path)
        if p and p.GetAttribute(attr):
            p.GetAttribute(attr).Set(val)

    def sample(self, arr, t):
        x = min(max(t * self.hz, 0.0), len(arr) - 1.0)
        i = min(int(x), len(arr) - 2)
        return arr[i] + (arr[i + 1] - arr[i]) * (x - i)

    # ------------------------------------------------------------------ 텐서 뷰
    def make_views(self):
        import omni.physics.tensors as tensors
        sim = tensors.create_simulation_view("numpy")
        sim.set_subspace_roots("/")
        V = {"sim": sim}
        V["W"] = sim.create_articulation_view("/World/Side*/RobotW")
        V["N"] = sim.create_articulation_view("/World/Side*/RobotN")
        V["nuts"] = sim.create_rigid_body_view("/World/Nuts/*")
        V["hub"] = sim.create_rigid_body_view("/World/Car/Vehicle/Hub_*")
        V["wheel"] = sim.create_rigid_body_view("/World/Car/Vehicle/Wheel_*")
        V["spindle"] = sim.create_rigid_body_view("/World/Side*/RobotN/Spindle_*")      # v14: 스핀들(소켓) 5개
        V["carriage"] = sim.create_rigid_body_view("/World/Side*/RobotN/world")
        V["grip"] = sim.create_rigid_body_view("/World/Side*/RobotW/WheelGripper/base")
        V["body"] = sim.create_rigid_body_view("/World/Car/Vehicle/Body")
        for k in ("W", "N", "nuts", "hub", "wheel", "spindle", "carriage", "grip"):
            v = V[k]
            if v is None or v.count == 0:
                raise RuntimeError("tensor view %s is empty" % k)
        side_of = lambda p: "L" if "/SideL/" in p else "R"  # noqa: E731
        V["W_side"] = [side_of(p) for p in V["W"].prim_paths]
        V["N_side"] = [side_of(p) for p in V["N"].prim_paths]
        V["sp_idx"] = {(side_of(p), int(p.rsplit("_", 1)[1])): i for i, p in enumerate(V["spindle"].prim_paths)}   # (쪽, 소켓 번호) -> 뷰 번호
        V["ca_idx"] = {side_of(p): i for i, p in enumerate(V["carriage"].prim_paths)}
        V["gr_idx"] = {side_of(p): i for i, p in enumerate(V["grip"].prim_paths)}
        V["hub_idx"] = {p.rsplit("_", 1)[1]: i for i, p in enumerate(V["hub"].prim_paths)}
        V["wh_idx"] = {p.rsplit("_", 1)[1]: i for i, p in enumerate(V["wheel"].prim_paths)}
        V["nut_keys"] = [(p.rsplit("/", 1)[1].split("_")[0], int(p.rsplit("_", 1)[1])) for p in V["nuts"].prim_paths]
        for k in ("W", "N"):
            names = list(V[k].shared_metatype.dof_names)
            order = ["track_joint"] + ["joint%d" % i for i in range(1, 7)]
            V[k + "_order"] = [names.index(n) for n in order]
            V[k + "_ndof"] = len(names)
        nn = list(V["N"].shared_metatype.dof_names)                     # v14: 헤드 관절 (코어 직선 5, 스핀들 회전 5, 캠 링)
        V["N_slide"] = [nn.index("slide_joint_%d" % j) for j in range(5)]
        V["N_spin"] = [nn.index("spindle_joint_%d" % j) for j in range(5)]
        V["N_cam"] = nn.index("cam_joint")
        V["W_base_j"] = list(V["W"].shared_metatype.link_names).index("base") - 1
        self.views = V
        self.tune_gains()
        # 시작 자세: 계획 t=0 자세로 관절 상태를 맞추고 시작 (0 자세에서 끌려 올라가며 부딪히지 않게)
        for k, qk, rk in (("W", "q_w", "rail_w"), ("N", "q_n", "rail_n")):
            v = V[k]
            pos = v.get_dof_positions().copy()
            for i, side in enumerate(V[k + "_side"]):
                sd = self.sides[side]
                full = [sd[rk][0]] + list(np.radians(sd[qk][0]))
                for j, o in enumerate(V[k + "_order"]):
                    pos[i, o] = full[j]
                if k == "N":                                             # v14: 헤드는 계획 시작 값(다 벌림)에서 시작
                    for o in V["N_slide"]:
                        pos[i, o] = float(sd["head"][0])
                    pos[i, V["N_cam"]] = 0.0
            idx = np.arange(v.count, dtype=np.int32)
            v.set_dof_positions(pos, idx)
            v.set_dof_velocities(np.zeros_like(pos), idx)
            v.set_dof_position_targets(pos, idx)
        print(TAG, "tensor views ready: %d wheel robots, %d nut robots, %d nuts" % (V["W"].count, V["N"].count, V["nuts"].count))

    def tune_gains(self):
        """팔 관절 게인은 USD(씬 파일)에 저장된 Gain Tuner 값 그대로 두고 최대 토크만 사양값으로.
        레일만 질량 행렬 대각 성분으로 k = M w^2, d = 2 M w (임계 감쇠, 대역폭 15 Hz). 텐서 단위는 라디안 기준"""
        V = self.views
        w = 2 * math.pi * BANDWIDTH_HZ
        self.gain_rows = []
        for k, lim_key, rail_f in (("W", "rs080n_max_torque", "rail_max_force_w"), ("N", "rs013n_max_torque", "rail_max_force_n")):
            v, n = V[k], V[k + "_ndof"]
            M = np.array(v.get_generalized_mass_matrices()).reshape(v.count, n, n)
            kp, kd, mf = v.get_dof_stiffnesses().copy(), v.get_dof_dampings().copy(), v.get_dof_max_forces().copy()
            lims = [self.phys[rail_f]] + list(self.phys[lim_key])
            for i in range(v.count):
                for j, o in enumerate(V[k + "_order"]):
                    m = max(float(M[i, o, o]), M_FLOOR[k] if j > 0 else 1.0)
                    if j >= 1:
                        mf[i, o] = lims[j]                     # 팔 관절: 게인은 USD 값 그대로, 최대 토크만 사양값
                    else:
                        kp[i, o], kd[i, o], mf[i, o] = m * w * w, 2.0 * m * w, lims[j]
                    if i == 0:
                        self.gain_rows.append([k, j, round(m, 3), round(kp[i, o], 1), round(kd[i, o], 1), lims[j]])
            idx = np.arange(v.count, dtype=np.int32)
            v.set_dof_stiffnesses(kp, idx)
            v.set_dof_dampings(kd, idx)
            v.set_dof_max_forces(mf, idx)
        for r in self.gain_rows:
            print(TAG, "gain %s dof%d  M_ii %.3f  kp %.1f  kd %.1f  max %.0f" % tuple(r))

    # ------------------------------------------------------------------ 관절 켜기 (지금 자세로 틀 맞춤)
    def pose(self, view, i):
        return tf_to_mat(self.views[view].get_transforms()[i])

    def attach_here(self, joint, T0, T1):
        """관절 틀: body0 쪽에 'body1 의 현재 상대 자세'를 넣고 body1 쪽은 원점 -> 켜는 순간 힘이 0"""
        rel = np.linalg.inv(T0) @ T1
        q = mat_to_tf(rel)
        j = self.stage.GetPrimAtPath(joint)
        j.GetAttribute("physics:localPos0").Set(Gf.Vec3f(*[float(v) for v in rel[:3, 3]]))
        j.GetAttribute("physics:localRot0").Set(Gf.Quatf(float(q[6]), Gf.Vec3f(float(q[3]), float(q[4]), float(q[5]))))
        j.GetAttribute("physics:localPos1").Set(Gf.Vec3f(0, 0, 0))
        j.GetAttribute("physics:localRot1").Set(Gf.Quatf(1, 0, 0, 0))
        j.GetAttribute("physics:jointEnabled").Set(True)
        return rel

    def exact_on(self, joint):
        """관절 틀을 설계값(허브 축 = 휠 축)으로 두고 켬. 어긋난 자세를 그대로 굳히지 않음"""
        j = self.stage.GetPrimAtPath(joint)
        for a in ("physics:localPos0", "physics:localPos1"):
            j.GetAttribute(a).Set(Gf.Vec3f(0, 0, 0))
        for a in ("physics:localRot0", "physics:localRot1"):
            j.GetAttribute(a).Set(Gf.Quatf(1, 0, 0, 0))
        j.GetAttribute("physics:jointEnabled").Set(True)

    def turn_hub(self, delta):
        """작업 쪽 허브를 delta 도 더 돌림 (축 구동 목표각 변경 + 정답 좌표 갱신)"""
        self.hub_phi += float(delta)
        with self.sl():
            for c_ in L.corners(L.ACTIVE_SIDES[0]):
                for p_ in Usd.PrimRange(self.stage.GetPrimAtPath("/World/Car")):
                    if p_.GetName() == "axle_" + c_:
                        p_.GetAttribute("drive:angular:physics:targetPosition").Set(float(self.hub_phi))
                cc = self.info["corners"][c_]
                Rz = np.eye(4)
                a_ = math.radians(float(delta))
                Rz[:2, :2] = [[math.cos(a_), -math.sin(a_)], [math.sin(a_), math.cos(a_)]]
                Th0 = np.array(cc["T_hub"])
                Sw = Th0 @ Rz @ np.linalg.inv(Th0)                       # 허브 축 둘레 회전 (월드)
                cc["studs"] = np.array(cc["studs"]) @ Sw[:3, :3].T + Sw[:3, 3]
                cc["T_hub"], cc["T_wheel"] = Th0 @ Rz, np.array(cc["T_wheel"]) @ Rz

    def fit(self, c):
        """허브에 대한 휠 자세: (축에서 벗어난 거리 m, 기울기 deg, 허브 면에서 떨어진 거리 m, 걸림 여부)"""
        V = self.views
        rel = np.linalg.inv(self.pose("hub", V["hub_idx"][c])) @ self.pose("wheel", V["wh_idx"][c])
        rad, tilt, ax = math.hypot(rel[0, 3], rel[1, 3]), math.degrees(math.acos(max(-1.0, min(1.0, rel[2, 2])))), rel[2, 3]
        hole = (math.degrees(math.atan2(rel[1, 0], rel[0, 0])) + 36.0) % 72.0 - 36.0      # 휠 구멍과 스터드의 각도 차 (72도 대칭)
        self.hole_ang = hole
        ok = rad <= FIT_RADIAL and tilt <= FIT_TILT and -0.006 <= ax <= FIT_AXIAL
        if ok and abs(hole) > 1.5:                                 # 구멍(지름 약 14 mm)에 스터드(12 mm)가 들어가려면 PCD 반지름 57 mm 에서 약 1.5도 안
            ok = False
            msg = "wheel holes are %.1f deg off the studs" % hole
            if not self.fails or self.fails[-1][2] != msg:
                self.fails.append([round(self.t, 2), c, msg])
        return rad, tilt, ax, ok

    def do_event(self, side, e):
        V, c = self.views, None
        if "w" in e:
            c = self.sides[side]["corners"][int(e["w"])]
        kind, note = e["kind"], ""
        if kind == "nut_engage":
            # v14: 소켓 5개가 한꺼번에 씌워짐. 이 너트와 축이 가장 가까운 소켓을 찾아 거기에 붙임 (자석 소켓: 다시 조일 때까지 문 채로)
            k = int(e["k"])
            Tn = self.nut_pose((c, k))
            j, Ts, rel = min(((j_, T_, np.linalg.inv(T_) @ Tn) for j_, T_ in ((j_, self.pose("spindle", V["sp_idx"][(side, j_)])) for j_ in range(5))), key=lambda x: math.hypot(x[2][0, 3], x[2][1, 3]))
            tip = rel[:3, 3]
            note = "nut %s_%d -> socket %d (nut is %.1f mm off the socket axis, %.1f mm from tip)" % (c, k, j, 1000 * math.hypot(tip[0], tip[1]), 1000 * (tip[2] - (L.TOOL_LEN)))
            if math.hypot(tip[0], tip[1]) > 0.003:
                i = V["N_side"].index(side)
                je = np.degrees((V["N"].get_dof_positions() - V["N"].get_dof_position_targets())[i][V["N_order"]][1:])
                note += " joint err deg %s" % np.round(je, 2).tolist()
                note += " head r %.1f mm" % (1000 * float(np.mean(V["N"].get_dof_positions()[i][V["N_slide"]])))
            if math.hypot(tip[0], tip[1]) > 0.004:                    # 소켓(육각 21 mm)이 너트에 씌워지려면 축이 4 mm 안으로 맞아야 함
                self.fails.append([round(self.t, 2), c, "socket %d missed nut %d: %.1f mm off axis" % (j, k, 1000 * math.hypot(tip[0], tip[1]))])
                note = "FAIL " + note
            else:
                self.nut_att[(c, k)] = ("socket", (j, rel))
        elif kind == "head_set":
            note = "head PCD set: spindle radius -> %.2f mm (plan %.2f mm%s)" % (1000 * self.head_goal.get(side, float(e["r"])), 1000 * float(e["r"]), ", camera-measured standard PCD" if side in self.head_goal else "")
        elif kind == "nut_seat":
            # (12/02) 조이는 너트 = 지금 소켓에 물려 있는 너트 중 이 자리(스터드 k)에 가장 가까운 것.
            #   앞·뒤를 같이 할 때 앞바퀴는 뒷바퀴에서 푼 너트로 조이므로 (전부 같은 규격) 너트 이름과 바퀴가 다를 수 있음
            k = int(e["k"])
            Ts = self.pose("hub", V["hub_idx"][c]) @ self.nut_seat[(c, k)]
            held = [q for q, (att, _) in self.nut_att.items() if att == "socket" and q[0] in self.sides[side]["corners"]]
            if held:
                key = min(held, key=lambda q: float(np.linalg.norm(self.nut_pose(q)[:3, 3] - Ts[:3, 3])))
                err = float(np.linalg.norm(self.nut_pose(key)[:3, 3] - Ts[:3, 3])) * 1000
                self.nut_att[key] = ("hub", (c, k))
                note = "nut %s_%d tightened to %.0f N·m (spec 107-127; modelled value), %.1f mm from seat%s" % (c, k, L.TORQUE_TARGET, err, "" if key == (c, k) else " (nut taken off %s)" % key[0])
            else:
                self.fails.append([round(self.t, 2), c, "no nut in the sockets for stud %d" % k])
                note = "FAIL no nut in the sockets for %s stud %d" % (c, k)
        elif kind == "nut_store":
            # (12/02) 소켓의 너트를 보관판 스터드에 조여 둠: 그 순간 자세 그대로 캐리지(보관판)에 붙임. ring = 볼트 원 번호
            held = sorted((rel[0], q) for q, (att, rel) in self.nut_att.items() if att == "socket" and q[0] in self.sides[side]["corners"])
            if held:
                j, key = held[0]
                Tc, Tn = self.pose("carriage", V["ca_idx"][side]), self.nut_pose(key)
                rel = np.linalg.inv(Tc) @ Tn
                NPL = L.NUT_PLATE
                ring = int(e.get("ring", 0))
                pcd_r, a_off = NPL["rings"][ring]                    # 볼트 원: 0 = 바깥, 1 = 안쪽 (36도 돌려 놓음)
                off = min(math.hypot(rel[0, 3] - NPL["x"] - 0.5 * pcd_r * math.cos(math.radians(a + a_off)), rel[1, 3] - NPL["y"] - 0.5 * pcd_r * math.sin(math.radians(a + a_off))) for a in L.HEAD_ANG)
                note = "nut %s_%d (socket %d) -> plate ring %d stud, %.1f mm off the stud axis, %.1f mm above the plate" % (key[0], key[1], j, ring, 1000 * off, 1000 * (rel[2, 3] - NPL["top_z"]))
                if off > 0.004:
                    self.fails.append([round(self.t, 2), c, "socket %d missed the plate stud: %.1f mm off axis" % (j, 1000 * off)])
                    note = "FAIL " + note
                self.nut_att[key] = ("plate", (side, rel, ring))
            else:
                note = "FAIL nothing in the sockets to put on the plate"
                self.fails.append([round(self.t, 2), c, note])
        elif kind == "nut_fetch":
            # (12/02) 보관판의 너트를 다시 소켓에 묾 (nut_engage 와 같은 기준: 소켓 축에서 4 mm 안)
            on = sorted(q for q, (att, rel) in self.nut_att.items() if att == "plate" and rel[0] == side and rel[2] == int(e.get("ring", 0)))
            if on:
                key = on[0]
                Tn = self.nut_pose(key)
                j, Ts, rel = min(((j_, T_, np.linalg.inv(T_) @ Tn) for j_, T_ in ((j_, self.pose("spindle", V["sp_idx"][(side, j_)])) for j_ in range(5))), key=lambda x: math.hypot(x[2][0, 3], x[2][1, 3]))
                off = math.hypot(rel[0, 3], rel[1, 3])
                note = "nut %s_%d plate -> socket %d (%.1f mm off the socket axis)" % (key[0], key[1], j, 1000 * off)
                if off > 0.004:
                    self.fails.append([round(self.t, 2), c, "socket %d missed the nut on the plate: %.1f mm off axis" % (j, 1000 * off)])
                    note = "FAIL " + note
                else:
                    self.nut_att[key] = ("socket", (j, rel))
            else:
                note = "FAIL no nut on the plate"
                self.fails.append([round(self.t, 2), c, note])
        elif kind in ("plate_on", "plate_off"):
            note = "nut plate work %s (vision correction for the wheel is %s)" % ("starts" if kind == "plate_on" else "ends", "taken out" if kind == "plate_on" else "back")
        elif kind == "clamp_off":
            # 너트 5개가 다 빠짐: 휠은 스터드에 걸려만 있음 (차축 방향으로만 빠질 수 있는 안내 관절, 틀은 설계값)
            self.exact_on(f"/World/CarJoints/stud_guide_{c}")
            self._set(f"/World/Car/Vehicle/Joints/nut_clamp_{c}", "physics:jointEnabled", False)
            self.wheel_state[c] = "studs"
            note = "all nuts off: wheel %s hangs on studs" % c
        elif kind == "grip":
            Tg, Tw = self.pose("grip", V["gr_idx"][side]), self.pose("wheel", V["wh_idx"][c])
            rel = self.attach_here(f"/World/Grasp/grip_{c}", Tg, Tw)
            # 조가 잡은 순간부터 휠은 로봇이 듦. 스터드 안내는 같이 끔 (로봇 위치 오차가 차를 밀지 않게)
            self._set(f"/World/CarJoints/stud_guide_{c}", "physics:jointEnabled", False)
            self.wheel_state[c] = "gripped"
            i = V["W_side"].index(side)
            je = np.degrees((V["W"].get_dof_positions() - V["W"].get_dof_position_targets())[i][V["W_order"]][1:])
            note = "wheel %s gripped (wheel centre %.1f mm from gripper axis, %.1f mm along it; joint err deg %s)" % (
                c, 1000 * math.hypot(rel[0, 3], rel[1, 3]), 1000 * rel[2, 3], np.round(je, 2).tolist())
        elif kind == "studs_off":
            rad, tilt, ax, ok = self.fit(c)
            note = "wheel %s clear of studs: %.1f mm out, %.1f mm off axis" % (c, 1000 * ax, 1000 * rad)
        elif kind == "rest":
            self._set(f"/World/Grasp/grip_{c}", "physics:jointEnabled", False)
            self.wheel_state[c] = "on_" + e.get("place", "?")
            relg = np.linalg.inv(self.pose("grip", V["gr_idx"][side])) @ self.pose("wheel", V["wh_idx"][c])
            print(TAG, "   at release wheel is %.1f mm along gripper axis, gripper base z %.4f" % (1000 * relg[2, 3], self.pose("grip", V["gr_idx"][side])[2, 3]))
            p = self.views["wheel"].get_transforms()[V["wh_idx"][c]]
            note = "wheel %s released on %s, z = %.4f m" % (c, {"ch": "tire changer", "buf": "buffer stand", "out": "outgoing conveyor", "in": "incoming conveyor"}.get(e.get("place"), "?"), p[2])
        elif kind == "studs_on":
            rad, tilt, ax, ok = self.fit(c)
            note = "wheel %s at stud tips: %.1f mm off hub axis, tilt %.2f deg, %.1f mm out" % (c, 1000 * rad, tilt, 1000 * ax)
        elif kind == "seated":
            rad, tilt, ax, ok = self.fit(c)
            if ok:                                               # 구멍이 스터드에 들어간 경우에만 걸림
                self.exact_on(f"/World/CarJoints/stud_guide_{c}")
                self.wheel_state[c] = "studs"
                note = "wheel %s on studs OK: %.1f mm off axis, tilt %.2f deg, %.1f mm from hub face" % (c, 1000 * rad, tilt, 1000 * ax)
            else:
                self.wheel_state[c] = "MISSED"
                self.fails.append([round(self.t, 2), c, "mount missed: %.1f mm off axis, tilt %.2f deg, %.1f mm from face" % (1000 * rad, tilt, 1000 * ax)])
                note = "FAIL wheel %s NOT on studs (%.1f mm off axis, tilt %.2f deg, %.1f mm from face) -> it will drop when released" % (c, 1000 * rad, tilt, 1000 * ax)
            self._set(f"/World/Grasp/grip_{c}", "physics:jointEnabled", False)
        elif kind == "ungrip":
            note = "gripper opened, wheel %s %s" % (c, "held by studs" if self.wheel_state[c] == "studs" else "NOT held")
        elif kind == "clamp_on":
            rad, tilt, ax, ok = self.fit(c)
            if self.wheel_state[c] == "studs" and ok:
                self.exact_on(f"/World/Car/Vehicle/Joints/nut_clamp_{c}")
                self._set(f"/World/CarJoints/stud_guide_{c}", "physics:jointEnabled", False)
                self.wheel_state[c] = "clamp"
                note = "wheel %s torqued: nuts pulled it %.1f mm onto the hub face" % (c, 1000 * ax)
            else:
                self.fails.append([round(self.t, 2), c, "not clamped (wheel is not on the studs)"])
                note = "FAIL wheel %s not clamped (not on studs)" % c
        elif kind == "change_end" and c in self.wf_done:
            self.wf_done.discard(c)
            self.wheel_state[c] = "on_in"
            note = "wheel %s with the new tire arrived at the incoming conveyor end (changer %.0f s, balancer %.0f s)%s" % (c, dict(L.WF)["changer"], dict(L.WF)["balance"], " (worker turned it %.1f deg)" % self.hand[0] if self.hand[0] else "")
        elif kind == "change_end":
            self.new_tire.add(c)
            UsdGeom.Imageable(self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_new")).MakeVisible()
            o = self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_old")
            sd = self.sides[side]
            tw = float(str(self.info["corners"][c]["tire"]).split("/")[0]) / 1000.0
            T = np.eye(4)
            T[:3, 3] = [L.WK_PILE[0], sd["back"] * L.WK_PILE[1], tw * (0.5 + self.old_count[side])]      # v14: 작업자 쪽 헌 타이어 더미
            UsdGeom.Xformable(o).GetOrderedXformOps()[0].Set(gf_mat(sd["T_side"] @ T))
            UsdGeom.Imageable(o).MakeVisible()
            self.old_count[side] += 1
            note = "tire changed on wheel %s (old tire to the pile)" % c
            if self.wheel_state.get(c) == "on_out":                   # v14: 반출 컨베이어 -> 1 초 뒤 새 타이어를 끼운 모습으로 반입 컨베이어 끝에 나타남
                note += "; " + self.move_wheel_to_in(side, c)
        elif kind == "bal_on":
            Ts, Tw = self.bal_pose(side), self.pose("wheel", V["wh_idx"][c])
            rel = np.linalg.inv(Ts) @ Tw                         # 축(x) 기준: 중심 어긋남 = y,z / 기울기 = 휠 축과 밸런서 축의 각
            rad_ = math.hypot(rel[1, 3], rel[2, 3])
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(rel[0, 2])))))
            if rad_ <= FIT_RADIAL and tilt <= FIT_TILT and abs(rel[0, 3]) <= FIT_AXIAL:
                self.attach_here(f"/World/Grasp/bal_{c}", Ts, Tw)
                self.wheel_state[c] = "on_balancer"
                note = "wheel %s on balancer shaft OK: %.1f mm off axis, tilt %.2f deg, %.1f mm along axis" % (c, 1000 * rad_, tilt, 1000 * rel[0, 3])
            else:
                self.wheel_state[c] = "MISSED"
                self.fails.append([round(self.t, 2), c, "balancer mount missed: %.1f mm off axis, tilt %.2f deg" % (1000 * rad_, tilt)])
                note = "FAIL wheel %s NOT on balancer shaft (%.1f mm off axis, tilt %.2f deg, %.1f mm along axis)" % (c, 1000 * rad_, tilt, 1000 * rel[0, 3])
            self._set(f"/World/Grasp/grip_{c}", "physics:jointEnabled", False)
        elif kind in ("bal_push", "bal_pull"):
            hg = float(self.sides[side]["meta"]["bal"].get("hang", 0.0))
            a0, a1 = (hg, 0.0) if kind == "bal_push" else (0.0, hg + getattr(self, "hand", (0.0, 0.0))[1])
            self.bal_move[side] = (self.t, self.t + float(e.get("dur", 2.5)), a0, a1)
            note = ("worker pushes wheel %s %.0f mm onto the balancer shaft and locks it" if kind == "bal_push" else "worker unlocks wheel %s and pulls it %.0f mm back to the shaft end") % (c, 1000 * hg)
        elif kind == "bal_spin_start":
            # 허브가 돌아가 있으면(look_hub 에서 측정) 밸런서가 그 각도만큼 더 돌고 멈춤 -> 휠의 구멍이 스터드 각도에 맞춰진 채로 로봇이 다시 잡음.
            # (휠하우스 안에서 그리퍼를 돌리면 집게가 차체에 닿으므로 휠을 차 앞에서 돌리지 않음)
            ex = math.radians(self.bal_extra.pop(c, 0.0)) if c else 0.0
            hn = getattr(self, "handling", None)                    # 시험용: 작업자가 휠을 조금 다르게 놓음 (각도 [deg], 축 방향 [m])
            self.hand = (0.0, 0.0) if hn is None else ((random.uniform(-12.0, 12.0), random.uniform(-0.008, 0.008)) if hn == "random" else (float(hn[0]), float(hn[1])))
            if ex:
                zw = self.pose("wheel", self.views["wh_idx"][c])[:3, 2]
                ex *= 1.0 if float(zw @ np.array(self.sides[side]["T_side"])[:3, 0]) > 0 else -1.0
            ex += math.radians(self.hand[0])
            self.bal_spin[side] = (self.t, self.t + float(e.get("dur", L.SPEED["bal_spin_s"])), self.bal_angle.get(side, 0.0), ex)
            note = "balancer spins wheel %s (%.0f r/min peak, %.0f s)%s" % (c, L.SPEED["bal_rpm"], e.get("dur", 0), "; it will stop %.1f deg past the start angle so the wheel holes match the stud angle" % math.degrees(ex) if ex else "")
        elif kind == "bal_spin_end":
            note = "balancer stopped at %.1f deg (wheel %s)" % ((math.degrees(self.bal_angle.get(side, 0.0)) + 180.0) % 360.0 - 180.0, c)
        elif kind == "bal_off":
            self._set(f"/World/Grasp/bal_{c}", "physics:jointEnabled", False)
            self.wheel_state[c] = "gripped"
            note = "wheel %s taken off the balancer" % c
        elif kind == "change_start":
            note = "worker starts tire change on wheel %s" % c
            if self.wheel_state.get(c) == "on_out":                   # v14: 반출 컨베이어 -> 탈착기 -> 밸런서 -> 반입 컨베이어 (휠을 움직여 보여 줌)
                note += "; " + self.wf_start(side, c)
        elif kind == "scan_start":
            self.scan = {"side": side, "hits": [], "next": self.t + 0.3, "n": 0}
            note = "car scan started: nutrunner D455 looks at the car side while the robot travels along the rail"
        elif kind == "scan_end":
            if self.remote_only() and self.scan is not None and self.scan_pending():   # v14: PC2 답이 다 올 때까지 기다렸다가 마무리 (step 에서)
                self.scan["closed"] = True
                self.scan_end_wait = side
                note = "car scan: %d frames sent to PC2, waiting for the vision replies before using them" % self.scan["n"]
            else:
                note = self.scan_finish(side)
        elif kind in NUT_LOOKS + GRIP_LOOKS:
            self.vis_pending = {"kind": kind, "side": side, "c": c, "w": e.get("w"), "n": 0, "t": self.t, "opened": False}
            note = "camera shot of %s %s (%s)" % ("bare hub" if kind == "look_hub" else "wheel", c, "gripper D455" if kind in GRIP_LOOKS else "nutrunner D455")
        else:
            note = kind
        if kind == "rest" and getattr(self, "hub_spin_after", None):   # 시험용: 휠을 뺀 뒤에 허브가 돌아간 경우
            self.turn_hub(float(self.hub_spin_after))
            note += " | TEST: bare hub turned %.1f deg more (now %.1f)" % (float(self.hub_spin_after), self.hub_phi)
        self.evrows.append([round(self.t, 2), side, kind, c or "", note])
        print(TAG, "t=%6.1f %s %s" % (self.t, side, note))
        try:                                                      # 주요 순간의 화면을 실행 기록 폴더에 저장
            import run_record as RR
            if self.__dict__.get("run_dir") is None:              # Play 신호를 놓쳐도 첫 이벤트에서 기록 폴더를 만듦
                RR.start(self)
            RR.console(self, "t=%6.1f %s %s" % (self.t, side, note))
            if kind in RR.PHOTO_EVENTS:
                RR.photo(self, "%s_%s%s" % (kind, c or "", "_%s" % e["k"] if "k" in e else ""))
        except Exception as ex:  # noqa: BLE001
            print(TAG, "photo skipped:", ex)

    # ------------------------------------------------------------------ 비전 (카메라 추정값을 TF 정답과 비교해 기록만 함. 로봇 동작은 아직 TF 계획 그대로)
    def vision_poll(self):
        p = self.vis_pending
        try:
            import vision_capture as VC
            cam = ("/World/Side%s/RobotW/WheelGripper/base/D455/Camera_OmniVision_OV9782_Color" if p["kind"] in GRIP_LOOKS
                   else "/World/Side%s/RobotN/Tool/D455/Camera_OmniVision_OV9782_Color") % p["side"]
            if not p["opened"]:
                VC.open_cam(cam)
                p["opened"] = True
                return
            p["n"] += 1
            if p["n"] < 15:
                return
            got = VC.grab(cam)
            if got is None and p["n"] == 40:                              # 재생 중에 그림이 저절로 안 들어오면 렌더를 한 번 직접 돌림 (시간은 안 흐르게)
                import asyncio
                import omni.replicator.core as rep
                asyncio.ensure_future(rep.orchestrator.step_async(delta_time=0.0, pause_timeline=False))
            if got is None and p["n"] < 120:
                return
            self.vis_pending = None
            VC.close_cam(cam)
            if got is None:
                print(TAG, "vision: no image from", cam)
                if self.remote_only():                                  # v14: 그림 없이 넘어가지 않음 -> 다시 찍음 (그동안 vision_waiting 이 시계를 멈춤)
                    p["n"], p["opened"], p["retry"] = 0, False, p.get("retry", 0) + 1
                    self.vis_pending = p
                    self.wait_note("no camera image for %s %s: taking the shot again (try %d)" % (p["kind"], p["c"], p["retry"]), p["side"], p["c"])
                return
            rgb, dep, K, T_wc = got
            shot = {"p": p, "rgb": rgb, "dep": self.noisy(dep, "%s_%s_%s" % (self.car_key, p["c"], p["kind"])), "dep_clean": dep, "K": K, "T_wc": T_wc, "gt": self.vision_gt(p)}
            self.save_shot_async(shot)
            if self.remote_only():                                     # v14: PC2 노드만 계산. 보낼 때까지(노드가 생길 때까지) 계획 시계를 멈춤
                if not getattr(self, "vision_control", True) and p["kind"] != "look_seat":
                    self.ros_publish(shot, remote=False)                # TF 만 쓰는 실행: 노드가 있으면 비교 기록만 (기다리지 않음)
                    return
                self.vis_remote_q = shot
                self.remote_send()
                return
            # 비전 계산을 어디서 할지: ROS 비전 노드가 듣고 있으면 노드만 계산 (Isaac 은 그림만 보내고 다음 스텝으로 넘어감).
            # 장착 확인(look_seat)은 실패하면 바로 멈춰야 하는 안전 확인이라 항상 Isaac 안에서 바로 계산한다.
            remote = p["kind"] != "look_seat" and not getattr(self, "vision_local_too", False) and self.ros_listening()
            if remote and self.ros_publish(shot, remote=True):
                self.perf["vision_remote_n"] += 1
                return
            det = self.detect_local(shot)
            self.vision_after(shot, det, "in-process")
            self.ros_publish(shot, remote=False)                        # 노드가 있으면 같은 그림을 보내 비교 기록만 남김
        except Exception as ex:  # noqa: BLE001  비전이 실패해도 작업은 계속
            import traceback
            traceback.print_exc()
            print(TAG, "vision error (ignored):", ex)
            self.vis_pending = None

    # ------------------------------------------------------------------ v14: PC2 전용 비전 (Isaac 안 계산 없음)
    # ------------------------------------------------------------------ v14 작업자 쪽 흐름 (휠을 경로대로 옮겨 보여 줌, 물리 접촉 없음)
    def wf_start(self, side, c):
        """반출 컨베이어 안쪽 끝의 휠을: 반출 이동 -> 탈착기(타이어 교체) -> 밸런서(회전) -> 반입 끝 -> 반입 이동.
        시간은 L.WF (계획과 같은 값). 위치는 한쪽 기준 좌표로 계산하고 T_side 로 월드로 바꿈"""
        sd = self.sides[side]
        b, Ts = sd["back"], np.array(sd["T_side"], float)
        T0 = np.linalg.inv(Ts) @ self.pose("wheel", self.views["wh_idx"][c])      # 지금 휠 (한쪽 기준)
        R0, p0 = T0[:3, :3].copy(), T0[:3, 3].copy()
        hw = float(sd["meta"]["half_w"])
        z_cv = p0[2]
        x_end = L.CV_X_OUT + 0.38
        hn = getattr(self, "handling", None)                    # 시험용: 작업자가 반입 컨베이어에 휠을 조금 돌려 올려놓음
        self.hand = (0.0, 0.0) if hn is None else ((random.uniform(-12.0, 12.0), random.uniform(-0.008, 0.008)) if hn == "random" else (float(hn[0]), float(hn[1])))
        Ry = np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0]])                   # 눕힌 휠(바깥면 위) -> 세운 휠(바깥면 +x, 밸런서 축 방향)
        Rb = Ry @ R0
        Rin = ck_rot(np.array([0.0, 0, 1]), math.radians(self.hand[0])) @ R0
        P_out = np.array([x_end, p0[1], z_cv])
        P_ch = np.array([L.WK_CH[0], b * L.WK_CH[1], L.CH_TOP + hw + 0.003])
        P_bal = np.array([L.WK_BAL[0] + 0.05, b * L.WK_BAL[1], L.BAL_Z])
        P_in0 = np.array([x_end, b * L.CV_IN_D, z_cv])
        P_in1 = np.array([L.CV_X, b * L.CV_IN_D, z_cv])
        up = np.array([0, 0, 0.30])
        D = dict(L.WF)
        K = []                                                               # (끝 시각, 끝 위치, 끝 자세, 이름)
        t = 0.0
        def add(d, p, R, nm):
            nonlocal t
            t += d
            K.append((t, p, R, nm))
        add(D["cv_out"], P_out, R0, "cv_out")
        add(D["to_changer"] * 0.3, P_out + up, R0, "to_changer")
        add(D["to_changer"] * 0.4, P_ch + up, R0, "to_changer")
        add(D["to_changer"] * 0.3, P_ch, R0, "to_changer")
        add(D["changer"], P_ch, R0, "changer")
        add(D["to_balancer"] * 0.25, P_ch + up, R0, "to_balancer")
        add(D["to_balancer"] * 0.5, P_bal + np.array([0.32, 0, 0]), Rb, "to_balancer")
        add(D["to_balancer"] * 0.25, P_bal, Rb, "to_balancer")
        add(D["balance"], P_bal, Rb, "balance")
        add(D["to_in"] * 0.25, P_bal + np.array([0.32, 0, 0]), Rb, "to_in")
        add(D["to_in"] * 0.5, P_in0 + up, Rin, "to_in")
        add(D["to_in"] * 0.25, P_in0, Rin, "to_in")
        add(D["cv_in"], P_in1, Rin, "cv_in")
        self.wf[c] = {"side": side, "t0": self.t, "p0": p0, "R0": R0, "K": K, "swapped": False, "Ts": Ts,
                      "bal": (t - D["to_in"] - D["cv_in"] - D["balance"], t - D["to_in"] - D["cv_in"]), "ch_mid": D["cv_out"] + D["to_changer"] + 0.5 * D["changer"]}
        self.wheel_state[c] = "worker_side"
        return "conveyor -> changer %.0f s -> balancer %.0f s -> incoming conveyor (%.1f s in all)" % (D["changer"], D["balance"], t)

    def wf_tick(self):
        V = self.views
        tf = None
        moved = list(self.wf)
        for c, w in list(self.wf.items()):
            u_t = self.t - w["t0"]
            pa, Ra, ta = w["p0"], w["R0"], 0.0
            seg = None
            for (tb, pb, Rb, nm) in w["K"]:
                if u_t <= tb:
                    seg = (ta, tb, pa, pb, Ra, Rb, nm)
                    break
                pa, Ra, ta = pb, Rb, tb
            if seg is None:                                                  # 끝: 반입 끝에 내려놓고 물리로 넘김
                ta, tb, pa, pb, Ra, Rb, nm = w["K"][-1][0], w["K"][-1][0], w["K"][-1][1], w["K"][-1][1], w["K"][-1][2], w["K"][-1][2], "end"
            u = 1.0 if tb <= ta else min(max((u_t - ta) / (tb - ta), 0.0), 1.0)
            s = u * u * (3 - 2 * u)
            p = pa + (pb - pa) * s
            rv = rotvec_np(Ra.T @ Rb)
            ang = float(np.linalg.norm(rv))
            R = Ra @ ck_rot(rv / ang, s * ang) if ang > 1e-9 else Ra.copy()
            b0, b1 = w["bal"]
            phi = 0.0
            if b0 < u_t < b1:                                                # 밸런서: 축(+x) 둘레로 회전 (가속-등속-감속, 정수 바퀴 -> 구멍 각도 그대로)
                v = (u_t - b0) / (b1 - b0)
                turns, ramp = 5, 0.25
                f = 0.5 * v * v / ramp if v < ramp else ((1 - ramp) - 0.5 * (1 - v) ** 2 / ramp if v > 1 - ramp else 0.5 * ramp + (v - ramp))
                phi = 2 * math.pi * turns * f / (1 - ramp)
                R = ck_rot(np.array([1.0, 0, 0]), phi) @ R
                sp = self.stage.GetPrimAtPath("/World/Side%s/Balancer/spindle" % w["side"])
                if sp:
                    Tsp = np.eye(4)
                    Tsp[:3, :3] = ck_rot(np.array([1.0, 0, 0]), phi)
                    Tsp[:3, 3] = [L.WK_BAL[0], self.sides[w["side"]]["back"] * L.WK_BAL[1], L.BAL_Z]
                    UsdGeom.Xformable(sp).GetOrderedXformOps()[0].Set(gf_mat(Tsp))
            if not w["swapped"] and u_t >= w["ch_mid"]:                      # 탈착기 가운데: 새 타이어, 헌 타이어는 더미로
                w["swapped"] = True
                self.swap_tire(w["side"], c)
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, p
            Tw = w["Ts"] @ T
            if tf is None:
                tf = np.array(V["wheel"].get_transforms(), dtype=np.float32)
            i = V["wh_idx"][c]
            tf[i] = np.array(mat_to_tf(Tw), dtype=np.float32)
            if seg is None:
                del self.wf[c]
                self.wf_done.add(c)
        if tf is not None:
            idx = np.array([V["wh_idx"][c] for c in moved], dtype=np.int32)
            V["wheel"].set_transforms(tf, idx)
            vel = np.array(V["wheel"].get_velocities(), dtype=np.float32)
            vel[idx] = 0.0
            V["wheel"].set_velocities(vel, idx)

    def swap_tire(self, side, c):
        """새 타이어 표시를 켜고 헌 타이어를 작업자 쪽 더미에 쌓음"""
        self.new_tire.add(c)
        UsdGeom.Imageable(self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_new")).MakeVisible()
        o = self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_old")
        sd = self.sides[side]
        tw = float(str(self.info["corners"][c]["tire"]).split("/")[0]) / 1000.0
        T = np.eye(4)
        T[:3, 3] = [L.WK_PILE[0], sd["back"] * L.WK_PILE[1], tw * (0.5 + self.old_count[side])]
        UsdGeom.Xformable(o).GetOrderedXformOps()[0].Set(gf_mat(sd["T_side"] @ T))
        UsdGeom.Imageable(o).MakeVisible()
        self.old_count[side] += 1
        self.evrows.append([round(self.t, 2), side, "tire_swap", c, "tire changed on wheel %s at the changer (old tire to the pile)" % c])

    def move_wheel_to_in(self, side, c):
        """v14: 반출 컨베이어 안쪽 끝의 휠을 반입 컨베이어 안쪽 끝으로 옮김 (컨베이어·작업자 공정은 시간 없이 생략).
        놓인 방향(구멍 각도) 그대로 옮기고, 시험용 handling=(각도, m) 이 있으면 작업자가 휠을 그만큼 돌려 올려놓은 것으로 봄 -> look_in 이 재서 손목으로 맞춤"""
        V, sd = self.views, self.sides[side]
        i = V["wh_idx"][c]
        tf = np.array(V["wheel"].get_transforms(), dtype=np.float32)
        d_local = np.array([0.0, sd["back"] * (L.CV_IN_D - L.CV_OUT_D), 0.0])
        tf[i, :3] = tf[i, :3] + (np.array(sd["T_side"])[:3, :3] @ d_local).astype(np.float32)
        hn = getattr(self, "handling", None)
        self.hand = (0.0, 0.0) if hn is None else ((random.uniform(-12.0, 12.0), random.uniform(-0.008, 0.008)) if hn == "random" else (float(hn[0]), float(hn[1])))
        if self.hand[0]:
            a = math.radians(self.hand[0]) / 2.0
            qx, qy, qz, qw = [float(v) for v in tf[i, 3:7]]
            rz, rw = math.sin(a), math.cos(a)                          # 세계 z 축(눕힌 휠의 축) 둘레 회전 qr * q
            tf[i, 3:7] = [rw * qx - rz * qy, rw * qy + rz * qx, rw * qz + rz * qw, rw * qw - rz * qz]
        idx = np.array([i], dtype=np.int32)
        V["wheel"].set_transforms(tf, idx)
        vel = np.array(V["wheel"].get_velocities(), dtype=np.float32)
        vel[i] = 0.0
        V["wheel"].set_velocities(vel, idx)
        self.wheel_state[c] = "on_in"
        return "wheel %s moved to the incoming conveyor end%s" % (c, " (worker turned it %.1f deg)" % self.hand[0] if self.hand[0] else "")

    def remote_only(self):
        return bool(getattr(self, "vision_remote_only", True))

    def pc2_alive(self):
        """PC2 비전 노드(v14)의 살아 있음 신호가 최근 5 초(실제 시간) 안에 왔는지"""
        try:
            import ros_bridge_v14 as RB
            return bool(RB.pc2_alive(float(getattr(self, "pc2_timeout_s", 5.0))))
        except Exception:  # noqa: BLE001
            return False

    def resend(self, k, w):
        """답이 10 초(실제 시간) 넘게 없는 촬영을 같은 id 로 다시 보냄 (PC2 가 다시 켜졌거나 메시지를 놓친 경우). 버리지 않음"""
        try:
            import ros_bridge_v14 as RB
            import vision_v14 as VZ
            fr = w.get("frame")
            if fr is None and w.get("shot") is not None:
                s = w["shot"]
                fr = ("gripper" if w["kind"] in GRIP_LOOKS else "nutrunner", s["rgb"], s["dep"], s["K"], s["T_wc"])
            if fr is None:
                return
            w["resend"] = w.get("resend", 0) + 1
            cam, rgb, dep, K, T_wc = fr
            if RB.publish_shot(cam, rgb, dep, K, T_wc, w["t"], {"id": k, "kind": w["kind"], "car": self.car_key, "corner": w["c"], "fit": VZ.FIT}, resend=w["resend"]):
                w["wall"] = time.time()
                self.wait_note("no PC2 reply for %s %s in 10 s: sent again (try %d)" % (w["kind"], w["c"], w["resend"]), w["side"], w["c"])
        except Exception as ex:  # noqa: BLE001
            print(TAG, "resend failed:", ex)

    def remote_send(self):
        """대기 중인 촬영(vis_remote_q)을 PC2 노드로 보냄. 노드가 없으면 다음 스텝에 다시 시도 (그동안 계획 시계는 멈춤)"""
        shot = self.__dict__.get("vis_remote_q")
        if shot is None:
            return
        if self.ros_listening() and self.ros_publish(shot, remote=True):
            self.perf["vision_remote_n"] += 1
            self.vis_remote_q = None
            return
        self.wait_note("no PC2 vision node listening: holding the robots until it is running (shot %s %s)" % (shot["p"]["kind"], shot["p"]["c"]), shot["p"]["side"], shot["p"]["c"])

    def wait_note(self, text, side="-", c=""):
        """기다리는 동안 10 초(실제 시간)마다 한 줄 기록"""
        now = time.time()
        if now - self.__dict__.get("_wait_note_t", 0.0) >= 10.0:
            self._wait_note_t = now
            self.evrows.append([round(self.t, 2), side, "vision_wait", c, text])
            print(TAG, "t=%6.1f %s" % (self.t, text))

    def scan_pending(self):
        return any(w.get("kind") == "scan" for w in (getattr(self, "ros_wait", None) or {}).values())

    def vision_waiting(self):
        """계획 시계를 멈춰야 하면 True: PC2 로 아직 못 보낸 촬영, 답을 기다리는 보정용 촬영, 노드 없는 차량 스캔, 스캔 답 대기"""
        if not self.remote_only():
            return False
        if not self.pc2_alive():                                       # PC2 가 없으면 셀 전체 정지 (시작도 안 함, 도중에 끊기면 그 자리에서 멈춤)
            self.wait_note("PC2 vision node not running (no heartbeat on /vision/heartbeat): the whole cell is stopped until it is")
            return True
        if self.__dict__.get("vis_remote_q") is not None or self.__dict__.get("scan_end_wait"):
            return True
        vp = self.__dict__.get("vis_pending")
        if vp and vp.get("retry"):                                     # 그림을 다시 찍는 중
            return True
        if self.__dict__.get("scan") is not None and not self.scan.get("closed") and not self.ros_listening():
            self.wait_note("no PC2 vision node listening: car scan holds until it is running", self.scan["side"])
            return True
        for w in (getattr(self, "ros_wait", None) or {}).values():
            if not w.get("applied") and w.get("shot") is not None:
                self.wait_note("waiting for PC2 vision reply (%s %s, %.0f s so far)" % (w["kind"], w["c"], time.time() - w.get("wall", time.time())), w["side"], w["c"])
                return True
        return False

    def scan_hit_from_reply(self, r, w):
        """차량 스캔 한 장에 대한 PC2 답 -> 스캔 후보 (Isaac 안 scan_tick 과 같은 거름 조건)"""
        sc = self.__dict__.get("scan")
        if sc is None or not r.get("ok") or r.get("nuts") is None:
            return
        if float(r.get("rim_inlier", 1.0)) < 0.4 or float(r.get("pcd_res", 0.0)) > 0.003:
            return
        rgb, K, T_wc = w["img"]
        u = r.get("u")
        if u is not None and not (0.2 * K[0, 2] < float(u) < 1.8 * K[0, 2]):   # 화면 가장자리에 걸린 휠은 버림
            return
        det = self.det_from_reply(r, T_wc)
        sc["hits"].append({"t": w["t"], "center": np.array(r["center"], float), "axis": np.array(r["axis_out"], float), "rim_inch": r.get("rim_inch"),
                           "off": abs(float(u) - K[0, 2]) if u is not None else 0.0, "tire_r": r.get("tire_r"), "clearance": r.get("clearance"), "img": (rgb, K, T_wc, det)})

    def vision_gt(self, p):
        """정답 = 지금 물리에서 읽은 허브 자세 (차가 리프트 위에서 밀리면 그것까지 반영). 비교 기록에만 씀"""
        c = p["c"]
        info = self.true_info()
        cc = info["corners"][c]
        axis = cc["T_wheel"][:3, 2] / np.linalg.norm(cc["T_wheel"][:3, 2])
        face = cc["T_wheel"][:3, 3] + axis * (info["pad1"][c] - 0.012 + 0.050)
        if p["kind"] == "look_hub":
            axis = np.array(cc["T_hub"])[:3, 2] / np.linalg.norm(np.array(cc["T_hub"])[:3, 2])
        gt = {"center": face, "axis_out": axis, "studs": np.array(cc.get("pockets", cc["studs"])), "rim_r": int(str(cc["tire"]).upper().split("R")[-1][:2]) * 0.0254 / 2}
        if p["kind"] == "look_hub":                                # 정답 = 스터드 끝 5점과 그 평면의 중심
            tipc = np.array(cc["T_hub"])[:3, 3] + axis * (info["pad1"][c] - 0.012 + 0.027)
            S_ = np.array(cc["studs"])
            gt = {"center": tipc, "axis_out": axis, "studs": S_ - np.outer((S_ - tipc) @ axis, axis), "rim_r": None}
        return gt

    def noisy(self, dep, key):
        """depth_noise > 0 이면 같은 key 에는 언제나 같은 잡음 (적용 전/후 실행을 같은 조건으로 비교)"""
        s = float(getattr(self, "depth_noise", 0.0) or 0.0)
        if s <= 0:
            return dep
        import zlib
        import vision_v14 as VZ
        d = np.where(np.isfinite(dep), dep, 0.0).astype(np.float64)
        d = VZ.add_depth_noise(d, np.random.default_rng(zlib.crc32(key.encode())), s)
        return np.where(d > 0, d, 0.0).astype(np.float32)

    def save_shot_async(self, shot):
        """촬영 원본(logs/vision/run_*.npz) 저장. 압축이 0.1~0.3 s 걸려서 물리 스텝을 막지 않게 따로 돌림"""
        import threading
        p, gt = shot["p"], shot["gt"]
        fn = os.path.join(HERE, "logs", "vision", "run_%s_%s_%s.npz" % (self.car_key, p["c"], p["kind"]))
        gtj = json.dumps({k: np.array(v).tolist() if not isinstance(v, float) else v for k, v in gt.items()})

        def _save(rgb=shot["rgb"], dep=shot.get("dep_clean", shot["dep"]), K=shot["K"], T_wc=shot["T_wc"]):     # 잡음 없는 원본 저장 (compare_fit 가 잡음을 따로 넣음)
            try:
                os.makedirs(os.path.dirname(fn), exist_ok=True)
                np.savez_compressed(fn, rgb=rgb, depth=dep, K=K, T_wc=T_wc, gt=gtj)
            except Exception as ex:  # noqa: BLE001
                print(TAG, "vision npz not saved:", ex)
        threading.Thread(target=_save, daemon=True).start()

    def detect_local(self, shot):
        import vision_v14 as VZ
        t0 = time.time()
        rgb, dep, K = shot["rgb"], shot["dep"], shot["K"]
        det = VZ.detect_hub(rgb, dep, K) if shot["p"]["kind"] == "look_hub" else VZ.detect_wheel(rgb, dep, K)
        self.perf["vision_local_n"] += 1
        self.perf["vision_local_ms"] += 1000 * (time.time() - t0)
        return det

    def jaw_th(self, side, T_wc, normal):
        """집게 4개의 방향 [deg] (휠 평면 위, 카메라 그림 기준). normal = 카메라 쪽을 보는 휠 축 (카메라 좌표)"""
        import vision_v14 as VZ
        e1, e2 = VZ.plane_basis(normal)
        JP = np.array([list(UsdGeom.Xformable(self.stage.GetPrimAtPath("/World/Side%s/RobotW/WheelGripper/jaw_%d" % (side, i))).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()) for i in range(4)])
        dc = (JP - JP.mean(0)) @ T_wc[:3, :3]             # 집게 방향 (카메라 좌표)
        return np.degrees(np.arctan2(dc @ e2, dc @ e1)) % 360.0, e1, e2

    def vision_after(self, shot, det, src, remote_res=None):
        """검출 결과(det, 카메라 좌표)로 기록·여유 공간·장착 확인을 하고 로봇 목표를 보정. det 은 Isaac 안 계산 또는 ROS 노드 답"""
        import vision_v14 as VZ
        p, rgb, dep, K, T_wc, gt = shot["p"], shot["rgb"], shot["dep"], shot["K"], shot["T_wc"], shot["gt"]
        c = p["c"]
        res = VZ.compare(det, T_wc, gt)
        try:
            import run_record as RR
            RR.vision_photo(self, p["kind"], c, rgb, K, T_wc, det, gt)
        except Exception as ex:  # noqa: BLE001
            print(TAG, "vision photo skipped:", ex)
        if remote_res is None:                                         # ROS 답은 ros_poll 이 '_ros' 줄로 따로 기록함
            vision_csv_row([round(self.t, 2), self.car_key, c, p["kind"]] + [res.get(k) for k in VISION_HDR[4:]])
            fmt = lambda v: "-" if v is None else ("%.2f" % v if isinstance(v, float) else str(v))  # noqa: E731
            note = "vision %s %s vs TF: centre %s mm off axis, %s mm along, tilt %s deg, nuts mean %s / max %s mm%s" % (
                p["kind"], c, fmt(res.get("center_radial_mm")), fmt(res.get("center_axial_mm")), fmt(res.get("tilt_deg")), fmt(res.get("nut_mean_mm")), fmt(res.get("nut_max_mm")),
                "" if res.get("ok") and res.get("nut_max_mm") is not None else " (%s)" % res.get("why"))
            self.evrows.append([round(self.t, 2), p["side"], "vision", c, note])
            print(TAG, "t=%6.1f %s %s" % (self.t, p["side"], note))
        if p["kind"] == "look_wheel" and det.get("ok"):            # 집게가 들어갈 자리: 타이어 둘레 바깥의 빈 공간을 집게 4개 방향에서 잼
            try:
                if remote_res is not None and remote_res.get("profile") is not None:   # 노드가 이미 잰 값
                    tc = {"ok": True, "profile": remote_res["profile"], "tire_r": remote_res.get("tire_r")}
                elif self.remote_only():                               # v14: Isaac 안에서 재지 않음 (노드가 여유 공간을 못 쟀으면 건너뜀)
                    tc = {"ok": False}
                else:
                    tc = VZ.tire_and_clearance(dep.astype(np.float64), K, det)
                if tc.get("ok"):
                    th, e1, e2 = self.jaw_th(p["side"], T_wc, det["normal"])
                    self.clr_meas[c] = {"prof": np.array(tc["profile"], float), "th": th, "nx": T_wc[:3, :3] @ np.cross(e1, e2), "tire_r": tc["tire_r"]}
                    if self.__dict__.get("run_dir") and not self.remote_only():   # 여유 공간 그림 (v14: Isaac 안에서 다시 재야 해서 생략. PC2 노드 그림 토픽으로 봄) (집게 자리 네모 + 타이어-차체 거리) 을 실행 기록에 저장
                        import cv2
                        im = rgb.copy()
                        tcd = VZ.draw_clearance(im, dep.astype(np.float64), K, det, [float(x) for x in th], float(getattr(self, "jaw_need", VZ.JAW_NEED)))
                        cv2.rectangle(im, (0, im.shape[0] - 40), (im.shape[1], im.shape[0]), (0, 0, 0), -1)
                        cv2.putText(im, tcd.get("text", ""), (10, im.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0) if tcd.get("fits") else (255, 60, 60), 2)
                        cv2.imwrite(os.path.join(self.run_dir, "photos", "vision_clearance_%s_t%04d.jpg" % (c, int(self.t))), cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
            except Exception as ex:  # noqa: BLE001
                print(TAG, "clearance measurement skipped:", ex)
        if p["kind"] == "look_seat":                               # 장착 확인: 구멍 속 스터드 끝 깊이 (비전) vs 물리 값
            if self.remote_only():                                     # v14: 장착 확인도 PC2 노드가 계산한 값 (없으면 안전하게 실패 처리 -> 셀 정지)
                sc = (remote_res or {}).get("seat") or {"ok": False, "why": "PC2 node sent no seat check (update vision_node.py on PC2)"}
            else:
                sc = VZ.seat_check(dep, K, det)
            rel = np.linalg.inv(self.pose("hub", self.views["hub_idx"][c])) @ self.pose("wheel", self.views["wh_idx"][c])
            ax_true = 1000 * float(rel[2, 3])
            if sc.get("ok"):
                good = -6.0 <= sc["proud_mm"] <= 8.0 and sc["spread_mm"] <= 3.0
                note = "%svision seat check %s: stud tips seen in %d holes, wheel face is %.1f mm from the seated position (physics says %.1f), depth spread %.1f mm -> %s" % (
                    "" if good else "FAIL ", c, sc["n"], sc["proud_mm"], ax_true, sc["spread_mm"], "seated" if good else "NOT seated")
            else:
                good, note = False, "FAIL vision seat check %s: %s" % (c, sc.get("why"))
            if not good:
                self.fails.append([round(self.t, 2), c, note])
                note += " -> stopped for the operator (nuts are not tightened on a wheel that is not seated)"
                self.tl.pause()
            self.seat_checks = getattr(self, "seat_checks", []) + [{"t": round(self.t, 2), "c": c, "vision": sc, "physics_axial_mm": ax_true, "ok": good}]
            self.evrows.append([round(self.t, 2), p["side"], "seat_check", c, note])
            print(TAG, "t=%6.1f %s %s" % (self.t, p["side"], note))
        use = {"side": p["side"], "c": c, "w": p.get("w"), "kind": p["kind"], "ok": bool(det.get("ok") and det.get("nuts") is not None)}
        if use["ok"]:
            use.update({"center": VZ.to_world(T_wc, det["center"])[0], "axis": T_wc[:3, :3] @ det["normal"], "nuts": VZ.to_world(T_wc, det["nuts"]), "pcd_r": det.get("pcd_r")})
        self.apply_vision(use, src)

    def ros_listening(self):
        """ROS 비전 노드가 촬영 토픽을 듣고 있고, 그 답으로 보정하기로 돼 있으면 True"""
        if self.remote_only():                                         # v14: 구독자 수가 아니라 PC2 살아 있음 신호로 판단
            return self.pc2_alive()
        if getattr(self, "vision_source", "ros") != "ros":            # ctl.vision_source = "local" 이면 항상 아이작심 안 계산값으로 보정
            return False
        try:
            import ros_bridge_v14 as RB
            return bool(RB.init() and RB.n_listeners() > 0)
        except Exception:  # noqa: BLE001
            return False

    def ros_publish(self, shot, remote):
        """촬영 한 장을 ROS 로 보냄. remote=True 면 노드 답을 기다렸다가 그 값으로 보정 (ros_poll). 보냈으면 True"""
        try:
            import ros_bridge_v14 as RB
            import vision_v14 as VZ
            if not RB.init():
                return False
            p, T_wc = shot["p"], shot["T_wc"]
            c = p["c"]
            extra = {}
            if p["kind"] == "look_wheel":                              # 노드가 집게 자리를 그릴 때 쓰는 값
                if c in self.clr_meas:
                    th = self.clr_meas[c]["th"]
                else:                                                  # 아직 검출 전: 계획한 휠 축으로 방향을 잡음 (그림용)
                    ax = np.array(self.info_nom["corners"][c]["T_wheel"])[:3, 2]
                    n = T_wc[:3, :3].T @ (ax / np.linalg.norm(ax))
                    th = self.jaw_th(p["side"], T_wc, n if n[2] < 0 else -n)[0]
                extra = {"jaw_th": [float(x) for x in th], "jaw_need": float(getattr(self, "jaw_need", VZ.JAW_NEED))}
            self.ros_id = getattr(self, "ros_id", 0) + 1
            camn = "gripper" if p["kind"] in GRIP_LOOKS else "nutrunner"
            if not RB.publish_shot(camn, shot["rgb"], shot["dep"], shot["K"], T_wc, self.t, dict({"id": self.ros_id, "kind": p["kind"], "car": self.car_key, "corner": c, "fit": VZ.FIT}, **extra)):
                return False
            self.ros_wait = getattr(self, "ros_wait", {})
            self.ros_wait[self.ros_id] = {"gt": shot["gt"], "side": p["side"], "c": c, "kind": p["kind"], "t": self.t, "wall": time.time(), "w": p.get("w"),
                                          "shot": shot if remote else None, "applied": not remote}
            self.evrows.append([round(self.t, 2), p["side"], "ros_pub", c, "shot published on /%s/... (%d vision node listening%s)" % (
                camn, RB.n_listeners(), "; computed only on the node" if remote else "")])
            return True
        except Exception as ex:  # noqa: BLE001
            print(TAG, "ROS publish skipped:", ex)
            return False

    def ros_publish_scan(self, sc, rgb, dep, K, T_wc):
        """v14: 차량 스캔 한 장을 PC2 노드로 보냄 (답은 ros_poll -> scan_hit_from_reply). 보냈으면 True"""
        try:
            import ros_bridge_v14 as RB
            import vision_v14 as VZ
            if not RB.init():
                return False
            self.ros_id = getattr(self, "ros_id", 0) + 1
            if not RB.publish_shot("nutrunner", rgb, dep, K, T_wc, self.t, {"id": self.ros_id, "kind": "scan", "car": self.car_key, "corner": "-", "fit": VZ.FIT}):
                return False
            self.ros_wait = getattr(self, "ros_wait", {})
            self.ros_wait[self.ros_id] = {"kind": "scan", "side": sc["side"], "c": "-", "t": self.t, "wall": time.time(), "img": (rgb, K, T_wc), "applied": True,
                                          "frame": ("nutrunner", rgb, dep, K, T_wc)}     # 답이 없으면 다시 보내려고 보관
            self.perf["vision_remote_n"] += 1
            return True
        except Exception as ex:  # noqa: BLE001
            print(TAG, "ROS scan publish skipped:", ex)
            return False

    def det_from_reply(self, r, T_wc):
        """ROS 노드 답(월드 좌표) -> 카메라 좌표 det (Isaac 안 검출 결과와 같은 모양)"""
        if not r.get("ok"):
            return {"ok": False, "why": r.get("why"), "n_blobs": r.get("n_blobs", 0)}
        Tcw = np.linalg.inv(T_wc)
        to_cam = lambda P: np.atleast_2d(np.array(P, float)) @ Tcw[:3, :3].T + Tcw[:3, 3]  # noqa: E731
        det = {"ok": True, "why": r.get("why"), "n_blobs": r.get("n_blobs", 0), "rim_r": r.get("rim_r"), "angle": r.get("angle"),
               "normal": Tcw[:3, :3] @ np.array(r["axis_out"], float), "center": to_cam(r["center"])[0],
               "center_rim": to_cam(r.get("center_rim") or r["center"])[0], "nuts": None if r.get("nuts") is None else to_cam(r["nuts"]), "pcd_r": r.get("pcd_r")}
        return det

    # ------------------------------------------------------------------ 차량 스캔 (휠의 처음 위치를 카메라로)
    NUT_CAM = "/World/Side%s/RobotN/Tool/D455/Camera_OmniVision_OV9782_Color"

    def scan_tick(self):
        sc = self.scan
        if sc.get("closed") or self.t < sc["next"]:
            return
        if self.remote_only() and not self.ros_listening():            # v14: 노드가 없으면 찍지 않고 기다림 (vision_waiting 이 시계를 멈춤)
            return
        sc["next"] = self.t + 0.30
        try:
            import vision_capture as VC
            import vision_v14 as VZ
            got = VC.grab(self.NUT_CAM % sc["side"], (640, 400))
            if got is None:
                return
            rgb, dep, K, T_wc = got
            dep = self.noisy(dep, "%s_scan_%d" % (self.car_key, sc["n"]))
            sc["n"] += 1
            if self.remote_only():                                      # v14: 검출은 PC2 노드가 함
                self.ros_publish_scan(sc, rgb, dep, K, T_wc)
                return
            det = VZ.detect_wheel(rgb, dep.astype(np.float64), K)
            if not det.get("ok") or det.get("nuts") is None or det.get("rim_inlier", 0) < 0.4 or det.get("pcd_res", 1) > 0.003:
                return
            u, v = VZ.project(det["center"], K)[0]
            if not (0.2 * K[0, 2] < u < 1.8 * K[0, 2]):               # 화면 가장자리에 걸린 휠은 버림
                return
            tc = VZ.tire_and_clearance(dep.astype(np.float64), K, det)
            sc["hits"].append({"t": self.t, "center": VZ.to_world(T_wc, det["center"])[0], "axis": T_wc[:3, :3] @ det["normal"], "rim_inch": VZ.rim_inch(det["rim_r"]),
                               "off": abs(u - K[0, 2]), "tire_r": tc.get("tire_r"), "clearance": tc.get("clearance"), "img": (rgb, K, T_wc, det)})
        except Exception as ex:  # noqa: BLE001
            print(TAG, "scan frame skipped:", ex)

    def scan_finish(self, side):
        sc, self.scan = self.scan, None
        self._cam_close = getattr(self, "_cam_close", []) + [(self.NUT_CAM % side, (640, 400))]   # 스캔용 렌더 제품은 이번 스텝 끝에 닫음 (열어 두면 계속 렌더링됨)
        hits = sorted(sc["hits"], key=lambda h: h["center"][1])
        groups = []
        for h in hits:                                              # 같은 휠(레일 방향 0.3 m 안)끼리 묶음
            if groups and abs(groups[-1][-1]["center"][1] - h["center"][1]) < 0.3:
                groups[-1].append(h)
            else:
                groups.append([h])
        best = [min(g, key=lambda h: h["off"]) for g in groups]      # 묶음마다 가장 정면에서 본 것
        sd = self.sides[side]
        corners = list(sd["corners"])                               # 계획 순서 (앞, 뒤)
        nomc = {c: self.face_center(self.info_nom, c) for c in L.corners(side)}
        # 가장 가까운 명목 휠에 짝지음
        pairs = {}
        for h in best:
            c = min(nomc, key=lambda c_: abs(nomc[c_][1] - h["center"][1]))
            if c not in pairs and np.linalg.norm(nomc[c] - h["center"]) < 0.25:
                pairs[c] = h
        if not pairs:
            self.fails.append([round(self.t, 2), "-", "car scan found no wheel (%d frames)" % sc["n"]])
            return "FAIL car scan: no wheel found in %d frames -> robots start from the planned positions" % sc["n"]
        A = np.array([nomc[c] for c in pairs])
        B = np.array([pairs[c]["center"] for c in pairs])
        G = np.eye(4)
        if len(pairs) >= 2:                                         # 두 휠: 이동 + 방향(yaw)
            va, vb = A[1] - A[0], B[1] - B[0]
            yaw = math.atan2(vb[0], vb[1]) - math.atan2(va[0], va[1])
            G[:3, :3] = [[math.cos(-yaw), -math.sin(-yaw), 0], [math.sin(-yaw), math.cos(-yaw), 0], [0, 0, 1]]
            G[:3, 3] = B.mean(0) - G[:3, :3] @ A.mean(0)
        else:
            G[:3, 3] = B[0] - A[0]
        self.scan_G = G
        # 입력한 차종과 맞는지: 축간거리, 림 크기
        chk = ""
        if len(pairs) >= 2:
            wb, wb0 = abs(B[1][1] - B[0][1]), abs(A[1][1] - A[0][1])
            rim = float(np.mean([h["rim_inch"] for h in pairs.values()]))
            rim0 = float(str(self.info_nom["corners"][corners[0]]["tire"]).upper().split("R")[-1][:2])
            okm = abs(wb - wb0) < 0.020 and abs(rim - rim0) < 0.6
            chk = "; wheelbase %.3f m (entered model %.3f), rim %.1f in (model %.0f) -> %s" % (wb, wb0, rim, rim0, "matches the entered model" if okm else "DOES NOT MATCH the entered model")
            if not okm:
                self.fails.append([round(self.t, 2), "-", "scan does not match the entered car model (wheelbase %.3f vs %.3f m, rim %.1f vs %.0f in)" % (wb, wb0, rim, rim0)])
        ti = self.true_info()
        errs = {c: 1000 * float(np.linalg.norm(pairs[c]["center"] - self.face_center(ti, c))) for c in pairs}
        clr = {c: (None if not pairs[c]["clearance"] else round(1000 * min(pairs[c]["clearance"].values()))) for c in pairs}
        # 스캔 값으로 두 로봇의 휠 근처 목표를 미리 옮김 (가까이 가서 찍는 촬영이 정밀하게 다시 맞춤)
        try:
            c0 = corners[0]
            ax0 = np.array(self.info_nom["corners"][c0]["T_wheel"])[:3, 2]
            ev = sd["events"]
            nxt = lambda kd: next((e["t"] for e in ev if e["kind"] == kd and e["t"] > self.t), None)  # noqa: E731
            self._corr_pivot = nomc[c0]
            self.build_corr("N", side, G, [(self.t, self.t_end, 0.01, 3.0)], (nomc[c0], ax0 / np.linalg.norm(ax0)))
            t_lw, t_so = nxt("look_wheel"), nxt("studs_off")
            if t_lw and t_so:
                self.build_corr("W", side, G, [(t_lw - 8.0, t_so + 4.5, 3.0, 3.0)], None)
            import run_record as RR
            import vision_v14 as VZ
            for c, h in pairs.items():
                rgb, K, T_wc, det = h["img"]
                RR.vision_photo(self, "scan", c, rgb, K, T_wc, det, {"studs": np.array(self.true_info()["corners"][c]["studs"])})
        except Exception as ex:  # noqa: BLE001
            print(TAG, "scan apply:", ex)
        self.scan_result = {"frames": sc["n"], "frames_with_wheel": len(hits), "wheels": {c: {"est": pairs[c]["center"].tolist(), "err_mm": errs[c], "rim_inch": pairs[c]["rim_inch"], "min_clearance_mm": clr[c]} for c in pairs}}
        return "car scan: %d frames, wheel seen in %d; %s; car is %.1f mm from the planned position%s; jaw clearance min %s mm" % (
            sc["n"], len(hits), ", ".join("%s found %.1f mm from truth" % (c, errs[c]) for c in pairs), 1000 * float(np.linalg.norm(B[0] - A[0])), chk, clr)

    def true_info(self):
        """정답 좌표: self.info(놓은 자리)를 물리에서 읽은 허브 자세로 고쳐 돌려줌"""
        info = dict(self.info)
        info["corners"] = {}
        for c, cc in self.info["corners"].items():
            cc2 = dict(cc)
            try:
                Th = self.pose("hub", self.views["hub_idx"][c])
                D = Th @ np.linalg.inv(np.array(cc["T_hub"], float))
                cc2["T_hub"] = Th
                cc2["studs"] = np.array(cc["studs"], float) @ D[:3, :3].T + D[:3, 3]
                Tw = self.pose("wheel", self.views["wh_idx"][c])        # 휠은 허브에서 떨어져 있을 수 있으므로 따로 읽음 (탈착기·밸런서 위)
                Dw = Tw @ np.linalg.inv(np.array(cc["T_wheel"], float))
                cc2["T_wheel"] = Tw
                cc2["pockets"] = np.array(cc["studs"], float) @ Dw[:3, :3].T + Dw[:3, 3]
            except Exception:  # noqa: BLE001
                pass
            info["corners"][c] = cc2
        return info

    def face_center(self, info, c):
        cc = info["corners"][c]
        ax = np.array(cc["T_wheel"])[:3, 2]
        ax = ax / np.linalg.norm(ax)
        return np.array(cc["T_wheel"])[:3, 3] + ax * (info["pad1"][c] - 0.012 + 0.050)

    # ------------------------------------------------------------------ 재생용 기록 (시연 씬에서 물리 없이 그대로 다시 보여 주기 위함)
    def rec_tick(self):
        """움직이는 것들(강체 전부 + 펜스·밸런서·타이어 표시)의 월드 자세와 보임 여부를 rec_dt(기본 0.1 s)마다 기록. 재생(demo_v14)은 사이를 보간함"""
        if not getattr(self, "record", True) or float(getattr(self, "rec_dt", 0.1)) <= 0:
            return
        r = self.__dict__.get("rec")
        if r is None:
            ps = [p for p in Usd.PrimRange(self.stage.GetPrimAtPath("/World")) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
            ex = [q["path"] for q in self.fence["panels"]] + list(self.fence["beams"])
            ex += ["/World/Side%s/Balancer/%s" % (s, n) for s in self.sides for n in ("spindle", "carrier")]
            tp = self.stage.GetPrimAtPath("/World/Car/Tires")
            ex += [str(c.GetPath()) for c in tp.GetChildren()] if tp else []
            seen = {str(p.GetPath()) for p in ps}
            ps += [self.stage.GetPrimAtPath(e) for e in ex if e not in seen and self.stage.GetPrimAtPath(e)]
            r = self.rec = {"prims": ps, "paths": [str(p.GetPath()) for p in ps], "t": [], "M": [], "vis": [], "next": 0.0}
        if self.t + 1e-6 < r["next"] or self.t < 0.3:              # 처음 0.3 초는 물리가 자세를 USD 에 쓰기 전이라 기록하지 않음
            return
        if any(not p.IsValid() for p in r["prims"]):               # (12/04) 차를 다시 불러오면(정지·예열) 예전 프림이 무효가 됨 -> 이름으로 다시 찾음
            if not r["t"]:
                self.rec = None
                return self.rec_tick()
            r["prims"] = [self.stage.GetPrimAtPath(pth) for pth in r["paths"]]
        r["next"] = self.t + float(self.rec_dt)
        xc = UsdGeom.XformCache()
        eye = np.eye(4)
        r["t"].append(self.t)
        r["M"].append(np.array([np.array(xc.GetLocalToWorldTransform(p)) if p.IsValid() else eye for p in r["prims"]], np.float32))
        r["vis"].append(np.array([p.IsValid() and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible for p in r["prims"]], bool))

    def rec_save(self):
        r, d = self.__dict__.get("rec"), self.__dict__.get("run_dir")
        if not r or not d or len(r["t"]) < 10:
            return
        M, vis = np.array(r["M"]), np.array(r["vis"])
        keep = [i for i, p in enumerate(r["paths"]) if p.startswith("/World/Car/") or float(np.abs(M[:, i] - M[0, i]).max()) > 2e-5 or vis[:, i].min() != vis[:, i].max()]
        np.savez_compressed(os.path.join(d, "replay.npz"), paths=np.array([r["paths"][i] for i in keep]), t=np.array(r["t"], np.float32), M=M[:, keep], vis=vis[:, keep],
                            car=self.car_key, car_G=np.array(self.car_G, float), T_car_nom=np.array(self.info_nom["T_car"], float), events=json.dumps(self.evrows, default=float), wheels=self.n_wheels)
        print(TAG, "replay saved: %d moving parts x %d samples -> %s/replay.npz" % (len(keep), len(r["t"]), d))
        self.rec = None

    STREAM_CAMS = {"gripper": "/World/Side%s/RobotW/WheelGripper/base/D455/Camera_OmniVision_OV9782_Color",
                   "nutrunner": "/World/Side%s/RobotN/Tool/D455/Camera_OmniVision_OV9782_Color"}

    def stream_windows(self):
        """"events" 모드에서 송출할 구간 [(t0, t1, 카메라)]: 촬영 이벤트 앞뒤 + 차량 스캔 동안"""
        if self._s_win is None:
            sd = L.ACTIVE_SIDES[0]
            ev = self.sides[sd]["events"] if sd in self.sides else []
            pre, post = float(self.stream_pre), float(self.stream_post)
            win, t_scan = [], None
            for e in ev:
                k = e["kind"]
                if k in GRIP_LOOKS:
                    win.append((e["t"] - pre, e["t"] + post, "gripper"))
                elif k in NUT_LOOKS:
                    win.append((e["t"] - pre, e["t"] + post, "nutrunner"))
                elif k == "scan_start":
                    t_scan = e["t"]
                elif k == "scan_end" and t_scan is not None:
                    win.append((t_scan - pre, e["t"] + post, "nutrunner"))
                    t_scan = None
            self._s_win = win
        return self._s_win

    def stream_close_all(self):
        """송출용 렌더 제품을 전부 닫음 (열어 두면 보내지 않는 동안에도 매 프레임 렌더링됨)"""
        opened = self.__dict__.get("_s_open") or {}
        if opened:
            try:
                import vision_capture as VC
                for path, res in opened.values():
                    VC.close_cam(path, res)
            except Exception as ex:  # noqa: BLE001
                print(TAG, "stream close:", ex)
        self._s_open = {}

    def stream_tick(self):
        """손목 D455 컬러+깊이를 ROS 2 로 내보냄 (rqt 실시간 보기용, 로봇 보정에는 안 씀).
        stream = "events": 촬영 앞뒤 몇 초만, 그 카메라 1대만 | "always": 2대 계속 | False: 끔.  해상도 stream_res, 주기 stream_hz"""
        mode = getattr(self, "stream", "events")
        if not mode or self.done:                                   # 끔 / 계획이 끝남 -> 렌더 제품을 닫음
            if self._s_open:
                self.stream_close_all()
            return
        if self.t < self._s_next:
            return
        self._s_next = self.t + 1.0 / max(0.5, float(self.stream_hz))
        try:
            import ros_bridge_v14 as RB
            import vision_capture as VC
            if not RB.init():
                self.stream = False
                return
            sd = L.ACTIVE_SIDES[0]
            if mode == "always":
                want = set(self.STREAM_CAMS)
            else:
                want = {cam for t0, t1, cam in self.stream_windows() if t0 <= self.t <= t1}
            res = tuple(int(v) for v in self.stream_res)
            for camn in [k for k in self._s_open if k not in want]:     # 구간이 끝난 카메라는 렌더 제품을 닫음
                VC.close_cam(*self._s_open.pop(camn))
            for camn in sorted(want):
                path = self.STREAM_CAMS[camn] % sd
                self._s_open[camn] = (path, res)
                got = VC.grab_rgbd(path, res)                           # 처음 연 직후 몇 프레임은 None
                if got is not None:
                    RB.publish_stream(camn, got[0], self.t, got[1])
                    self.perf["stream_frames"] += 1
        except Exception as ex:  # noqa: BLE001
            print(TAG, "camera stream off:", ex)
            self.stream = False
            self.stream_close_all()

    def ros_poll(self):
        """비전 노드가 돌려준 결과를 TF 와 비교해 기록 (ROS 2 가 없으면 아무 일도 안 함)"""
        if not getattr(self, "ros_wait", None):
            return
        try:
            import ros_bridge_v14 as RB
            import vision_v14 as VZ
            for r in RB.poll():
                w = self.ros_wait.pop(r.get("id"), None)
                if w is None:
                    continue
                if w.get("kind") == "scan":                               # v14: 차량 스캔 한 장의 답 -> 스캔 후보
                    self.scan_hit_from_reply(r, w)
                    continue
                if not w.get("applied") and w.get("shot") is not None:    # 노드만 계산한 촬영: 노드 답으로 기록·보정
                    w["applied"] = True
                    try:
                        self.vision_after(w["shot"], self.det_from_reply(r, w["shot"]["T_wc"]), "ROS", remote_res=r)
                    except Exception as ex:  # noqa: BLE001
                        import traceback
                        traceback.print_exc()
                        print(TAG, "vision (ROS reply) error (ignored):", ex)
                det = {"ok": r.get("ok"), "why": r.get("why"), "n_blobs": r.get("n_blobs", 0)}
                if r.get("ok"):
                    det.update({"normal": np.array(r["axis_out"]), "center": np.array(r["center"]), "rim_r": r["rim_r"], "nuts": None if r.get("nuts") is None else np.array(r["nuts"])})
                res = VZ.compare(det, np.eye(4), w["gt"])
                fmt = lambda v: "-" if v is None else ("%.2f" % v if isinstance(v, float) else str(v))  # noqa: E731
                note = "ROS vision %s %s vs TF: centre %s mm off axis, %s mm along, tilt %s deg, nuts max %s mm; reply %.2f s after shot, node took %s ms, node fit %s" % (
                    w["kind"], w["c"], fmt(res.get("center_radial_mm")), fmt(res.get("center_axial_mm")), fmt(res.get("tilt_deg")), fmt(res.get("nut_max_mm")), self.t - w["t"], r.get("ms"),
                    r.get("fit", "ransac (old node: 'fit' ignored)"))
                self.evrows.append([round(self.t, 2), w["side"], "ros_vision", w["c"], note])
                print(TAG, "t=%6.1f %s %s" % (self.t, w["side"], note))
                vision_csv_row([round(self.t, 2), self.car_key, w["c"], w["kind"] + "_ros"] + [res.get(k) for k in VISION_HDR[4:]])
            if self.remote_only():                                     # v14: 아이작심 안 대체 계산 없음, 버리지도 않음. 답이 올 때까지 기다림 (vision_waiting 이 시계를 멈춤)
                for k, w in list(self.ros_wait.items()):
                    if time.time() - w.get("wall", 0.0) <= 10.0:
                        continue
                    if w.get("kind") == "scan" or (not w.get("applied") and w.get("shot") is not None):
                        if self.pc2_alive():                           # 10 초 넘게 답이 없으면 같은 id 로 다시 보냄 (PC2 가 없으면 살아날 때까지 그대로 둠)
                            self.resend(k, w)
                    else:
                        self.ros_wait.pop(k)                           # 비교 기록용(보정에 안 쓰는) 촬영만 정리
                return
            for k in [k for k, w in self.ros_wait.items() if w.get("kind") == "scan" and time.time() - w.get("wall", 0.0) > 10.0]:
                self.ros_wait.pop(k)                                   # (v10 방식) 스캔 한 장의 답이 10 초 안에 없으면 그 장만 버림
            for w in list(self.ros_wait.values()):                     # 2.5 초 안에 답이 없으면 그때 아이작심 안에서 계산해서 보정
                if not w.get("applied") and self.t - w["t"] > 2.5:
                    w["applied"] = True
                    if w.get("shot") is not None:
                        self.perf["vision_fallback_n"] += 1
                        self.vision_after(w["shot"], self.detect_local(w["shot"]), "in-process (no ROS reply in 2.5 s)")
            for k in [k for k, w in self.ros_wait.items() if self.t - w["t"] > 10.0]:
                w = self.ros_wait.pop(k)
                self.evrows.append([round(self.t, 2), w["side"], "ros_vision", w["c"], "no reply from vision node within 10 s (is vision_node.py running?)"])
        except Exception as ex:  # noqa: BLE001
            print(TAG, "ros_poll error (ignored):", ex)
            if not self.remote_only():                                 # v14: 기다리는 목록을 지우면 대기가 저절로 풀리므로 그대로 둠
                self.ros_wait = {}

    # ------------------------------------------------------------------ 비전 -> 역기구학 보정
    # 계획(명목 위치 기준)은 그대로 두고, 카메라가 잰 휠·너트 자세와 명목 자세의 차이 D 만큼 손끝 목표를 옮겨 관절각을 다시 풂.
    def kin(self, k):
        if not hasattr(self, "_kin"):
            import plan_v14 as P
            self._kin = {"W": P.load_wheel_arm(), "N": P.load_nut_arm()}
        return self._kin[k]

    def corr_dq(self, k, side, t, rail=False):
        """보정값: 관절 6개 [deg] (rail=True 면 레일 [m])"""
        for ts, dq, dr in self.corr.get((k, side), ()):
            if ts[0] <= t <= ts[-1]:
                u = (t - ts[0]) / (ts[1] - ts[0])
                i = min(int(u), len(ts) - 2)
                f = u - i
                a = dr if rail else dq
                return a[i] * (1 - f) + a[i + 1] * f
        return 0.0

    def apply_vision(self, use, src):
        side, c, kind = use["side"], use["c"], use["kind"]
        if not getattr(self, "vision_control", True) or kind == "look_seat":
            return
        if not use.get("ok"):
            self.fails.append([round(self.t, 2), c, "vision failed (%s): robot continues on the planned position" % kind])
            self.evrows.append([round(self.t, 2), side, "vision_ik", c, "FAIL vision gave no wheel pose (%s) -> no correction" % kind])
            return
        if kind in NUT_LOOKS and use.get("pcd_r"):                  # v14: 카메라가 잰 PCD -> 가장 가까운 표준 규격 -> 헤드 벌림 값
            pr = float(use["pcd_r"])
            if 0.5 * L.HEAD["pcd_min"] - 0.004 <= pr <= 0.5 * L.HEAD["pcd_max"] + 0.004:
                self.head_goal[side] = L.pcd_snap(pr)
                pn = "head PCD from camera: measured %.1f mm -> standard PCD %.1f mm (spindle radius %.2f mm)" % (2000 * pr, 2000 * self.head_goal[side], 1000 * self.head_goal[side])
            else:
                pn = "FAIL head PCD from camera: measured %.1f mm is outside the head range %.0f-%.0f mm -> planned value kept" % (2000 * pr, 1000 * L.HEAD["pcd_min"], 1000 * L.HEAD["pcd_max"])
                self.fails.append([round(self.t, 2), c, pn])
            self.evrows.append([round(self.t, 2), side, "head_pcd", c, pn])
            print(TAG, "t=%6.1f %s %s" % (self.t, side, pn))
        nom = self.info_nom["corners"][c]
        ax0 = np.array(nom["T_wheel"])[:3, 2]
        ax0 = ax0 / np.linalg.norm(ax0)
        face0 = np.array(nom["T_wheel"])[:3, 3] + ax0 * (self.info_nom["pad1"][c] - 0.012 + 0.050)
        zone0 = face0
        if kind == "look_hub":                                      # 기준 = 명목 스터드 끝 평면
            face0 = np.array(nom["T_hub"])[:3, 3] + ax0 * (self.info_nom["pad1"][c] - 0.012 + 0.027)
        S0 = np.array(nom["studs"], float)
        S0 = S0 - np.outer((S0 - face0) @ ax0, ax0)                 # 명목 너트(스터드 끝) 자리 (기준 평면 위)
        ev = [e for e in self.sides[side]["events"] if e.get("w") == use.get("w")]
        nxt = lambda kd, t0: next((e["t"] for e in ev if e["kind"] == kd and e["t"] > t0), None)  # noqa: E731
        t_gs = None
        if kind in ("look_changer", "look_bal", "look_in"):
            # 기준 = 계획이 가정한 휠 자리: (곧 잡을 때의 계획 그리퍼 자세) x (차에서 처음 잡았을 때의 그리퍼-휠 상대 자세)
            t_g0, t_gs = nxt("grip", 0.0), nxt("grip", self.t)
            M = self.grip_nom(side, t_gs) @ np.linalg.inv(self.grip_nom(side, t_g0))
            ax0, face0, S0 = M[:3, :3] @ ax0, M[:3, :3] @ face0 + M[:3, 3], S0 @ M[:3, :3].T + M[:3, 3]
        ax1 = np.array(use["axis"], float)
        ax1 = ax1 / np.linalg.norm(ax1) * (1.0 if ax1 @ ax0 > 0 else -1.0)
        c1, N1 = np.array(use["center"], float), np.array(use["nuts"], float)
        # 축만 맞추는 최소 회전 (휠 로봇용: 축 둘레 회전은 필요 없음)
        v = np.cross(ax0, ax1)
        s, co = np.linalg.norm(v), float(ax0 @ ax1)
        Rm = np.eye(3) if s < 1e-9 else ck_rot(v / s, math.atan2(s, co))
        Da = np.eye(4)
        Da[:3, :3], Da[:3, 3] = Rm, c1 - Rm @ face0
        # 너트 5개까지 맞추는 강체 변환 (너트 로봇용: 허브가 돌아가 있어도 됨). 72도 대칭이라 짝은 순환 이동 5가지 중 가장 가까운 것
        up = (np.array([0, 0, 1.0]) if abs(ax0[2]) < 0.9 else np.array([1.0, 0, 0]))
        up = up - (up @ ax0) * ax0
        up /= np.linalg.norm(up)
        rt = np.cross(ax0, up)
        ang = lambda P, o, a: np.arctan2((P - o) @ (up - (up @ a) * a), (P - o) @ (rt - (rt @ a) * a))  # noqa: E731
        i0, i1 = np.argsort(ang(S0, face0, ax0)), np.argsort(ang(N1, c1, ax1))
        best = None
        for sh in range(5):
            P1 = N1[np.roll(i1, sh)]
            e = float(((P1 - (S0[i0] @ Rm.T + Da[:3, 3])) ** 2).sum())
            if best is None or e < best[0]:
                best = (e, P1)
        A, B = np.vstack([S0[i0], face0]), np.vstack([best[1], c1])
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        Rk = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
        Df = np.eye(4)
        Df[:3, :3], Df[:3, 3] = Rk, cb - Rk @ ca
        shift = 1000 * float(np.linalg.norm(c1 - face0))
        tilt = math.degrees(math.atan2(s, co))
        phi = float(rotvec_np(Rk @ Rm.T) @ ax1)                     # 축 둘레 회전각 [rad] (명목 대비, 72도 대칭 안에서)
        spin = math.degrees(phi)
        t = self.t
        t_on = nxt("studs_on", t)
        t_un = nxt("ungrip", t_on) if t_on else None
        self._corr_pivot = face0
        if kind == "look_wheel":
            self.wheel_phi[c] = phi                                  # 잡을 때 휠 구멍의 각도 (재장착 때 스터드 각도와의 차이만큼 손목을 돌림)
            # 여유 공간 판단: 집게 하나가 타이어 바깥으로 차지하는 두께(74 mm) + 5 mm 가 4방향 모두 비어 있어야 함.
            # 모자라면 그리퍼를 축 둘레로 5도씩 돌려 본 자리 중 가장 덜 돌린 곳을 고르고, 그래도 없으면 멈춤
            cm, roll_img = self.clr_meas.get(c), 0
            if cm is not None:
                need = float(getattr(self, "jaw_need", 0.079))                 # = vision_v14.JAW_NEED
                mn = lambda d: min(float(cm["prof"][(int((a + d) // 5) + k) % 72]) for a in cm["th"] for k in (-2, -1, 0, 1, 2))  # noqa: E731
                ok_d = [d for d in sorted(range(-40, 45, 5), key=abs) if mn(d) >= need]
                c0 = mn(0)
                if ok_d:
                    roll_img = ok_d[0]
                    cn = "clearance check %s: jaws need %.0f mm outside the tire (r %.0f mm); free space at the 4 jaw directions is %.0f mm min -> %s" % (
                        c, 1000 * need, 1000 * cm["tire_r"], 1000 * c0, "OK as planned" if roll_img == 0 else "NOT enough; gripper turned %+d deg about the wheel axis, there %.0f mm min" % (roll_img, 1000 * mn(roll_img)))
                else:
                    cn = "FAIL clearance check %s: jaws need %.0f mm but best is %.0f mm at any angle within +-40 deg -> stopped for the operator" % (c, 1000 * need, 1000 * max(mn(d) for d in range(-40, 45, 5)))
                    self.fails.append([round(self.t, 2), c, cn])
                    self.tl.pause()
                self.clr_log = getattr(self, "clr_log", []) + [{"t": round(self.t, 2), "c": c, "need_mm": 1000 * need, "tire_r_mm": 1000 * cm["tire_r"], "min_mm_planned": 1000 * c0, "roll_deg": roll_img,
                                                                 "min_mm_by_roll": {str(d): round(1000 * mn(d), 1) for d in range(-40, 45, 5)}}]
                self.evrows.append([round(self.t, 2), side, "clearance", c, cn])
                print(TAG, "t=%6.1f %s %s" % (self.t, side, cn))
            self.grip_roll[c] = math.radians(roll_img) * (1.0 if cm is None or float(cm["nx"] @ ax1) > 0 else -1.0)
            if self.grip_roll[c]:
                Rr = np.eye(4)
                Rr[:3, :3] = ck_rot(ax1, self.grip_roll[c])
                Rr[:3, 3] = c1 - Rr[:3, :3] @ c1
                Da = Rr @ Da
            t_so = nxt("studs_off", t)
            wins = [(t, t_so + 4.5, 1.2, 3.0)] if t_so else []
            if t_on and t_un and nxt("look_hub", t) is None:        # 스터드를 따로 재지 않는 계획이면 재장착도 이 값으로
                wins.append((t_on - 7.0, t_un + 10.0, 3.0, 2.5))
            n_ok, n_all = self.build_corr("W", side, Da, wins, None)
        elif kind == "look_changer":                                # 탈착기 위 휠: 놓인 자리·기울기만큼 고쳐 잡음 (구멍 각도는 밸런서에서 다시 잼)
            n_ok, n_all = self.build_corr("W", side, Da, [(t, t_gs + 6.0, 0.6, 3.0)], None)
        elif kind in ("look_bal", "look_in"):                       # v14: look_in 도 같은 방식 / 밸런서의 휠: 자리 + 구멍 각도. 잡은 뒤 계획 방향 그대로 차에 가면 구멍이 스터드 각도에 오도록 손목을 돌려 잡음
            beta = self.hub_meas.get(c, self.wheel_phi.get(c, 0.0))
            gam = (math.degrees(phi - beta + self.grip_roll.get(c, 0.0)) + 36.0) % 72.0 - 36.0     # 차 앞에서 그리퍼를 돌려 들어가는 경우 그만큼 더함
            Rs = np.eye(4)
            Rs[:3, :3] = ck_rot(ax1, math.radians(gam))
            Rs[:3, 3] = c1 - Rs[:3, :3] @ c1
            n_ok, n_all = self.build_corr("W", side, Rs @ Da, [(t, t_gs + 8.0, 0.6, 3.0)], None)
            spin = gam
        elif kind == "look_hub":                                    # 재장착(휠 로봇: 구멍 각도까지)과 체결(너트 로봇)을 방금 잰 스터드에 맞춤
            dphi = (math.degrees(phi - self.wheel_phi.get(c, phi)) + 36.0) % 72.0 - 36.0     # 휠을 뺀 뒤 허브가 더 돌아간 만큼만 휠을 돌려 끼움
            self.hub_meas[c] = phi
            if self.grip_roll.get(c):                               # 뺄 때 고른 집게 각도 그대로 다시 들어감
                Rr = np.eye(4)
                Rr[:3, :3] = ck_rot(ax1, self.grip_roll[c])
                Rr[:3, 3] = c1 - Rr[:3, :3] @ c1
                Da = Rr @ Da
            self.bal_extra[c] = dphi                               # 이 각도는 밸런서가 돌려 맞춤 (그리퍼는 계획한 방향 그대로 들어감)
            n_ok, n_all = self.build_corr("W", side, Da, [(t_on - 7.0, t_un + 10.0, 3.0, 2.5)] if (t_on and t_un) else [], None)
            n2 = self.build_corr("N", side, Df, [(t, self.t_end, 0.01, 3.0)], (zone0, ax0))
            n_ok, n_all = n_ok + n2[0], n_all + n2[1]
        else:
            n_ok, n_all = self.build_corr("N", side, Df, [(t, self.t_end, 0.01, 3.0)], (zone0, ax0))
        note = "vision -> IK (%s, %s): wheel %s is %.1f mm from the planned position, axis tilted %.2f deg, hub turned %.1f deg; %s robot targets re-solved at %d of %d points" % (
            kind, src, c, shift, tilt, spin, {"look_wheel": "wheel", "look_nuts": "nut", "look_tighten": "nut", "look_hub": "wheel+nut"}.get(kind, "wheel"), n_ok, n_all)
        self.evrows.append([round(self.t, 2), side, "vision_ik", c, note])
        print(TAG, "t=%6.1f %s %s" % (self.t, side, note))

    def grip_nom(self, side, t):
        """계획(보정 없음)에서 시각 t 의 그리퍼 자세 (월드)"""
        sd, arm = self.sides[side], self.kin("W")
        Tb = np.array(sd["T_side"], float).copy()
        Tb[:3, 3] += Tb[:3, :3] @ np.array([0.0, float(self.sample(sd["rail_w"], t)) + float(sd["meta"]["park_r"]), 0.0])
        return Tb @ arm.fk(np.array(self.sample(sd["q_w"], t), float))

    def build_corr(self, k, side, D, windows, zone):
        """windows: (t0, t1, 들어오는 시간, 나가는 시간). zone=(면 중심, 축): 너트 로봇 (v14: 너트 보관판이 없어 구간 전체를 보정. 헤드의 축 둘레 각도까지 맞춤)"""
        if not getattr(self, "vision_control", True):              # TF 만으로 움직이는 방식: 비전 보정을 하나도 넣지 않음 (계획 = TF 좌표 그대로)
            return 0, 0
        sd, arm = self.sides[side], self.kin(k)
        Ts = np.array(sd["T_side"], float)
        qk, rk = ("q_w", "rail_w") if k == "W" else ("q_n", "rail_n")
        sm = lambda x: x * x * (3 - 2 * x)  # noqa: E731
        # 레일 방향(y) 이동은 레일로 흡수: 로봇(과 로봇에 붙은 너트 보관판)이 휠을 따라 옮겨 서므로 휠과 로봇의 상대 위치가 계획과 같아짐.
        # 남는 차이 E (좌우·높이·기울기·회전)만 팔 관절로 보정
        pv0 = zone[0] if zone is not None else self._corr_pivot
        e_y = Ts[:3, 1]
        dy = float(e_y @ (D[:3, :3] @ pv0 + D[:3, 3] - pv0))
        D = D.copy()
        D[:3, 3] -= dy * e_y
        rv = rotvec_np(D[:3, :3])
        n_ok = n_all = 0
        segs = list(self.corr.get((k, side), []))
        for t0, t1, tin, tout in windows:
            ts = np.arange(t0, t1 + 0.05, 0.1)
            w = np.array([sm(min(max((t - t0) / tin, 0.0), 1.0)) * sm(min(max((t1 - t) / tout, 0.0), 1.0)) for t in ts])
            if k == "N":                                             # (12/02) 보관판에서 일하는 구간은 보정을 뺌 (판은 로봇에 붙어 있어 휠 위치와 무관). 앞뒤 1 초에 걸쳐 넘어감
                pl, t_on = [], None
                for e_ in sd["events"]:
                    if e_["kind"] == "plate_on":
                        t_on = e_["t"]
                    elif e_["kind"] == "plate_off" and t_on is not None:
                        pl.append((t_on, e_["t"]))
                        t_on = None
                if pl:
                    w = w * np.array([min(0.0 if a_ <= t <= b_ else sm(min(max(a_ - t, t - b_) / 1.0, 1.0)) for a_, b_ in pl) for t in ts])
            dr = dy * w                                              # 레일 보정 [m] (구간 가중치만, 보관판 근처에서도 그대로)
            Q = np.array([np.array(self.sample(sd[qk], t), float) for t in ts])
            RL = np.array([float(self.sample(sd[rk], t)) for t in ts]) + float(sd["meta"]["park_r" if k == "W" else "park_n"])   # 계획의 레일 값은 대기 위치 기준 -> 로봇 좌표 y
            dq, prev = np.zeros((len(ts), 6)), np.zeros(6)
            for i in range(len(ts)):
                if w[i] < 1e-4:
                    prev = np.zeros(6)
                    continue
                n_all += 1
                Dw = np.eye(4)
                Dw[:3, :3] = ck_rot(rv / np.linalg.norm(rv), np.linalg.norm(rv) * w[i]) if np.linalg.norm(rv) > 1e-9 else np.eye(3)
                # 회전을 w 만큼만 하되 명목 휠 중심이 (1-w)·명목 + w·측정 자리에 오게
                pv = zone[0] if zone is not None else self._corr_pivot
                Dw[:3, 3] = pv + w[i] * (D[:3, :3] @ pv + D[:3, 3] - pv) - Dw[:3, :3] @ pv
                Tb = Ts.copy()
                Tb[:3, 3] += Ts[:3, :3] @ np.array([0.0, RL[i], 0.0])
                M = np.linalg.inv(Tb) @ Dw @ Tb
                if k == "W":
                    q2, ok = arm.ik(M @ arm.fk(Q[i]), Q[i] + prev, iters=60)
                else:
                    p, d = arm.tip(np.radians(Q[i]))
                    q2, ok = arm.ik(M[:3, :3] @ p + M[:3, 3], M[:3, :3] @ d, np.radians(Q[i] + prev), iters=60, up=M[:3, :3] @ arm.spoke0(np.radians(Q[i])))   # v14: 축 둘레 각도까지 (허브가 돌아가 있으면 헤드도 같이 돎)
                    q2 = np.degrees(q2)
                if ok and np.max(np.abs(q2 - Q[i])) < 60.0:
                    # (12/04) 보정 변화량 제한: 팔이 펴지는 자세(특이점) 근처에서 IK 답이 다른 자세로 튀면 목표가 한 프레임에 수 도씩 뒤집혀
                    #          팔이 덜컹거림 (너트 로봇 팔 접기). 0.1 s 마다 최대 CORR_SLEW_DEG 만 따라감
                    step = (q2 - Q[i]) - prev
                    if np.max(np.abs(step)) > CORR_SLEW_DEG:
                        step = step * (CORR_SLEW_DEG / np.max(np.abs(step)))
                    prev = prev + step
                    n_ok += 1
                dq[i] = prev
            # 이미 적용 중이던 보정에서 새 보정으로 1 초에 걸쳐 넘어감 (목표가 튀지 않게), 겹치는 예전 구간은 잘라냄
            for i, t in enumerate(ts):
                r = sm(min(max((t - t0) / 1.0, 0.0), 1.0))
                if r < 1.0:
                    dq[i] = np.array(self.corr_dq(k, side, t)) * (1 - r) + dq[i] * r
                    dr[i] = float(self.corr_dq(k, side, t, rail=True)) * (1 - r) + dr[i] * r
            keep = []
            for ots, odq, odr in segs:
                if ots[0] > ts[-1]:                                  # 새 구간보다 뒤에 있는 보정(예: 재장착)은 그대로 둠
                    keep.append((ots, odq, odr))
                    continue
                m = ots < t0
                if m.sum() >= 2:
                    keep.append((ots[m], odq[m], odr[m]))
            segs = sorted(keep + [(ts, dq, dr)], key=lambda s: float(s[0][0]))
            self.corr[(k, side)] = segs
        self.corr[(k, side)] = segs
        return n_ok, n_all

    def bal_pose(self, side, carrier=True):
        """carrier=True: 휠이 붙는 자리(축 위에서 미끄러짐 + 회전), False: 눈에 보이는 축(회전만)"""
        sd = self.sides[side]
        cx, cy, cz = sd["meta"]["bal"]["center"]
        if carrier:
            cx += self.bal_slide.get(side, float(sd["meta"]["bal"].get("hang", 0.0)))
        a = self.bal_angle.get(side, 0.0)
        T = np.eye(4)
        T[:3, :3] = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
        T[:3, 3] = [cx, cy, cz]
        return sd["T_side"] @ T

    def spin_balancer(self, side):
        """밸런서 축(키네마틱)을 돌림: 가속 - 등속 - 감속, 정확히 정수 바퀴 돌고 처음 각도에서 멈춤 (휠의 너트 구멍 방향이 그대로 유지됨)"""
        t0, t1, a0, ex = self.bal_spin[side]
        u = min(max((self.t - t0) / (t1 - t0), 0.0), 1.0)
        turns = round(L.SPEED["bal_rpm"] / 60.0 * (t1 - t0) * 0.75)       # 사다리꼴 속도 (가속·감속 각 25 %) 면적
        ramp = 0.25
        if u < ramp:
            f = 0.5 * u * u / ramp
        elif u > 1 - ramp:
            f = (1 - ramp) - 0.5 * (1 - u) ** 2 / ramp
        else:
            f = 0.5 * ramp + (u - ramp)
        self.bal_angle[side] = a0 + (2 * math.pi * turns + ex) * f / (1 - ramp)
        if u >= 1.0:
            self.bal_angle[side] = a0 + ex
            del self.bal_spin[side]
        self.write_balancer(side)

    def write_balancer(self, side):
        for nm, cr in (("spindle", False), ("carrier", True)):
            p = self.stage.GetPrimAtPath("/World/Side%s/Balancer/%s" % (side, nm))
            if p:
                UsdGeom.Xformable(p).GetOrderedXformOps()[0].Set(gf_mat(self.bal_pose(side, cr)))

    def nut_collision(self, on):
        """(12/04) 너트 충돌체 켜기/끄기. 재생 직후 제어기가 돌기 전에 물리가 먼저 몇 스텝 돌면(재생 때 수십 초 멈춤 뒤)
        차가 서스펜션에 내려앉는 동안 키네마틱 너트(질량 무한대)가 제자리에 남아 허브·휠을 밀어 차가 튕겨 나감 -> 시작할 때는 끔"""
        from pxr import UsdPhysics
        n = 0
        with self.sl():
            for c in ("FL", "FR", "RL", "RR"):
                for k in range(5):
                    pr = self.stage.GetPrimAtPath("/World/Nuts/%s_%d/collider" % (c, k))
                    if pr and pr.IsValid():
                        UsdPhysics.CollisionAPI(pr).GetCollisionEnabledAttr().Set(bool(on))
                        n += 1
        self._nut_col_off = not on
        print(TAG, "nut colliders %s (%d)" % ("ON" if on else "OFF until the controller runs", n))

    def write_nuts(self, design=False):
        """너트(키네마틱 강체)의 자세를 USD 에 씀 -> 물리와 화면이 같이 따라감. 바뀐 것만 씀"""
        for c in ("FL", "FR", "RL", "RR"):
            for k in range(5):
                key = (c, k)
                T = (np.array(self.info["corners"][c]["T_hub"]) @ self.nut_seat[key]) if design else self.nut_pose(key)
                last = self.nut_last.get(key)
                if last is not None and np.abs(T - last).max() < 2e-5:
                    continue
                self.nut_last[key] = T
                p = self.stage.GetPrimAtPath("/World/Nuts/%s_%d" % (c, k))
                if p:
                    UsdGeom.Xformable(p).GetOrderedXformOps()[0].Set(gf_mat(T))

    def head_r(self, side, t):
        """헤드 축 반지름 목표 [m]: 계획의 벌림 정도(0 = 다 벌림, 1 = 명목 PCD)를 따르되, 카메라가 PCD 를 쟀으면 그 표준 규격 반지름으로"""
        sd = self.sides[side]
        r_nom = float(sd["meta"]["head_r"][0])
        u = 0.0 if abs(r_nom - L.HEAD_R0) < 1e-6 else (float(self.sample(sd["head"], t)) - L.HEAD_R0) / (r_nom - L.HEAD_R0)
        return L.HEAD_R0 + u * (self.head_goal.get(side, r_nom) - L.HEAD_R0)

    def nut_pose(self, key):
        att, rel = self.nut_att[key]
        V = self.views
        c = key[0]
        side = "L" if c in L.corners("L") else "R"
        if att == "hub":
            hc, hk = rel if rel is not None else key                   # (12/02) 다른 바퀴에서 푼 너트로 조였으면 rel = (조인 바퀴, 스터드 번호)
            return self.pose("hub", V["hub_idx"][hc]) @ self.nut_seat[(hc, hk)]
        if att == "plate":                                             # (12/02) 보관판 (캐리지에 붙어 같이 움직임): rel = (쪽, 캐리지 기준 자세)
            return self.pose("carriage", V["ca_idx"][rel[0]]) @ rel[1]
        j, Tr = rel                                                    # (소켓 번호, 소켓 기준 자세)
        return self.pose("spindle", V["sp_idx"][(side, j)]) @ Tr

    # ------------------------------------------------------------------ 펜스
    def fence_pose(self, t):
        m = self.marks
        f_dep = min(1.0, t / max(m["deployed"], 0.1))
        f_st = 0.0 if t < m["parked"] else min(1.0, (t - m["parked"]) / max(m["stowed"] - m["parked"], 0.1))
        f = max(0.0, min(1.0, f_dep - f_st))                     # 0 = 뒤로 걷힘, 1 = 펴짐
        s = 0.5 - 0.5 * math.cos(math.pi * f)
        for p in self.fence["panels"]:
            prim = self.stage.GetPrimAtPath(p["path"])
            if prim:
                y = p["y_stow"] + (p["y_open"] - p["y_stow"]) * s
                UsdGeom.Xformable(prim).GetOrderedXformOps()[0].Set(Gf.Vec3d(p["x"], y, 0.0))
        for b in self.fence["beams"]:
            prim = self.stage.GetPrimAtPath(b)
            if prim:
                (UsdGeom.Imageable(prim).MakeVisible if f >= 0.999 else UsdGeom.Imageable(prim).MakeInvisible)()

    # ------------------------------------------------------------------ 접촉
    def on_contact(self, headers, data):
        try:
            from pxr import PhysicsSchemaTools
            for h in headers:
                a = str(PhysicsSchemaTools.intToSdfPath(h.actor0)).replace("/World/", "")
                b = str(PhysicsSchemaTools.intToSdfPath(h.actor1)).replace("/World/", "")
                f = 0.0
                for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                    imp = data[i].impulse
                    f = max(f, math.sqrt(imp[0] ** 2 + imp[1] ** 2 + imp[2] ** 2) * self.phys["hz"])
                key = tuple(sorted((a, b)))
                e = self.pairs.get(key)
                if e is None:
                    e = self.pairs[key] = {"t0": self.t, "t1": self.t, "n": 0, "fmax": 0.0, "tmax": self.t}
                e["t1"], e["n"] = self.t, e["n"] + 1
                if f > e["fmax"]:
                    e["fmax"], e["tmax"] = f, self.t
                kind = self.classify(key)
                if kind == "UNEXPECTED" and "cols" not in e:   # 어느 충돌체끼리 닿았는지, 얼마나 파고들었는지 (처음 한 번)
                    sep = min([data[i].separation for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)] or [0.0])
                    e["cols"] = "%s | %s | sep %.4f" % (str(PhysicsSchemaTools.intToSdfPath(h.collider0)).replace("/World/", ""),
                                                        str(PhysicsSchemaTools.intToSdfPath(h.collider1)).replace("/World/", ""), sep)
                if kind == "UNEXPECTED" and f > PSTOP_N and len(self.pstops) < 200:
                    self.pstops.append([round(self.t, 2), a, b, round(f, 1)])
                    if len(self.pstops) <= 5:
                        print(TAG, "PROTECTIVE STOP (log-only) t=%.2f %s <-> %s %.0f N" % (self.t, a, b, f))
        except Exception as ex:
            self.contact_err = repr(ex)

    @staticmethod
    def classify(key):
        a, b = key
        s = a + " | " + b
        both = lambda x, y: (x in a and y in b) or (x in b and y in a)  # noqa: E731
        if both("WheelGripper", "Wheel_"):
            return "expected: jaws on tire"
        if both("TireChanger/turntable", "Wheel_") or both("Buffer", "Wheel_") or both("/Conveyor", "Wheel_"):   # v14: 컨베이어 끝 판
            return "expected: wheel resting on stand"
        if both("Car/Vehicle/Body", "LiftPads"):
            return "expected: car on lift pads"
        if "Car/Vehicle" in a and "Car/Vehicle" in b:
            return "car internal"
        if "Ground" in s and ("Car/" not in s and "Robot" not in s):
            return "ground"
        return "UNEXPECTED"

    # ------------------------------------------------------------------ 물리 스텝
    def on_timeline(self, e):
        tp = omni.timeline.TimelineEventType
        if e.type == int(tp.PLAY) and self.t < 0.05 and not self.done:   # (12/04) 시작 직후: 너트 충돌 끔 (제어기가 돌면 다시 켬)
            try:
                self.nut_collision(False)
            except Exception as ex:  # noqa: BLE001
                print(TAG, "nut collision off skipped:", ex)
        if e.type == int(tp.STOP):
            if self.__dict__.get("_nut_col_off"):
                try:
                    self.nut_collision(True)
                except Exception as ex:  # noqa: BLE001
                    print(TAG, "nut collision on skipped:", ex)
            if self.t > 0.5 and not self.done:
                self.write_logs(partial=True)
            self.t = 0.0
            import asyncio
            import omni.kit.app as kit_app

            async def _after_stop():                             # 물리가 처음 자세를 되돌려 쓴 뒤에 차를 바꿈
                for _ in range(4):
                    await kit_app.get_app().next_update_async()
                if self.tl.is_stopped():
                    with self.sl():
                        self.choose_car()
                        self.clean_car_xforms()
                    await self.refresh_car()
            asyncio.ensure_future(_after_stop())
        elif e.type == int(tp.PLAY) and self.done and getattr(self, "car_once", False):
            # (12/03) 작업이 다 끝나 멈춘 뒤 ▶ 재생: 정지 -> 다른 차종으로 바꿈 -> 처음부터 다시 재생
            import asyncio
            import omni.kit.app as kit_app

            async def _next_car():
                await kit_app.get_app().next_update_async()
                self.ready = False
                self.tl.stop()
                for _ in range(900):                             # 정지 처리(차 바꾸기·초기화)가 끝날 때까지
                    await kit_app.get_app().next_update_async()
                    if self.tl.is_stopped() and not self.done and self.ready:
                        break
                for _ in range(30):
                    await kit_app.get_app().next_update_async()
                self.tl.play()
            print(TAG, "Play after the run finished -> next vehicle")
            asyncio.ensure_future(_next_car())
        elif e.type == int(tp.PLAY) and self.t > 0.0 and not self.done:     # 정지(장착 확인 실패 등) 뒤 작업자가 다시 재생: 비교할 때 '정지 후 재개분'을 가르는 기준
            self.evrows.append([round(self.t, 2), "-", "resume", "", "timeline resumed by the operator at t=%.2f" % self.t])
            print(TAG, "t=%6.1f resumed by the operator" % self.t)
        elif e.type == int(tp.PLAY) and self.t == 0.0:
            try:
                import run_record as RR
                self.run_dir, self.rec = None, None
                RR.start(self)
            except Exception as ex:  # noqa: BLE001
                print(TAG, "run record not started:", ex)
            print(TAG, "Play: %s, %d wheels" % (self.info["label"], self.n_wheels))

    def step(self, dt):
        if not self.tl.is_playing() or self.paused:
            return
        try:
            if self.views is None:
                self.make_views()
            self._hold = self.vision_waiting()                         # v14: PC2 비전 답을 기다리는 동안 계획 시계를 멈춤 (로봇은 지금 목표에 그대로)
            if self._hold:
                self.perf["vision_hold_s"] = self.perf.get("vision_hold_s", 0.0) + dt
            with self.sl():
                self._step(dt)
            if getattr(self, "vis_pending", None):
                self.vision_poll()
            self.remote_send()
            self.ros_poll()
            if self.__dict__.get("scan_end_wait") and not self.scan_pending():   # v14: 스캔 답이 다 왔으면 스캔 결과를 씀
                side, self.scan_end_wait = self.scan_end_wait, None
                note = self.scan_finish(side)
                self.evrows.append([round(self.t, 2), side, "scan_end", "", note])
                print(TAG, "t=%6.1f %s %s" % (self.t, side, note))
            self.stream_tick()
            try:
                self.rec_tick()
            except Exception as ex:  # noqa: BLE001                 # (12/04) 기록은 작업에 필요 없음: 오류가 나도 작업은 계속 (기록만 끔)
                print(TAG, "replay record stopped:", repr(ex))
                self.record = False
            if getattr(self, "scan", None):
                self.scan_tick()
            if self.__dict__.get("_cam_close"):
                import vision_capture as VC
                for path, res in self._cam_close:
                    VC.close_cam(path, res)
                self._cam_close = []
        except Exception as ex:
            import traceback
            traceback.print_exc()
            print(TAG, "controller error, pausing:", ex)
            self.paused = True
            self.tl.pause()

    def _step(self, dt):
        hold = bool(self.__dict__.get("_hold"))
        if not hold:                                                    # v14: 기다리는 동안은 계획 시각을 멈춤 (물리는 계속 돌고 로봇은 같은 목표를 유지)
            self.t += dt
        t, V = self.t, self.views
        # --- 로봇 관절: 목표 위치 + 목표 속도 + 중력 보상
        for k, qk, rk in (("W", "q_w", "rail_w"), ("N", "q_n", "rail_n")):
            v = V[k]
            pos, vel = v.get_dof_position_targets().copy(), np.zeros((v.count, V[k + "_ndof"]), dtype=np.float32)
            cur = v.get_dof_positions()
            for i, side in enumerate(V[k + "_side"]):
                sd = self.sides[side]
                tgt = [self.sample(sd[rk], t) + float(self.corr_dq(k, side, t, rail=True))] + list(np.radians(np.array(self.sample(sd[qk], t), float) + self.corr_dq(k, side, t)))
                dv = [0.0] * len(tgt) if hold else [self.sample(sd["d" + rk], t)] + list(np.radians(self.sample(sd["d" + qk], t)))   # 멈춘 동안 목표 속도 0
                if k == "N":                                             # v14: 코어 5개(같은 반지름), 캠 링, 스핀들 5개(같은 속도)
                    hr = self.head_r(side, t)
                    for o in V["N_slide"]:
                        pos[i, o] = hr
                    pos[i, V["N_cam"]] = math.radians((L.HEAD_R0 - hr) * L.HEAD["cam_deg_per_m"])
                    for o in V["N_spin"]:
                        vel[i, o] = math.radians(float(self.sample(sd["spin"], t)))
                for j, o in enumerate(V[k + "_order"]):
                    pos[i, o], vel[i, o] = tgt[j], dv[j]
                    err = abs(cur[i, o] - tgt[j]) * (1000.0 if j == 0 else 180.0 / math.pi)
                    key = (k, side, j)
                    if t > 0.5 and err > self.err_max.get(key, (0, 0))[0]:
                        self.err_max[key] = (err, t)
            idx = np.arange(v.count, dtype=np.int32)
            v.set_dof_position_targets(pos, idx)
            v.set_dof_velocity_targets(vel, idx)
            g = np.array(v.get_gravity_compensation_forces()).reshape(v.count, -1)[:, -V[k + "_ndof"]:].astype(np.float32)
            if k == "W":                                         # 들고 있는 휠 무게 보상: tau = J^T [F; r x F]
                J = None
                for i, side in enumerate(V["W_side"]):
                    for c in self.sides[side]["corners"]:
                        if self.wheel_state[c] == "gripped":
                            if J is None:
                                J = np.array(v.get_jacobians()).reshape(v.count, -1, 6, V["W_ndof"])
                            F = np.array([0.0, 0.0, float(self.info["corners"][c]["wheel_mass"]) * 9.81])
                            r = np.array(V["wheel"].get_transforms()[V["wh_idx"][c]][:3]) - np.array(V["grip"].get_transforms()[V["gr_idx"][side]][:3])
                            Jb = J[i, V["W_base_j"]]
                            g[i] += (Jb[:3].T @ F + Jb[3:].T @ np.cross(r, F)).astype(np.float32)
            v.set_dof_actuation_forces(g, idx)
        # --- 그리퍼 조, 스핀들 (USD 구동 목표: 바뀔 때만)
        for side, sd in self.sides.items():
            S = "/World/Side" + side
            jv = round(float(self.sample(sd["jaw"], t)), 4)
            if self.last_jaw.get(side) != jv:
                self.last_jaw[side] = jv
                for i in range(4):
                    self._set(f"{S}/RobotW/WheelGripper/joints/jaw_{i}_joint", "drive:linear:physics:targetPosition", jv)
            sv = round(float(self.sample(sd["spin"], t)), 1)
            if self.last_spin.get(side) != sv:
                self.last_spin[side] = sv
                for j in range(5):
                    self._set(f"{S}/RobotN/Spindle_{j}/spindle_joint_{j}", "drive:angular:physics:targetVelocity", sv)
            hv = round(self.head_r(side, t), 5)
            if self.last_head.get(side) != hv:
                self.last_head[side] = hv
                for j in range(5):
                    self._set(f"{S}/RobotN/Core_{j}/slide_joint_{j}", "drive:linear:physics:targetPosition", hv)
                self._set(f"{S}/RobotN/CamRing/cam_joint", "drive:angular:physics:targetPosition", round((L.HEAD_R0 - hv) * L.HEAD["cam_deg_per_m"], 2))
            # --- 사건
            ev = sd["events"]
            while self.k_ev[side] < len(ev) and ev[self.k_ev[side]]["t"] <= t:
                self.do_event(side, ev[self.k_ev[side]])
                self.k_ev[side] += 1
        # --- 너트 (키네마틱): 붙은 물체를 따라감
        self.write_nuts()
        if self.__dict__.get("_nut_col_off") and t >= 0.3:
            self.nut_collision(True)
        for side in list(self.bal_move):                              # 작업자가 휠을 밀어 넣거나 당김: 부드럽게 (가속-감속)
            t0, t1, a0, a1 = self.bal_move[side]
            u = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
            self.bal_slide[side] = a0 + (a1 - a0) * (3 * u * u - 2 * u ** 3)
            if u >= 1.0:
                del self.bal_move[side]
            self.write_balancer(side)
        for side in list(self.bal_spin):
            self.spin_balancer(side)
        if self.wf:
            self.wf_tick()
        # --- 새 타이어 표시 띠: 휠을 따라감, 펜스
        if self.new_tire or t <= self.marks["deployed"] + 0.1 or t >= self.marks["parked"] - 0.1:
            with Sdf.ChangeBlock():
                for c in self.new_tire:
                    T = self.pose("wheel", V["wh_idx"][c])
                    UsdGeom.Xformable(self.stage.GetPrimAtPath(f"/World/Car/Tires/{c}_new")).GetOrderedXformOps()[0].Set(gf_mat(T))
                if t <= self.marks["deployed"] + 0.1 or t >= self.marks["parked"] - 0.1:
                    self.fence_pose(t)
        # --- TF 점검 (Play 1 초 뒤): 물리로 내려앉은 허브 위치 vs 계획에 쓴 TF 위치
        if self.tf_check is None and t >= 1.0:
            res = {}
            for c in ("FL", "FR", "RL", "RR"):
                p = V["hub"].get_transforms()[V["hub_idx"][c]][:3]
                res[c] = float(np.linalg.norm(np.array(p) - np.array(self.info["corners"][c]["T_hub"])[:3, 3]) * 1000)
            self.tf_check = res
            print(TAG, "TF check (hub physics vs plan TF, mm): " + ", ".join("%s %.1f" % kv for kv in res.items()))
        # --- 기록 (0.5 초마다)
        if t >= self.next_log:
            self.next_log += 0.5
            bp = np.array(V["body"].get_transforms()[0][:3], dtype=float)
            if self.body0 is None and t >= 1.0:
                self.body0 = bp
            if self.body0 is not None:
                dmm = float(np.linalg.norm(bp - self.body0) * 1000)
                if dmm > self.body_max[0]:
                    if dmm > 2.0 and self.body_max[0] <= 2.0:
                        print(TAG, "WARNING car body moved %.1f mm at t=%.1f" % (dmm, t))
                    self.body_max = (dmm, t)
            wp = V["wheel"].get_transforms()
            row = [round(t, 2)]
            for c in ("FL", "FR", "RL", "RR"):
                row += [round(float(x), 4) for x in wp[V["wh_idx"][c]][:3]] + [self.wheel_state[c]]
            for k in ("W", "N"):
                cur, tg = V[k].get_dof_positions(), V[k].get_dof_position_targets()
                for i, side in enumerate(V[k + "_side"]):
                    e = np.abs(cur[i] - tg[i])[V[k + "_order"]]
                    row += [round(float(e[0] * 1000), 2), round(float(np.degrees(e[1:].max())), 3)]
            self.rows.append(row)
        if t >= self.next_flush and not self.done:
            self.next_flush += 30.0
            self.write_logs(partial=True, quiet=True)
        if t >= self.t_end + 1.0 and not self.done:
            self.done = True
            self.write_logs()
            self.tl.pause()                                      # 끝 -> 멈춤 (되감지 않음)
            self.paused = True

    def write_logs(self, partial=False, quiet=False):
        V = self.views
        hdr = ["t"] + ["%s_%s" % (c, a) for c in ("FL", "FR", "RL", "RR") for a in ("x", "y", "z", "state")]
        if V:
            hdr += ["%s_%s_%s" % (k, s, a) for k in ("W", "N") for s in V[k + "_side"] for a in ("rail_err_mm", "joint_err_deg")]
        with open(os.path.join(HERE, "v14_log.csv"), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.writer(fh)
            wr.writerow(hdr)
            wr.writerows(self.rows)
        crow = []
        for key, e in sorted(self.pairs.items(), key=lambda kv: kv[1]["t0"]):
            kind = self.classify(key)
            if kind == "UNEXPECTED" and e["fmax"] < 1.0:
                kind = "near only (no force)"                    # 접촉 여유 거리 안에 들어왔지만 닿지는 않음
            crow.append([kind, key[0], key[1], round(e["t0"], 2), round(e["t1"], 2), e["n"], round(e["fmax"], 1), round(e["tmax"], 2), e.get("cols", "")])
        with open(os.path.join(HERE, "v14_contacts.csv"), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.writer(fh)
            wr.writerow(["kind", "body_a", "body_b", "t_first", "t_last", "count", "max_force_N", "t_max", "first_colliders"])
            wr.writerows(crow)
        with open(os.path.join(HERE, "v14_events.csv"), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.writer(fh)
            wr.writerow(["t", "side", "event", "wheel", "note"])
            wr.writerows(self.evrows)
        bad = [r for r in crow if r[0] == "UNEXPECTED"]
        summ = {"car": self.car_key, "label": self.info["label"], "wheels": self.n_wheels, "t_sim": round(self.t, 2), "partial": partial,
                "wall_s": round(time.time() - self.wall0, 1), "plan_end": round(self.t_end, 2), "tf_check_mm": self.tf_check,
                "track_err_max": {"%s_%s_%s" % k: [round(v[0], 3), round(v[1], 1)] for k, v in sorted(self.err_max.items())},
                "contacts": len(crow), "unexpected": bad[:40], "protective_stops": self.pstops[:40], "n_pstops": len(self.pstops),
                "wheel_final": {c: self.rows[-1][1 + 4 * i: 5 + 4 * i] for i, c in enumerate(("FL", "FR", "RL", "RR"))} if self.rows else None,
                "car_body_max_move_mm": [round(self.body_max[0], 2), round(self.body_max[1], 1)], "fails": self.fails,
                "contact_err": self.contact_err, "gains": getattr(self, "gain_rows", None),
                "car_offset": list(getattr(self, "car_off", (0, 0, 0))), "hub_turn_deg": getattr(self, "hub_phi", 0.0), "handling_test": list(getattr(self, "hand", (0.0, 0.0))),
                "scan": getattr(self, "scan_result", None), "clearance": getattr(self, "clr_log", None), "seat_checks": getattr(self, "seat_checks", None),
                "vision_fit": __import__("vision_v14").FIT, "vision_control": bool(getattr(self, "vision_control", True)), "depth_noise": float(getattr(self, "depth_noise", 0.0) or 0.0),
                "load": {"stream": self.stream, "stream_res": list(self.stream_res), "stream_hz": self.stream_hz, "photos": self.photos, "rec_dt": self.rec_dt,
                         "vision_local_too": self.vision_local_too, **{k: (round(v, 1) if isinstance(v, float) else v) for k, v in getattr(self, "perf", {}).items()}}}
        json.dump(summ, open(os.path.join(HERE, "v14_summary.json"), "w"), indent=1, ensure_ascii=False, default=float)
        if quiet:
            return
        self.history.append(summ)
        try:                                                      # 실행 기록 폴더: 결과 파일 복사 + 크리티컬 패스
            import run_record as RR
            self.rec_save()
            RR.finish(self, partial)
            print(TAG, "run record saved in", getattr(self, "run_dir", "-"))
            self.last_run_dir, self.run_dir = self.run_dir, None
        except Exception as ex:  # noqa: BLE001
            print(TAG, "run record failed:", ex)
        print(TAG, "car body max move %.1f mm @%.1f | failures: %d %s" % (self.body_max[0], self.body_max[1], len(self.fails), self.fails[:4]))
        print(TAG, "%s t=%.1f s (%s, %d wheels): %d contact pairs, %d unexpected, %d protective-stop events" % (
            "PARTIAL" if partial else "DONE", self.t, self.info["label"], self.n_wheels, len(crow), len(bad), len(self.pstops)))
        for r in bad[:15]:
            print(TAG, "  UNEXPECTED %s <-> %s  t=%.1f~%.1f  max %.0f N @%.1f" % (r[1], r[2], r[3], r[4], r[6], r[7]))
        worst = sorted(self.err_max.items(), key=lambda kv: -kv[1][0])[:6]
        for (k, s, j), (e, te) in worst:
            print(TAG, "  tracking %s %s dof%d max err %.2f %s @%.1f" % (k, s, j, e, "mm" if j == 0 else "deg", te))


def install(car="random", wheels=2, log_only=True, car_offset=None, hub_spin=None, hub_spin_after=None, handling=None, vision=True,
            stream=None, stream_res=None, stream_hz=None, photos=None, rec_dt=None, vision_local_too=None, fit=None, depth_noise=None, vision_remote_only=None):
    """car_offset: None(계획 위치 그대로) | "random"(좌우 ±30 mm, 앞뒤 ±50 mm, 방향 ±1.5도) | (dx_m, dy_m, yaw_deg)
    부하 설정 (None = Controller 의 기본값): stream "events"|"always"|False, stream_res (w, h), stream_hz, photos "viewport"|"all"|False,
    rec_dt [s] (0 = 재생 기록 안 함), vision_local_too (True = ROS 노드가 있어도 Isaac 안에서도 비전 계산, 예전 방식)
    vision_remote_only: True(v14 기본) = 비전은 PC2 노드만 계산, 답이 올 때까지 로봇 대기 | False = v10 방식 (노드 없으면 Isaac 안에서 계산)
    fit: 비전 맞춤 방식 "ransac"(기본) | "ls"(RANSAC 적용 전 비교용). PC2 비전 노드도 촬영 요청에 실린 이 값을 따름"""
    if fit is not None:
        import vision_v14 as VZ
        VZ.set_fit(fit)
    for k, v in (("stream", stream), ("stream_res", stream_res), ("stream_hz", stream_hz), ("photos", photos), ("rec_dt", rec_dt), ("vision_local_too", vision_local_too), ("depth_noise", depth_noise), ("vision_remote_only", vision_remote_only)):
        if v is not None:
            setattr(Controller, k, v)
    Controller.car_offset = car_offset
    Controller.hub_spin = hub_spin
    Controller.hub_spin_after = hub_spin_after
    Controller.handling = handling
    Controller.vision_control = bool(vision)
    if ROBOT_GRAVITY:                                        # 로봇 링크 중력 켜기 (씬 파일은 바꾸지 않고 열린 씬에서만)
        st = omni.usd.get_context().get_stage()
        n_on = 0
        for side in ("L", "R"):
            for rb in ("RobotW", "RobotN"):
                root = st.GetPrimAtPath("/World/Side%s/%s" % (side, rb))
                if not root or not root.IsValid():
                    continue
                for pr in Usd.PrimRange(root):
                    a = pr.GetAttribute("physxRigidBody:disableGravity")
                    if a and a.Get():
                        a.Set(False)
                        n_on += 1
        print(TAG, "robot gravity ON: %d links switched" % n_on)
    old = _state.get("ctl")
    for k in ("sub", "csub", "tsub"):
        _state[k] = None
    ctl = Controller(car, wheels, log_only)
    _state["ctl"] = ctl
    _state["sub"] = omni.physx.get_physx_interface().subscribe_physics_step_events(ctl.step)
    try:
        from omni.physx import get_physx_simulation_interface
        _state["csub"] = get_physx_simulation_interface().subscribe_contact_report_events(ctl.on_contact)
    except Exception as e:
        print(TAG, "contact report unavailable:", e)
    import asyncio
    ctl.ready = False
    asyncio.ensure_future(ctl.refresh_car())                 # 처음 고른 차도 화면을 새로 읽게 함
    _state["tsub"] = omni.timeline.get_timeline_interface().get_timeline_event_stream().create_subscription_to_pop(ctl.on_timeline)
    omni.timeline.get_timeline_interface().set_looping(False)
    del old
    print(TAG, "installed. Press Play. (each Stop picks a new random vehicle)")
    return ctl
