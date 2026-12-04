# -*- coding: utf-8 -*-
"""
v14 작업 계획: 차량 x 시나리오(앞바퀴 2개 / 휠 4개 / 뒷바퀴만 = n_wheels 1) x 좌우 마다 두 로봇의 관절 궤적과 사건(너트·휠 붙임/뗌) 시각을 만든다.

  - 허브·스터드·타이어 반경은 차량 USD 의 TF 에서 읽는다 (v14_layout.car_info). 카메라 비전은 쓰지 않음.
  - 휠 로봇 RS080N + 4조 그리퍼(v7 구조, v14 치수), 너트 로봇 RS013N + QST50-150 (380 r/min, 30~150 N·m)
  - 휠 로봇: 허브 -> (빼서 눕혀 들고) -> 탈착기. 놓은 뒤에는 그리퍼를 아래로 둔 채 그 자리에서 대기(차 쪽으로 돌지 않음).
    휠 4개일 때 탈착기가 교체 중이면 옆 보관대에 두고, 교체가 끝나면 새 타이어 휠을 가져가 장착한 뒤 보관대 휠을 탈착기에 올린다.
  - 검사(계획 단계): 로봇끼리 간섭, 로봇·그리퍼·휠·공구와 차체 충돌체 사이 거리, 펜스 침범, 너트 로봇 공구와 자기 몸
결과는 plans/<차>_<시나리오>.npz (build_v14.py 가 만듦)
"""
import math
import os
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import v14_gripper as vg  # noqa: E402   (b2 를 v14 그리퍼 치수로 맞춤)
import v14_layout as L  # noqa: E402

vg.configure()
b2 = vg.b2
sys.path.insert(0, L.V7)
import cell_kinematics as ck  # noqa: E402
import arm_kin as ak  # noqa: E402

HZ = 60
R_TOOL_X = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=float)     # 그리퍼 축이 +x(차 쪽)를 봄
R_TOOL_DOWN = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], dtype=float)   # 그리퍼 축이 아래를 봄
GRIPPER_XF = Gf.Matrix4d(-2.028159260536455e-7, -1, 0, 0, -1, 2.028159260536455e-7, 0, 0, 0, 0, -1, 0, 0.14999979734420776, 0, 2.794999599456787, 1)
V8 = os.path.normpath(os.path.join(HERE, "..", "assets"))


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


# ----------------------------------------------------------------------------- 시간표 도구
class Track:
    def __init__(self, v0):
        self.v, self.seg, self.init = v0, [], v0

    def to(self, t0, dur, v):
        self.seg.append((t0, t0 + dur, self.v, v))
        self.v = v

    def at(self, t):
        val = self.init
        for t0, t1, a, b in self.seg:
            if t >= t1:
                val = b
            elif t >= t0:
                return a + (b - a) * smooth((t - t0) / (t1 - t0))
            else:
                break
        return val


class Lin:
    """일정 속도 구간 (스핀들 속도처럼 계단 값)"""

    def __init__(self, v0):
        self.seg, self.init = [], v0

    def set(self, t0, t1, v):
        self.seg.append((t0, t1, v))

    def at(self, t):
        for t0, t1, v in self.seg:
            if t0 <= t < t1:
                return v
        return self.init


class PathTrack:
    def __init__(self, q0, sampler, ease=True):
        self.init, self.q, self.seg, self.sampler = np.array(q0, float), np.array(q0, float), [], sampler

    def run(self, t0, dur, path, ease=True):
        self.seg.append((t0, t0 + dur, [np.array(p, float) for p in path], ease))
        self.q = np.array(path[-1], float)

    def at(self, t):
        q = self.init
        for t0, t1, path, ease in self.seg:
            if t >= t1:
                q = path[-1]
            elif t >= t0:
                u = (t - t0) / (t1 - t0)
                return self.sampler(path, smooth(u) if ease else u)
            else:
                break
        return q


# ----------------------------------------------------------------------------- 로봇 모델
def load_wheel_arm():
    """RS080N(v7 에셋 그대로) + v14 그리퍼. 로봇 기준: 레일 y=0"""
    st = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    rob = st.DefinePrim("/World/RobotA")
    rob.GetReferences().AddReference(os.path.join(L.V7, "rs080n_pzv160_flat.usda"), "/World/RS080N")
    g = UsdGeom.Xform.Define(st, "/World/RobotA/WheelGripper")
    g.GetPrim().GetReferences().AddReference(os.path.join(HERE, "wheel_gripper_4jaw_v14.usda"))
    g.AddTransformOp().Set(GRIPPER_XF)
    arm = ck.Arm(st, "/World/RobotA", "/World/RobotA/WheelGripper", 1.0)
    off = np.eye(4)
    off[:3, 3] = [L.ROBOT_X, 0.0, L.ROBOT_Z]
    arm.T_base = off @ arm.T_base
    return arm


class HeadChain(ak.Chain):
    """v14 5축 너트 헤드를 단 RS013N. 끝점 = 헤드 중심(소켓 끝 평면 위), 공구 축 = link6 +Z, 스포크 0 = link6 +Y.
    up 을 주면(또는 self.up 이 있으면) 축 둘레 각도까지 맞춤: 스포크 0 이 up 방향을 보게 (소켓 5개를 스터드 5개에 맞추는 데 필요).
    up 이 없으면 v12 와 같이 위치 + 축 방향만 맞춤 (축 둘레 회전은 자유)"""
    up = None

    def spoke0(self, q):
        return self.fk(q)[6][:3, 1].copy()

    def ik(self, pos, direction, seed, iters=150, up=None):
        up = self.up if up is None else up
        if up is None:
            return super().ik(pos, direction, seed, iters)
        q = np.array(seed, float)
        d = np.array(direction, float) / np.linalg.norm(direction)
        u = np.array(up, float) - (np.array(up, float) @ d) * d
        u /= np.linalg.norm(u)
        for _ in range(iters):
            Ts, ax = self.fk(q, True)
            z, y = Ts[6][:3, 2], Ts[6][:3, 1]
            p = Ts[6][:3, 3] + z * self.tool_len
            if z @ d < -0.9:
                er = np.cross(z, d + np.array([0.3, 0.2, 0.1]))
            elif z @ d > 0.9 and y @ u < -0.9:                           # 축은 맞는데 반 바퀴 돌아 있음: 축 둘레로 돌림
                er = d * 0.5
            else:
                er = np.cross(z, d) + 0.5 * np.cross(y, u)
            e = np.r_[pos - p, er]
            if np.linalg.norm(e[:3]) < 2e-5 and np.linalg.norm(np.cross(z, d)) < 2e-5 and np.linalg.norm(np.cross(y, u)) < 4e-5 and y @ u > 0:
                return q, True
            J = np.zeros((6, 6))
            for i, (a, o) in enumerate(ax):
                J[:3, i], J[3:, i] = np.cross(a, p - o), a
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            n = np.max(np.abs(dq))
            if n > 0.3:
                dq *= 0.3 / n
            q = np.clip(q + dq, self.lo, self.hi)
        return q, False


def load_nut_arm():
    ch = HeadChain(Usd.Stage.Open(os.path.join(V8, "rs013n_flat.usdc")), "/khi_rs013n", L.TOOL_LEN)
    off = np.eye(4)
    off[:3, 3] = [L.RAIL_X, 0.0, L.NUT_Z]
    ch.T_base = off @ ch.T_base0
    return ch


def link_poses(arm, q):
    T, out = arm.T_base.copy(), [arm.T_base.copy()]
    for i in range(6):
        Rq = np.eye(4)
        Rq[:3, :3] = ck.rot_axis(arm.axis[i], math.radians(q[i]))
        T = T @ arm.L0[i] @ Rq @ arm.L1inv[i]
        out.append(T.copy())
    return out


def solve(arm, T, seeds):
    lo, hi = arm.limits()
    best = None
    for sd in seeds:
        q, ok = arm.ik(T, np.array(sd, float))
        if ok:
            m = float(np.min(np.minimum(q - lo, hi - q)))
            if best is None or m > best[1]:
                best = (q, m)
    if best is None:
        raise RuntimeError("RS080N IK failed for %s" % (np.round(T[:3, 3], 3),))
    return best[0]


_DOWN_TABLE = {}


def down_seeds(arm, pos, n=6):
    """그리퍼가 아래를 보는 자세 표(관절 격자)에서 목표 TCP 위치에 가까운 자세를 IK 시작값으로 (뒤쪽으로 팔을 뻗는 자세는 시작값이 없으면 잘 안 풀림)"""
    key = id(arm)
    if key not in _DOWN_TABLE:
        lo, hi = arm.limits()
        rows = []
        for j1 in (178.0, -178.0, 135.0, -135.0, 90.0, -90.0):
            for j2 in range(-100, 131, 10):
                for j3 in range(-150, 131, 10):
                    for j5 in range(-140, 141, 10):
                        q = np.array([j1, j2, j3, 0.0, j5, 0.0])
                        if np.any(q <= lo) or np.any(q >= hi):
                            continue
                        T = link_poses(arm, q)[6] @ arm.T6_tcp
                        if T[2, 2] > 0.99:
                            rows.append(np.r_[T[:3, 3], q])
        _DOWN_TABLE[key] = np.array(rows)
    tb = _DOWN_TABLE[key]
    d = np.linalg.norm(tb[:, :3] - np.asarray(pos)[None, :], axis=1)
    return [tb[i, 3:] for i in np.argsort(d)[:n]]


def seg_dist(p1, q1, p2, q2):
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        sc, tc = 0.0, min(max(f / e, 0.0), 1.0)
    else:
        c = d1 @ r
        if e < 1e-12:
            tc, sc = 0.0, min(max(-c / a, 0.0), 1.0)
        else:
            b = d1 @ d2
            den = a * e - b * b
            sc = min(max((b * f - c * e) / den, 0.0), 1.0) if den > 1e-12 else 0.0
            tc = (b * sc + f) / e
            if tc < 0.0:
                tc, sc = 0.0, min(max(-c / a, 0.0), 1.0)
            elif tc > 1.0:
                tc, sc = 1.0, min(max((b - c) / a, 0.0), 1.0)
    return float(np.linalg.norm(p1 + d1 * sc - (p2 + d2 * tc)))


def pts_seg_dist(P, a, b):
    """점들 P (N,3) 과 선분 a-b 사이 거리 (N,)"""
    d = b - a
    L2 = float(d @ d)
    if L2 < 1e-12:
        return np.linalg.norm(P - a, axis=1)
    u = np.clip(((P - a) @ d) / L2, 0.0, 1.0)
    return np.linalg.norm(P - (a + u[:, None] * d), axis=1)


def nut_self_gap(nar, q):
    Fk = nar.fk(q)
    tip, _ = nar.tip(q)
    a, b = Fk[6][:3, 3], tip
    base = Fk[0][:3, 3]
    segs = [(base, base + np.array([0, 0, 0.50]), 0.18)] + [(Fk[i][:3, 3], Fk[i + 1][:3, 3], 0.11) for i in range(1, 4)]
    return min(seg_dist(a, b, p, q2) - r - L.HEAD["plate_r"] for p, q2, r in segs)      # v14: 헤드 반지름 (v12 공구는 0.05)


def find_tuck(nar):
    """접은 자세. v14: 헤드가 굵어져서 자기 틈 기준(8 cm)을 못 맞추면 기준을 낮춰 다시 찾고 그 값을 알림"""
    for need in (0.08, 0.05, 0.03, 0.01):
        best = None
        for j2 in range(-100, 131, 10):
            for j3 in range(-150, 131, 10):
                for j5 in range(-120, 121, 20):
                    q = np.radians([0.0, j2, j3, 0.0, j5, 0.0])
                    if np.any(q < nar.lo) or np.any(q > nar.hi):
                        continue
                    Fk = nar.fk(q)
                    tip, _ = nar.tip(q)
                    P = np.array([T[:3, 3] for T in Fk[2:]] + [tip]) - nar.T_base[:3, 3]
                    if P[:, 2].min() < 0.35 or P[:, 2].max() > 1.35:
                        continue
                    if nut_self_gap(nar, q) < need:
                        continue
                    r, h = float(np.max(np.hypot(P[:, 0], P[:, 1]))), float(P[:, 2].max())
                    if best is None or r + 0.25 * h < best[0]:
                        best = (r + 0.25 * h, q)
        if best is not None:
            if need < 0.08:
                print("    nut robot tuck: self gap criterion lowered to %.0f mm (head is wider than the v12 tool)" % (1000 * need))
            return best[1]
    raise RuntimeError("nut robot tuck pose not found")


def R_from_z(z):
    z = np.array(z, float) / np.linalg.norm(z)
    a = np.array([0.0, 1.0, 0.0]) if abs(z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x = np.cross(a, z)
    x /= np.linalg.norm(x)
    R = np.eye(4)
    R[:3, 0], R[:3, 1], R[:3, 2] = x, np.cross(z, x), z
    return R


# ----------------------------------------------------------------------------- 계획
def plan_side(info, side, n_wheels, arm, nar, verbose=True):
    _, back = L.side_frame(side)
    S = L.SPEED
    IDX = {1: [1], 2: [0], 4: [0, 1]}[int(n_wheels)]                      # (12/03) 고른 바퀴 번호: 0 앞, 1 뒤. n_wheels 1 = 뒷바퀴만
    wheels = [L.wheel_local(info, side, w) for w in IDX]
    nW = len(wheels)
    # 휠 로봇은 언제나 바퀴의 벽 쪽(탈착기 쪽), 너트 로봇은 바퀴의 앞쪽에 선다. 두 로봇이 레일 위에서 서로 지나가는 것은
    # 한쪽이 팔을 접고 있을 때만 하도록 순서를 맞춘다.
    sr = [back, back][:len(wheels)]                                    # 휠 로봇이 서는 쪽
    stop_r = [wl["center"][1] + sr[w] * L.DW for w, wl in enumerate(wheels)]        # 휠 로봇 정지 위치 (레일 좌표 = 한쪽 기준 y)
    wait_r = [wl["center"][1] + sr[w] * 1.75 for w, wl in enumerate(wheels)]        # 너트 로봇이 일하는 동안 휠 로봇이 기다리는 위치
    stop_n = [wl["center"][1] - sr[w] * L.NOFF for w, wl in enumerate(wheels)]      # 너트 로봇 정지 위치
    away_n = [wl["center"][1] - sr[w] * (L.NOFF + 0.45) for w, wl in enumerate(wheels)]  # 휠 로봇이 허브에서 일하는 동안 너트 로봇이 비켜 서는 위치
    DY = back * 0.20                                                   # 탈착기·보관대·들고 다니는 자리를 로봇 바로 뒤에서 10 cm 벽 쪽으로 (1축 한계 ±179도 때문)
    y_ch, y_buf = back * L.CH_D - DY, back * L.BUF_D - DY              # 그 앞에 서는 레일 위치
    y_out, y_in = back * L.CV_OUT_D - DY, back * L.CV_IN_D - DY        # v14: 반출 / 반입 컨베이어 안쪽 끝 앞
    park_r, park_n = back * L.PARK_R, back * L.PARK_N
    trav_j1 = -90.0 * back                                             # 주행 자세: 팔을 벽 쪽으로 접고, 그리퍼는 차 반대쪽(-x)으로

    tr = {"rail_w": Track(park_r), "rail_n": Track(park_n), "jaw": Track(0.0)}
    spin = Lin(0.0)
    events, steps = [], []

    def log(actor, step, t0, t1, w=""):
        steps.append({"actor": actor, "step": step, "wheel": w, "t_start": round(t0, 2), "t_end": round(t1, 2), "duration": round(t1 - t0, 2)})

    def ev(t, kind, **kw):
        e = {"t": float(t), "kind": kind}
        e.update(kw)
        events.append(e)

    # ---------- 휠 로봇 자세 (로봇 기준 좌표 = 한쪽 기준 좌표에서 레일 y 를 뺀 것)
    jaw_app, jaw_close = vg.jaw_targets(wheels[0]["tire_r"])
    half_w = 0.5 * float(info["summary"]["corners"][wheels[0]["corner"]]["tire"].split("/")[0]) / 1000.0
    seeds_w = [[0, -10, -125, 0, 30, 0], [40, -10, -125, 0, 30, 0], [-40, -10, -125, 0, 30, 0], [45, 20, -100, 60, 60, -40], [-45, 20, -100, -60, 60, 40]]
    seeds_c = [[a, b, c, 0, e, f] for a in (-180, -135, 135, 180, 90, -90) for b in (-10, 15) for c in (-110, -90) for e in (-75, -60) for f in (0, 45)]
    W = []
    for w, wl in enumerate(wheels):
        c = wl["center"].copy()
        c[1] -= stop_r[w]
        T_grasp = ck.T_from(c, R_TOOL_X)
        T_clear = ck.T_from(c - np.array([0.075, 0, 0]), R_TOOL_X)
        T_pre = ck.T_from(c - np.array([0.42, 0, 0]), R_TOOL_X)
        T_via = ck.T_from(c - np.array([1.00, 0, 0]), R_TOOL_X)          # 팔을 펴는 동안은 차체에서 60 cm 더 떨어진 곳(로봇 가까이)에서
        q_via = solve(arm, T_via, seeds_w)
        p_via = ck.cart_path(arm, q_via, T_via, T_pre, n=12)
        q_pre = p_via[-1]
        p_in = ck.cart_path(arm, q_pre, T_pre, T_grasp)
        p_studs = ck.cart_path(arm, p_in[-1], T_grasp, T_clear, n=8)
        p_clear = ck.cart_path(arm, p_studs[-1], T_clear, T_pre, n=20)
        W.append({"q_pre": q_pre, "in": p_in, "studs": p_studs, "clear": p_clear, "q_via": q_via, "p_via": p_via,
                  "T_grasp_rel": T_grasp, "studs_out": 0.075})
    T_carry = ck.T_from(np.array([L.CARRY_X, DY, L.CARRY_Z]), R_TOOL_DOWN)
    q_carry = solve(arm, T_carry, down_seeds(arm, T_carry[:3, 3]))
    PL = {}
    for kind, (px, top) in (("ch", (L.CH_X, L.CH_TOP)), ("buf", (L.BUF_X, L.BUF_TOP)), ("out", (L.CV_X, L.CV_TOP)), ("in", (L.CV_X, L.CV_TOP))):   # v14: out/in = 보관대와 같은 자세
        rest = np.array([px, DY, top + half_w + 0.003])
        T_rest, T_above = ck.T_from(rest, R_TOOL_DOWN), ck.T_from(rest + np.array([0, 0, 0.40 if kind == "ch" else L.CARRY_Z - rest[2]]), R_TOOL_DOWN)
        q_above = solve(arm, T_above, [q_carry] + down_seeds(arm, T_above[:3, 3]))
        T_pick = ck.T_from(rest - np.array([0, 0, 0.003]), R_TOOL_DOWN)     # 다시 잡을 때는 휠이 실제로 놓인 높이 (처음 잡았을 때와 그리퍼 안 위치가 같게)
        PL[kind] = {"q_above": q_above, "down": ck.cart_path(arm, q_above, T_above, T_rest), "pick": ck.cart_path(arm, q_above, T_above, T_pick), "rest_z": rest[2]}
    # 밸런서 (가로축): 휠 바깥면이 +x(로봇 쪽), 그리퍼가 -x 로 밀어 넣음. 로봇은 휠 중심에서 벽 쪽으로 BAL_DY 비켜 섬
    R_BAL = np.array([[-1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]]) @ R_TOOL_X
    cb = np.array([L.BAL_X, back * L.BAL_DY, L.BAL_Z])                  # 들고 다니는 자세(DY)와 같은 쪽 -> 1축이 뒤쪽 한계를 넘어 돌지 않음
    hg = L.BAL_HANG                                                      # 로봇은 축 끝(장착 위치에서 hg 앞)에 걸쳐 주기만 함
    Tb_on, Tb_near, Tb_pre = ck.T_from(cb + np.array([hg, 0, 0]), R_BAL), ck.T_from(cb + np.array([hg + 0.10, 0, 0]), R_BAL), ck.T_from(cb + np.array([max(0.45, hg + 0.25), 0, 0]), R_BAL)
    j1b = -166.0 * back
    seeds_b = [[j1b + a, b_, c_, d_, e_, f_] for a in (0, 8, -8) for b_ in (17, 5, 28) for c_ in (-113, -100, -125) for d_, e_, f_ in ((-21.0 * back, 42, 16.0 * back), (0, 45, 0), (-40.0 * back, 40, 30.0 * back), (0, -94, 163.0 * back), (21.0 * back, -42, 163.0 * back))]
    q_bpre = solve(arm, Tb_pre, seeds_b)
    p_bin = ck.cart_path(arm, q_bpre, Tb_pre, Tb_near, n=10)
    p_bon = ck.cart_path(arm, p_bin[-1], Tb_near, Tb_on, n=6)
    try:                                                                 # 카메라로 밸런서의 휠을 볼 자리: 0.25 m 더 물러남 (가까우면 림이 화면에 꽉 참)
        p_blook = ck.cart_path(arm, q_bpre, Tb_pre, ck.T_from(cb + np.array([max(0.45, hg + 0.25) + 0.25, 0, 0]), R_BAL), n=6)
        if not np.all(np.isfinite(np.array(p_blook, float))) or np.max(np.abs(np.diff(np.array(p_blook, float), axis=0))) > 25.0:
            p_blook = None
    except Exception:  # noqa: BLE001
        p_blook = None
    y_bal = back * (L.BAL_Y - L.BAL_DY)
    sw = lambda j1: np.array([j1, -60.0, -150.0, 0.0, 90.0, 0.0])  # noqa: E731   팔을 접은 자세 (휠 포함 반경 약 0.9 m)
    q_trav = np.array([trav_j1, -40.0, -150.0, -90.0 * back, 90.0, 0.0])
    lo, hi = arm.limits()
    allq = [q for Wd in W for k in ("p_via", "in", "studs", "clear") for q in Wd[k]] + [q for k in PL for q in PL[k]["down"]] + [q_carry] + list(p_bin) + list(p_bon)
    margin_w = min(float(np.min(np.minimum(q - lo, hi - q))) for q in allq)
    if verbose:
        for nm, qs in (("in/studs/clear", [q for Wd in W for k in ("in", "studs", "clear") for q in Wd[k]]), ("changer", PL["ch"]["down"]), ("buffer", PL["buf"]["down"]), ("carry", [q_carry]), ("balancer", list(p_bin) + list(p_bon) + (list(p_blook) if p_blook is not None else []))):
            mm = [np.minimum(q - lo, hi - q) for q in qs]
            j = int(np.argmin([m.min() for m in mm]))
            print("    RS080N margin %-14s %.1f deg (joint %d, q=%s)" % (nm, mm[j].min(), int(np.argmin(mm[j])) + 1, np.round(qs[j]).astype(int).tolist()))
    q_home = q_carry.copy()                                             # 대기 자세: 그리퍼를 아래로 향해 보관대 위에 둔 자세 (바로 집으러 갈 수 있는 자세)
    home_at = lambda j1: np.r_[j1, q_home[1:]]  # noqa: E731
    qtr = PathTrack(q_home, ck.sample)

    def go(t, path, name, w="", v=None):
        dur = max(ck.min_duration(arm, path, S["robot_margin"]), 0.3)
        if v:
            pa, pb = (link_poses(arm, path[0])[6] @ arm.T6_tcp)[:3, 3], (link_poses(arm, path[-1])[6] @ arm.T6_tcp)[:3, 3]
            dur = max(dur, float(np.linalg.norm(pb - pa)) / v * 1.5)
        qtr.run(t, dur, path)
        log("wheel_robot", name, t, t + dur, w)
        return t + dur

    def rail_w(t, y, name, w=""):
        dur = max(abs(y - tr["rail_w"].v) / S["rail_w"] * 1.5, 0.3)
        tr["rail_w"].to(t, dur, y)
        log("wheel_robot", name, t, t + dur, w)
        return t + dur

    def jaw(t, v, name, w=""):
        tr["jaw"].to(t, S["jaw_s"], v)
        log("wheel_robot", name, t, t + S["jaw_s"], w)
        return t + S["jaw_s"]

    def to_hub(t, w, name):
        """지금 자세(주행 자세 또는 그리퍼 아래 대기 자세) -> 휠 앞 (레일 이동과 팔 접기를 같이)"""
        q0 = qtr.q.copy()
        t1 = rail_w(t, stop_r[w], name, w)
        if np.allclose(q0, q_trav):
            t2 = go(t, [q_trav, sw(q_trav[0]), sw(W[w]["q_via"][0]), W[w]["q_via"]], "휠 앞에서 팔 펴기 (접은 채 돌고 나서)", w)
        elif np.allclose(q0, q_home):                                      # 빈 그리퍼: 아래로 향한 채 1축만 돌고 나서 손목을 세움 (접어서 돌면 벌린 손가락이 펜스에 2 cm 까지 다가감)
            t2 = go(t, [q0, home_at(W[w]["q_via"][0]), W[w]["q_via"]], "휠 쪽으로 돌아 그리퍼 세우기", w)
        else:
            t2 = go(t, [q0, sw(q0[0]), sw(W[w]["q_via"][0]), W[w]["q_via"]], "팔 접어 휠 쪽으로 돌기", w)
        tl = max(t1, t2)
        ev(tl + 0.4, "look_wheel", w=w)                                    # 그리퍼 카메라로 휠 촬영 (약 1 m 앞, 정면): 비전 추정값을 TF 와 비교
        log("wheel_robot", "카메라로 휠 확인", tl, tl + 0.8, w)
        t = go(tl + 0.8, W[w]["p_via"], "허브 앞으로 다가감", w, S["v_free"])
        return t

    def take(t, w):
        """휠 앞 -> 잡아서 빼고 -> 눕혀서 '들고 다니는 자세'"""
        Wd = W[w]
        tr["jaw"].to(t, S["jaw_s"], jaw_app)
        t += S["jaw_s"]
        t = go(t, Wd["in"], "휠에 접근", w, S["v_approach"])
        t = jaw(t, jaw_close, "휠 파지 (조 4개)", w)
        ev(t, "grip", w=w)
        t = go(t, Wd["studs"], "스터드에서 빼기", w, S["v_stud"])
        ev(t, "studs_off", w=w)
        t = go(t, Wd["clear"], "뒤로 빼기", w, S["v_carry"])
        t = go(t, Wd["p_via"][::-1], "차에서 더 떨어지기", w, S["v_free"])
        t = go(t, [Wd["q_via"], sw(Wd["q_via"][0]), sw(q_carry[0]), q_carry], "팔 접고 휠 눕혀 들기", w)
        return t

    def put(t, w):
        """'들고 다니는 자세' (휠 앞 정지 위치) -> 세워서 끼우고 -> 놓고 빠짐 -> 그리퍼 아래 대기 자세"""
        Wd = W[w]
        t = go(t, [q_carry, sw(q_carry[0]), sw(Wd["q_via"][0]), Wd["q_via"]], "휠 세워 허브 쪽으로", w)
        t = go(t, Wd["p_via"], "허브 앞으로 다가감", w, S["v_free"])
        t = go(t, Wd["clear"][::-1], "허브에 정렬", w, S["v_carry"])
        ev(t, "studs_on", w=w)
        t = go(t, Wd["studs"][::-1], "스터드에 끼우기", w, S["v_stud"])
        ev(t, "seated", w=w)
        t = jaw(t, jaw_app, "휠 놓기", w)
        ev(t, "ungrip", w=w)
        t = go(t, Wd["in"][::-1], "뒤로 빠지기", w, S["v_approach"])
        t = go(t, Wd["p_via"][::-1], "차에서 더 떨어지기", w, S["v_free"])
        tr["jaw"].to(t, S["jaw_s"], jaw_close)                              # 빈 손으로 움직일 때는 조를 닫아 둠 (덩치를 줄임)
        ev(t + 0.4, "look_seat", w=w)                                       # 끼운 휠을 그리퍼 카메라로 촬영: 구멍 속 스터드 끝 깊이로 잘 걸렸는지 확인
        log("wheel_robot", "카메라로 장착 상태 확인", t, t + 0.8, w)
        t += 0.8
        return t

    def place(t, kind, w):
        """'들고 다니는 자세' (그 자리) -> 내려놓기 -> 그리퍼 아래 대기 자세"""
        p = PL[kind]
        name = {"ch": "탈착기", "buf": "보관대", "out": "반출 컨베이어", "in": "반입 컨베이어"}[kind]
        if kind == "ch":
            t = go(t, [q_carry, p["q_above"]], name + " 위로 팔 내밀기 (개구부)", w)
        elif not np.allclose(p["q_above"], q_carry, atol=1e-3):           # (11/30) 컨베이어 끝이 들고 다니는 자리보다 바깥(-0.55 m)이라 팔을 내밂
            t = go(t, [q_carry, p["q_above"]], name + " 위로 팔 내밀기", w)
        t = go(t, p["down"], name + "에 내려놓기", w, S["v_place"])
        t = jaw(t, jaw_app, "휠 놓기", w)
        ev(t, "rest", w=w, place=kind)
        t = go(t, p["down"][::-1], "위로 빠지기", w, S["v_approach"])
        tr["jaw"].to(t, S["jaw_s"], jaw_close)
        if kind == "ch" or not np.allclose(p["q_above"], q_carry, atol=1e-3):
            t = go(t, [p["q_above"], q_carry], "팔 당기기 (그리퍼 아래 그대로)", w)
        return t

    def pick(t, kind, w):
        p = PL[kind]
        name = {"ch": "탈착기", "buf": "보관대", "out": "반출 컨베이어", "in": "반입 컨베이어"}[kind]
        if kind == "ch":
            t = go(t, [qtr.q.copy(), p["q_above"]], name + " 위로 팔 내밀기 (개구부)", w)
            ev(t + 0.4, "look_changer", w=w)                                # 그리퍼 카메라로 탈착기 위의 휠 촬영 -> 놓인 자리 오차만큼 고쳐 잡음
            log("wheel_robot", "카메라로 탈착기 위 휠 확인", t, t + 0.8, w)
            t += 0.8
        else:
            if not np.allclose(qtr.q, q_carry):
                t = go(t, [qtr.q.copy(), q_carry], "그리퍼 아래로", w)
            if not np.allclose(p["q_above"], q_carry, atol=1e-3):
                t = go(t, [q_carry, p["q_above"]], name + " 위로 팔 내밀기", w)
        if kind == "in":                                                   # v14: 반입 컨베이어 위 새 타이어 휠을 위에서 촬영 -> 자리 + 구멍 각도 (예전 밸런서 촬영 역할)
            ev(t + 0.4, "look_in", w=w)
            log("wheel_robot", "카메라로 반입 컨베이어 위 휠 확인 (자리·구멍 각도)", t, t + 0.8, w)
            t += 0.8
        tr["jaw"].to(t, S["jaw_s"], jaw_app)
        t += S["jaw_s"]
        t = go(t, p["pick"], name + "의 휠에 접근", w, S["v_approach"])
        t = jaw(t, jaw_close, "휠 파지", w)
        ev(t, "grip", w=w)
        t = go(t, p["pick"][::-1], "들어 올리기", w, S["v_place"])
        if kind == "ch" or not np.allclose(p["q_above"], q_carry, atol=1e-3):
            t = go(t, [p["q_above"], q_carry], "팔 당기기", w)
        return t

    def balance(t, w):
        """'들고 다니는 자세' -> 밸런서 축에 끼움 -> 놓고 물러나 회전 측정 대기 -> 다시 잡아 빼서 '들고 다니는 자세'"""
        t = rail_w(t, y_bal, "밸런서 앞으로 주행 (휠 든 채)", w)
        t = go(t, [q_carry, q_bpre], "휠 세워 밸런서 쪽으로", w)
        t = go(t, p_bin, "밸런서 축 앞으로", w, S["v_approach"])
        t = go(t, p_bon, "밸런서 축 끝에 걸치기", w, S["v_stud"])
        ev(t, "bal_on", w=w)
        t = jaw(t, jaw_app, "휠 놓기", w)
        t = go(t, (list(p_bin) + list(p_bon[1:]))[::-1], "뒤로 물러남", w, S["v_approach"])
        t_look = go(t, p_blook, "카메라 거리로 더 물러남", w, S["v_approach"]) if p_blook is not None else t
        ev(t, "bal_push", w=w, dur=S["bal_push_s"])
        log("worker", "휠을 손으로 밀어 넣고 고정", t, t + S["bal_push_s"], w)
        t += S["bal_push_s"]
        ev(t, "bal_spin_start", w=w, dur=S["bal_spin_s"])
        log("balancer", "밸런스 측정 (회전 %.0f r/min)" % S["bal_rpm"], t, t + S["bal_spin_s"], w)
        t += S["bal_spin_s"]
        ev(t, "bal_spin_end", w=w)
        ev(t, "bal_pull", w=w, dur=S["bal_push_s"])
        log("worker", "고정을 풀고 휠을 축 끝으로 당겨 놓음", t, t + S["bal_push_s"], w)
        t = max(t + S["bal_push_s"], t_look)
        ev(t + 0.4, "look_bal", w=w)                                        # 작업자가 당겨 놓은 휠을 그리퍼 카메라로 촬영 -> 위치·구멍 각도 오차만큼 고쳐 잡음
        log("wheel_robot", "카메라로 밸런서의 휠 확인", t, t + 0.8, w)
        t += 0.8
        t = go(t, (list(p_blook[::-1]) + list(p_bin[1:]) if p_blook is not None else list(p_bin)) + list(p_bon[1:]), "밸런서의 휠에 접근", w, S["v_approach"])
        t = jaw(t, jaw_close, "휠 파지", w)
        ev(t, "grip", w=w)
        ev(t + 0.02, "bal_off", w=w)
        t = go(t, p_bon[::-1], "축에서 빼기", w, S["v_stud"])
        t = go(t, p_bin[::-1], "뒤로 빼기", w, S["v_carry"])
        t = go(t, [q_bpre, q_carry], "휠 눕혀 들기", w)
        return t

    def to_park_w(t):
        q0 = qtr.q.copy()
        t2 = t
        if not np.allclose(q0, q_home):
            t2 = go(t, [q0, sw(q0[0]), sw(q_home[0]), q_home], "대기 자세로 (그리퍼 아래로)")
        return rail_w(t2, park_r, "레일 끝으로 대피 (대기 자세 그대로)")

    def tire_change(t, w):
        """v14: 반출 컨베이어 -> 탈착기(타이어 교체) -> 밸런서 -> 반입 컨베이어. 시간은 L.WF (컨트롤러가 같은 값으로 휠을 움직임)"""
        ev(t, "change_start", w=w)
        names = {"cv_out": ("conveyor", "반출 컨베이어로 작업자 쪽 이동"), "to_changer": ("worker", "휠을 탈착기에 올림"), "changer": ("worker", "탈착기: 헌 타이어 빼고 새 타이어 끼움"),
                 "to_balancer": ("worker", "휠을 밸런서 축에 끼움"), "balance": ("balancer", "밸런싱 (회전 측정)"), "to_in": ("worker", "휠을 반입 컨베이어에 올림"), "cv_in": ("conveyor", "반입 컨베이어로 로봇 쪽 이동")}
        t0 = t
        for k, d in L.WF:
            log(names[k][0], names[k][1], t0, t0 + d, w)
            t0 += d
        ev(t0, "change_end", w=w)
        return t0

    # ---------- 너트 로봇
    rad = np.radians
    n_tuck0 = find_tuck(nar)
    fold_at = lambda j1: np.r_[j1, n_tuck0[1:]]  # noqa: E731

    def tuck_j1(direction):
        """접은 팔이 레일을 따라 direction(+1: +y, -1: -y) 쪽을 보게 하는 1축 각도 (차 쪽이나 휠 로봇 쪽으로 튀어나오지 않게)"""
        best = None
        for j1 in (math.radians(90.0), math.radians(-90.0)):
            P = np.array([T[:3, 3] for T in nar.fk(fold_at(j1))[2:]])
            m = float(np.mean(P[:, 1] - nar.T_base[1, 3])) * direction
            if best is None or m > best[0]:
                best = (m, j1)
        return best[1]
    tuck_w = [fold_at(tuck_j1(-sr[w])) for w in range(len(wheels))]       # 그 바퀴에서 멀어지는 쪽으로 접음
    n_tuck = tuck_w[0]
    # 대기 자세: 소켓이 차 쪽(+x)을 보고 허브 높이에 있는 작업 준비 자세. 휠 로봇 반대쪽(앞쪽)으로 비켜 있음
    cand = []
    for sd in [rad([a, b_, c_, 0, e_, 0]) for a in (-90, -45, 45, 90) for b_ in (-30, 20, 50) for c_ in (-120, -60, 60, 120) for e_ in (-60, 60)]:
        try:
            qh = nar.solve(np.array([1.25, -back * L.NOFF, L.N_HOME_Z]), [1, 0, 0], [sd])
        except Exception:
            continue
        zmin = min(float(T[2, 3]) for T in nar.fk(qh)[2:])
        cand.append((round(zmin, 2), float(np.min(np.minimum(qh - nar.lo, nar.hi - qh))), -abs(float(qh[3])) - abs(float(qh[5])), qh))
    n_home = max(cand, key=lambda c: c[:3])[3]                              # 팔꿈치가 위로 가는 해 (아래로 가는 해는 팔이 바닥 가까이 늘어져 보임)
    qn = PathTrack(n_home, ak.sample)
    seeds_n = [rad([a, b, c, 0, e, 0]) for a in (-120, -75, -30, 30, 75, 120) for b in (-30, 20) for c in (-120, -80, 80, 120) for e in (-60, 60)]
    X_near = 0.03                                                          # 스터드·페그 앞 마지막 구간 (천천히)
    NP = {}
    x_trav = L.HEAD_XPRE                                                   # 휠 앞 대기 자리의 소켓 끝 x
    D = [1, 0, 0]
    cam_x, cam_y = L.head_cam_xy()
    head_r = []                                                            # 바퀴별 헤드 축 반지름 (명목: 차 정보의 스터드 반지름. 실행 때는 카메라가 잰 값으로 바뀜)
    # v14: 헤드 중심을 휠 축에 맞추고, 스포크 0 이 스터드 하나를 보게 축 둘레로 돌려 소켓 5개를 스터드 5개에 한꺼번에 맞춤.
    #      72도 대칭이라 어느 스터드를 봐도 되므로 5가지 중 관절 여유가 가장 큰 것을 고름
    for w, wl in enumerate(wheels):
        seat_x = wl["center"][0] + wl["axis_out"][0] * wl["pad1"]          # 너트 자리 (포켓 바닥)
        st = np.array([wl["studs"][k] for k in range(5)], float)
        cyz = st[:, 1:].mean(axis=0)
        cy, cz = cyz[0] - stop_n[w], cyz[1]
        head_r.append(L.head_r(2.0 * float(np.mean(np.hypot(st[:, 1] - cyz[0], st[:, 2] - cyz[1])))))
        tip_seat = np.array([seat_x - 0.005, cy, cz])                       # 너트가 다 조여졌을 때 소켓 끝 평면의 중심
        tip_free = tip_seat - np.array([L.THREAD_LEN, 0, 0])                # 나사가 다 풀렸을 때
        tip_near = tip_seat - np.array([X_near, 0, 0])
        tip_pre = np.array([x_trav, cy, cz])                                # 휠 축 위, 휠 앞
        tip_far = np.array([1.25, cy, cz])                                  # 접은 팔을 펴는 자리 (차체 옆면에서 떨어짐)
        best = None
        for k in range(5):
            up = np.array([0.0, st[k, 1] - cyz[0], st[k, 2] - cyz[1]])
            nar.up = up / np.linalg.norm(up)
            try:
                qk = nar.solve(tip_pre, D, seeds_n)
            except RuntimeError:
                continue
            m = float(np.min(np.minimum(qk - nar.lo, nar.hi - qk)))
            if best is None or m > best[0]:
                best = (m, qk, nar.up.copy())
        if best is None:
            raise RuntimeError("nut robot IK failed at wheel %d (head roll)" % w)
        _, q_pre, up = best
        nar.up = up
        p_app = nar.line(q_pre, tip_pre, tip_far, D, n=8)[::-1]
        q_far = p_app[0]
        # 촬영 자리: 카메라(헤드 축에서 옆으로 떨어져 있음)가 휠 축 위에 오게 헤드를 옆으로 비킴 -> 휠이 화면 가운데, 소켓은 화면 가장자리
        ex = np.cross(up, np.array(D, float))                               # 공구 틀 +X (월드)
        tip_look = tip_far - cam_x * ex - cam_y * up
        p_look = nar.line(q_far, tip_far, tip_look, D, n=6)                 # far -> 촬영 자리
        p_in = nar.line(q_pre, tip_pre, tip_near, D, n=8)
        p_eng = nar.line(p_in[-1], tip_near, tip_seat, D, n=5)
        p_thr = nar.line(p_eng[-1], tip_seat, tip_free, D, n=6)
        p_out = nar.line(p_thr[-1], tip_free, tip_pre, D, n=8)
        p_inf = nar.line(q_pre, tip_pre, tip_free, D, n=8)                  # 조일 때: 너트 5개를 물고 스터드 끝까지
        nar.up = None
        NP[w] = {"pre": q_pre, "far": q_far, "look": p_look[-1], "p_look": p_look, "app": p_app, "in": p_in, "eng": p_eng, "thread": p_thr, "out": p_out, "in_free": p_inf,
                 "up": up, "seat_local": {k: np.array([seat_x, wl["studs"][k][1], wl["studs"][k][2]]) for k in range(5)}}
    # ---------- (12/02) 너트 보관판 (앞·뒤 바퀴를 같이 할 때만 씀): 앞바퀴 너트 5개를 판의 스터드에 조여 두고 뒷바퀴 너트를 풂.
    #   판은 너트 로봇 캐리지에 붙어 같이 움직이므로 로봇 기준 자리가 늘 같음 -> 레일 어디에 서 있든 같은 팔 동작. 헤드는 축을 아래로.
    PLT = {}
    if nW == 2:
        npl = L.NUT_PLATE
        pc = np.array([L.RAIL_X + npl["x"], npl["y"], L.NUT_Z + npl["top_z"]])     # 판 윗면(너트 시트 면) 중심
        Dn = [0, 0, -1]
        pl_seat = pc + np.array([0, 0, 0.005])                              # 다 조였을 때 소켓 끝 평면 (휠과 같은 기준: 시트 면에서 5 mm)
        pl_free, pl_near, pl_pre = pl_seat + np.array([0, 0, L.THREAD_LEN]), pl_seat + np.array([0, 0, X_near]), pc + np.array([0, 0, 0.20])
        seeds_p = [rad([a_, b_, c_, 0, e_, 0]) for a_ in (-135, -90, -45, 45, 90, 135) for b_ in (-30, 0, 30) for c_ in (-120, -90) for e_ in (-90, 90)]
        for ring, (pcd_r, a_off) in enumerate(npl["rings"]):               # 볼트 원 2개: 0 = 바깥(앞바퀴 너트), 1 = 안쪽(뒷바퀴 너트, 36도 돌려 놓음)
            best = None
            for k in range(5):                                             # 스포크 0 이 그 원의 스터드 하나를 보게 (72도 대칭: 5가지 중 관절 여유가 큰 것)
                ang = math.radians(L.HEAD_ANG[k] + a_off)
                nar.up = np.array([math.cos(ang), math.sin(ang), 0.0])
                try:
                    qk = nar.solve(pl_pre, Dn, seeds_p)
                except RuntimeError:
                    continue
                m = float(np.min(np.minimum(qk - nar.lo, nar.hi - qk)))
                if best is None or m > best[0]:
                    best = (m, qk, nar.up.copy())
            if best is None:
                raise RuntimeError("nut robot IK failed at the nut plate (ring %d)" % ring)
            _, q_pp, nar.up = best
            pp_in = nar.line(q_pp, pl_pre, pl_near, Dn, n=8)
            pp_eng = nar.line(pp_in[-1], pl_near, pl_seat, Dn, n=5)
            pp_thr = nar.line(pp_eng[-1], pl_seat, pl_free, Dn, n=6)
            pp_out = nar.line(pp_thr[-1], pl_free, pl_pre, Dn, n=8)
            pp_inf = nar.line(q_pp, pl_pre, pl_free, Dn, n=8)
            nar.up = None
            PLT[ring] = {"pre": q_pp, "in": pp_in, "eng": pp_eng, "thread": pp_thr, "out": pp_out, "in_free": pp_inf, "r": L.head_r(pcd_r)}
    allq_n = [q for d in list(NP.values()) + list(PLT.values()) for key in ("p_look", "app", "in", "eng", "thread", "out", "in_free") if key in d for q in d[key]]
    margin_n = math.degrees(min(float(np.min(np.minimum(q - nar.lo, nar.hi - q))) for q in allq_n))
    tr["head"] = Track(L.HEAD_R0)                                          # 헤드 축 반지름 [m] (대기: 다 벌림)
    dps, dps_search, dps_start, dps_final = S["rpm"] * 6.0, S["rpm_search"] * 6.0, S["rpm_start"] * 6.0, S["rpm_final"] * 6.0

    def ngo(t, path, v=None):
        dur = max(nar.duration(path, 1.5 * S["robot_margin_n"]), 0.3)
        if v:
            pa, pb = nar.tip(path[0])[0], nar.tip(path[-1])[0]
            dur = max(dur, float(np.linalg.norm(pb - pa)) / v * 1.5)
        qn.run(t, dur, path)
        return t + dur

    def nret(t, path, v=None, stops=True):
        """(12/03) 일을 마치고 돌아가는 동작: fold_slow_n 배 느리게.
        stops=True: 경유점마다 속도 0 (팔 접기처럼 몇 점만 있는 관절 경로: 꺾이는 점에서 속도가 튀지 않게)
        stops=False: 촘촘한 직선 경로(빼기 등)는 한 번에 부드럽게, 시간만 늘림"""
        k = float(S.get("fold_slow_n", 1.0))
        segs = list(zip(path[:-1], path[1:])) if stops else [(path[0], path[-1])]
        parts = [[a_, b_] for a_, b_ in zip(path[:-1], path[1:])] if stops else [list(path)]
        for (a_, b_), seg in zip(segs, parts):
            if stops and float(np.max(np.abs(np.asarray(b_) - np.asarray(a_)))) < 1e-6:
                continue
            dur = max(nar.duration(seg, 1.5 * S["robot_margin_n"]), 0.3)
            if v:
                pa, pb = nar.tip(seg[0])[0], nar.tip(seg[-1])[0]
                dur = max(dur, float(np.linalg.norm(pb - pa)) / v * 1.5)
            qn.run(t, dur * k, seg)
            t += dur * k
        return t

    def nconst(t, path, dur):
        qn.run(t, dur, path, ease=False)
        return t + dur

    def rail_n(t, y, name, w=""):
        dur = max(abs(y - tr["rail_n"].v) / S["rail_n"] * 1.5, 0.3)
        tr["rail_n"].to(t, dur, y)
        log("nut_robot", name, t, t + dur, w)
        return t + dur

    def from_tuck(t, d):
        return ngo(t, [qn.q.copy(), fold_at(d["far"][0]), d["far"]])

    def head_set(t, r, w):
        """캠 링을 돌려 코어 5개를 반지름 r 로 (PCD 맞춤)"""
        if abs(tr["head"].v - r) < 1e-6:
            return t
        tr["head"].to(t, L.HEAD["set_s"], r)
        ev(t, "head_set", w=w, r=float(r))
        log("nut_robot", "헤드 PCD 맞춤 (%.1f mm)" % (2000 * r), t, t + L.HEAD["set_s"], w)
        return t + L.HEAD["set_s"]

    def to_look(t, w, kind, name):
        """접은 팔 -> 촬영 자리(카메라가 휠 축 위) -> 촬영 -> 휠 앞 (far). 촬영 뒤에 PCD 를 맞춤"""
        d = NP[w]
        t = ngo(t, [qn.q.copy(), fold_at(d["look"][0]), d["look"]])
        ev(t + 0.4, kind, w=w)
        log("nut_robot", name, t, t + 0.8, w)
        t += 0.8
        t1 = head_set(t, head_r[w], w)                                      # 카메라가 잰 PCD (실행 때) 로 벌림: 팔이 옆으로 옮기는 동안 같이
        t = max(ngo(t, d["p_look"][::-1], S["v_free"]), t1)
        return t

    def unscrew(t, w):
        d = NP[w]
        t0 = t
        t = to_look(t, w, "look_nuts", "카메라로 너트 5개 확인")
        t = ngo(t, d["app"], S["v_free"])
        t = ngo(t, d["in"], S["v_free"])
        t = ngo(t, d["eng"], 0.05)
        for k in range(5):
            ev(t, "nut_engage", w=w, k=k)                                   # 소켓 5개가 너트 5개에 한꺼번에 씌워짐
        spin.set(t, t + S["search_s"], -dps_search)                         # 소켓 육각 맞춤 (5축 동시)
        t += S["search_s"]
        spin.set(t, t + S["breakaway_s"] + S["thread_s"], -dps)             # 풀림 시작 -> 10 바퀴 (15 mm)
        t += S["breakaway_s"]
        t = nconst(t, d["thread"], S["thread_s"])
        for k in range(5):
            ev(t, "nut_free", w=w, k=k)
        t = ngo(t, d["out"], S["v_free"])
        log("nut_robot", "너트 5개 동시 풀기", t0, t, w)
        t0 = t
        t = nret(t, d["app"][::-1], S["v_free"], stops=False)
        t = nret(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        log("nut_robot", "팔 접기 (너트 5개는 소켓에 문 채로)", t0, t, w)
        ev(t, "clamp_off_ready", w=w)
        return t

    def look_hub(t, w):
        """휠을 뺀 허브의 스터드 5개 촬영 -> 재장착·체결은 이 값으로 (너트는 소켓에 문 채)"""
        d = NP[w]
        t = ngo(t, [qn.q.copy(), fold_at(d["look"][0]), d["look"]])
        ev(t + 0.4, "look_hub", w=w)
        log("nut_robot", "카메라로 스터드 확인", t, t + 0.8, w)
        return nret(t + 0.8, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])

    def tighten(t, w):
        d = NP[w]
        t0 = t
        t = to_look(t, w, "look_tighten", "카메라로 끼운 휠 확인 (조이기 직전)")     # 끼운 휠(구멍 속 스터드)을 다시 촬영 -> 체결 위치·헤드 각도를 이 값으로
        t = ngo(t, d["app"], S["v_free"])
        t = ngo(t, d["in_free"], 0.10)
        spin.set(t, t + S["start_s"], dps_start)                            # 첫 나사산 물림 (5축 동시)
        spin.set(t + S["start_s"], t + S["start_s"] + S["thread_s"], dps)   # 조여 들어감
        t = nconst(t, d["thread"][::-1], S["start_s"] + S["thread_s"])
        spin.set(t, t + S["final_s"], dps_final)                            # 최종 조임 (토크 스틱이 117 N·m 근처에서 제한: 모델값)
        t += S["final_s"]
        for k in range(5):
            ev(t, "nut_seat", w=w, k=k)
        t = ngo(t, d["eng"][::-1], 0.10)
        t = ngo(t, d["in"][::-1], S["v_free"])
        log("nut_robot", "너트 5개 동시 조임", t0, t, w)
        t0 = t
        t = nret(t, d["app"][::-1], S["v_free"], stops=False)
        t = nret(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        log("nut_robot", "팔 접기", t0, t, w)
        return t

    def store(t, w, ring):
        """(12/02) 소켓에 문 너트 5개를 보관판 스터드에 조여 둠 (손 조임 정도: 최종 조임 단계 없음) -> 소켓이 비어 다른 바퀴 너트를 풀 수 있음"""
        d = PLT[ring]
        t0 = t
        ev(t, "plate_on", w=w)                                             # 판에서 일하는 동안은 휠 기준 비전 보정을 빼야 함 (판은 로봇에 붙어 있음)
        t = head_set(t, d["r"], w)
        t = ngo(t, [qn.q.copy(), fold_at(d["pre"][0]), d["pre"]])
        t = ngo(t, d["in_free"], 0.10)
        spin.set(t, t + S["start_s"], dps_start)
        spin.set(t + S["start_s"], t + S["start_s"] + S["thread_s"], dps)
        t = nconst(t, d["thread"][::-1], S["start_s"] + S["thread_s"])
        for k in range(5):
            ev(t, "nut_store", w=w, k=k, ring=ring)
        t = ngo(t, d["eng"][::-1], 0.10)
        t = ngo(t, d["in"][::-1], S["v_free"])
        t = nret(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        ev(t, "plate_off", w=w)
        log("nut_robot", "너트 5개를 보관판 %s 원에 조여 둠 (소켓 비움)" % ("바깥", "안쪽")[ring], t0, t, w)
        return t

    def fetch(t, w, ring):
        """(12/02) 보관판의 너트 5개를 다시 풀어 소켓에 묾 (w = 이 너트로 조일 바퀴)"""
        d = PLT[ring]
        t0 = t
        ev(t, "plate_on", w=w)
        t = head_set(t, d["r"], w)
        t = ngo(t, [qn.q.copy(), fold_at(d["pre"][0]), d["pre"]])
        t = ngo(t, d["in"], S["v_free"])
        t = ngo(t, d["eng"], 0.05)
        for k in range(5):
            ev(t, "nut_fetch", w=w, k=k, ring=ring)
        spin.set(t, t + S["search_s"], -dps_search)
        t += S["search_s"]
        spin.set(t, t + S["breakaway_s"] + S["thread_s"], -dps)
        t += S["breakaway_s"]
        t = nconst(t, d["thread"], S["thread_s"])
        t = ngo(t, d["out"], S["v_free"])
        t = nret(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        ev(t, "plate_off", w=w)
        log("nut_robot", "보관판 %s 원의 너트 5개를 다시 묾" % ("바깥", "안쪽")[ring], t0, t, w)
        return t

    # ---------- 순서
    # 구역 나눔: 너트 로봇이 어떤 바퀴의 너트를 만지는 동안 휠 로봇은 그 바퀴에서 벽 쪽으로 1.75 m 떨어져 접힌 채 기다리고,
    # 휠 로봇이 허브 앞에서 일하는 동안 너트 로봇은 팔을 접고 그 바퀴에서 앞쪽으로 1.25 m 떨어져 비켜 선다.
    # 레일 위에서 서로 지나갈 때는 지나가는 쪽 또는 서 있는 쪽 중 하나가 팔을 접고 있다.
    marks = {}
    td = S["fence_s"]
    log("fence", "펜스 펼치기", 0.0, td)
    marks["deployed"] = td
    tn0 = 0.5
    tr0 = jaw(0.5, jaw_app, "조 간격을 타이어 크기에 맞춤", 0)                # 대기 자세(그리퍼 아래) 그대로 주행. 다 벌린 채 접으면 손가락이 펜스에 3 mm 까지 다가감
    # 차량 스캔: 너트 로봇이 대기 자세(소켓과 카메라가 차 옆면을 봄) 그대로 레일을 따라 지나가며 뒤·앞 휠을 촬영 -> 휠의 대략 위치
    ev(max(td, tn0), "scan_start", w=0)
    tN = rail_n(max(td, tn0), stop_n[0], "차 옆을 지나가며 스캔 (카메라로 휠 위치 확인)", 0)
    ev(tN, "scan_end", w=0)
    t_f = ngo(tN, [n_home, fold_at(n_home[0]), n_tuck])
    log("nut_robot", "팔 접기", tN, t_f, 0)
    tN = t_f
    WN = tuple(("앞바퀴", "뒷바퀴")[i] for i in IDX)                       # (12/03) 단계 이름은 실제 바퀴 이름 (뒷바퀴만이면 "뒷바퀴")
    tR = rail_w(max(td, tr0), wait_r[0], "주차 위치에서 %s 뒤 대기 위치로 (대기 자세 그대로)" % WN[0], 0)
    for w in range(nW if nW == 1 else 0):                                  # 앞바퀴만: 소켓이 너트를 문 채로 기다렸다 다시 조임
        if w > 0:
            tN = rail_n(max(tN, tR), stop_n[w], "%s 앞으로 이동" % WN[w], w)
        tN = unscrew(tN, w)                                                # [너트] 5개 동시 풀기 (소켓에 문 채로)
        ev(tN, "clamp_off", w=w)
        tN = rail_n(tN, away_n[w], "비켜 서기", w)
        tR = to_hub(max(tR, tN - 1.0), w, "%s 쪽으로 주행" % WN[w])
        tR = take(tR, w)                                                   # [휠] 탈거 -> 눕혀 들기
        tR = rail_w(tR, y_out, "반출 컨베이어 앞으로 주행 (휠 든 채)", w)
        t_w_gone = tR
        tR = place(tR, "out", w)                                           # [휠] 반출 컨베이어에 올림 -> 1 초 뒤 새 타이어로 반입 컨베이어에 나타남
        c_end = tire_change(tR + 1.0, w)
        marks["removed"] = tR
        tl = rail_n(max(tN, t_w_gone), stop_n[w], "허브 앞으로 이동 (스터드 촬영)", w)     # 휠 로봇이 휠을 들고 떠난 뒤
        tl = look_hub(tl, w)
        tN = rail_n(tl, away_n[w], "비켜 서기", w)
        t_hub_seen = tN
        tR = rail_w(tR, y_in, "반입 컨베이어 앞으로", w)
        if c_end > tR:
            log("wheel_robot", "타이어 교체 대기 (그리퍼 아래 그대로)", tR, c_end, w)
        tR = pick(max(tR, c_end), "in", w)                                 # [휠] 반입 컨베이어의 새 타이어 휠
        tR = rail_w(tR, stop_r[w], "%s로 주행 (휠 든 채)" % WN[w], w)
        tR = put(max(tR, t_hub_seen), w)                                   # [휠] 장착
        tR = go(tR, [qtr.q.copy(), home_at(qtr.q[0]), q_home], "그리퍼 아래로 내리고 돌기", w)
        tR = rail_w(tR, wait_r[w], "%s에서 물러남" % WN[w], w)
        tN = rail_n(max(tN, tR), stop_n[w], "%s 앞으로 이동" % WN[w], w)
        tN = tighten(tN, w)                                                # [너트] 5개 동시 조임
        ev(tN, "clamp_on", w=w)
    if nW == 2:
        # (12/02) 앞·뒤 같이: 작업자가 앞 휠 타이어를 바꾸는 동안 뒷바퀴 너트를 풀고 뒷 휠을 뺌 (v12 순서). 5축 헤드는 너트를 문 채로는 다른 바퀴를 못 푸므로
        #   보관판(볼트 원 2개)에 내려놓음: 앞바퀴 너트 -> 바깥 원, 뒷바퀴 너트 -> 안쪽 원. 각 바퀴는 제 너트로 다시 조임.
        #   판에 놓고 집는 동작은 휠 로봇이 일하는 동안(너트 로봇이 기다리는 시간)에 하므로 전체 시간은 늘지 않음.
        tN = unscrew(tN, 0)                                                # [너트] 앞바퀴 5개 풀기 (소켓에)
        ev(tN, "clamp_off", w=0)
        tN = rail_n(tN, away_n[0], "비켜 서기", 0)
        tR = to_hub(max(tR, tN - 1.0), 0, "앞바퀴 쪽으로 주행")
        tR = take(tR, 0)                                                   # [휠] 앞바퀴 탈거
        tR = rail_w(tR, y_out, "반출 컨베이어 앞으로 주행 (휠 든 채)", 0)
        t_w_gone = tR
        tR = place(tR, "out", 0)
        c_end = {0: tire_change(tR + 1.0, 0)}                              # 작업자: 앞 휠 타이어 교체 시작
        tN = rail_n(max(tN, t_w_gone), stop_n[0], "허브 앞으로 이동 (스터드 촬영)", 0)
        tN = look_hub(tN, 0)                                               # [너트] 앞 허브 스터드 촬영
        tN = store(tN, 0, 0)                                               # [너트] 앞바퀴 너트 -> 보관판 바깥 원
        tN = rail_n(tN, stop_n[1], "뒷바퀴 앞으로 이동", 1)                 # 휠 로봇은 이미 컨베이어 쪽(뒷바퀴보다 벽 쪽)에 있음
        tN = unscrew(tN, 1)                                                # [너트] 뒷바퀴 5개 풀기 (소켓에 문 채로)
        ev(tN, "clamp_off", w=1)
        tN = rail_n(tN, away_n[0], "앞바퀴 앞으로 비켜 서기", 1)            # 두 바퀴 사이가 짧은 차에서도 휠 로봇과 겹치지 않게
        tR = to_hub(max(tR, tN - 1.0), 1, "뒷바퀴 쪽으로 주행")
        tR = take(tR, 1)                                                   # [휠] 뒷바퀴 탈거
        tR = rail_w(tR, y_out, "반출 컨베이어 앞으로 주행 (휠 든 채)", 1)
        t_w_gone1 = tR
        tR = place(tR, "out", 1)                                           # 앞 휠은 이미 작업자 쪽으로 넘어감
        t_rear_out = tR
        marks["removed"] = tR
        tN = rail_n(max(tN, t_w_gone1), stop_n[1], "뒤 허브 앞으로 이동 (스터드 촬영)", 1)
        tN = look_hub(tN, 1)                                               # [너트] 뒤 허브 스터드 촬영
        tN = rail_n(tN, away_n[0], "앞바퀴 앞으로 비켜 서기", 1)
        t_hub_seen = tN
        tN = store(tN, 1, 1)                                               # [너트] 뒷바퀴 너트 -> 보관판 안쪽 원 (휠 로봇이 앞 휠을 가져와 끼우는 동안)
        tN = fetch(tN, 0, 0)                                               # [너트] 앞바퀴 너트를 다시 묾
        tR = rail_w(tR, y_in, "반입 컨베이어 앞으로", 0)
        if c_end[0] > tR:
            log("wheel_robot", "타이어 교체 대기 (그리퍼 아래 그대로)", tR, c_end[0], 0)
        tR = pick(max(tR, c_end[0]), "in", 0)                              # [휠] 새 타이어 앞 휠
        c_end[1] = tire_change(max(t_rear_out + 1.0, tR + 0.5), 1)         # 뒷 휠은 앞 휠을 집은 뒤에 반입 쪽에 오게 (반입 끝에는 한 번에 1개)
        tR = rail_w(tR, stop_r[0], "앞바퀴로 주행 (휠 든 채)", 0)
        tR = put(max(tR, t_hub_seen), 0)                                   # [휠] 앞바퀴 장착
        tR = go(tR, [qtr.q.copy(), sw(qtr.q[0]), sw(q_carry[0]), q_carry], "팔 접고 그리퍼 아래로", 0)
        tR = rail_w(tR, y_in, "반입 컨베이어로 주행", 1)                    # 앞바퀴에서 물러남 -> 너트 로봇이 앞바퀴를 조임
        tN = rail_n(max(tN, tR), stop_n[0], "앞바퀴 앞으로 이동", 0)
        tN = tighten(tN, 0)                                                # [너트] 앞바퀴 조임 (제 너트)
        ev(tN, "clamp_on", w=0)
        tN = fetch(tN, 1, 1)                                               # [너트] 뒷바퀴 너트를 다시 묾 (휠 로봇이 뒷 휠을 끼우는 동안)
        if c_end[1] > tR:
            log("wheel_robot", "타이어 교체 대기 (그리퍼 아래 그대로)", tR, c_end[1], 1)
        tR = pick(max(tR, c_end[1]), "in", 1)                              # [휠] 새 타이어 뒷 휠
        tR = rail_w(tR, stop_r[1], "뒷바퀴로 주행 (휠 든 채)", 1)
        tR = put(tR, 1)                                                    # [휠] 뒷바퀴 장착 (너트 로봇은 앞바퀴 쪽에 있음)
        tR = go(tR, [qtr.q.copy(), home_at(qtr.q[0]), q_home], "그리퍼 아래로 내리고 돌기", 1)
        tR = rail_w(tR, wait_r[1], "뒷바퀴에서 물러남", 1)
        tN = rail_n(max(tN, tR), stop_n[1], "뒷바퀴 앞으로 이동", 1)
        tN = tighten(tN, 1)                                                # [너트] 뒷바퀴 조임 (제 너트)
        ev(tN, "clamp_on", w=1)
    tRp = to_park_w(tR)
    t0 = tN
    tN = rail_n(max(tN, tRp), park_n, "레일 끝으로 대피")
    tn1 = ngo(tN, [qn.q.copy(), fold_at(n_home[0]), n_home])
    log("nut_robot", "대기 자세 (소켓 차 쪽)", tN, tn1)
    tN = tn1
    marks["done"] = t0
    marks["parked"] = max(tN, tRp)
    marks["stowed"] = marks["parked"] + S["fence_s"]
    log("fence", "펜스 걷기", marks["parked"], marks["stowed"])
    marks["end"] = marks["stowed"] + 1.0

    # ---------- 표본
    ts = np.arange(0.0, marks["end"] + 1e-9, 1.0 / HZ)
    out = {"t": ts, "rail_w": [], "q_w": [], "jaw": [], "rail_n": [], "q_n": [], "spin": [], "head": []}
    for t in ts:
        out["rail_w"].append(tr["rail_w"].at(t) - park_r)
        out["q_w"].append(qtr.at(t))
        out["jaw"].append(tr["jaw"].at(t))
        out["rail_n"].append(tr["rail_n"].at(t) - park_n)
        out["q_n"].append(np.degrees(qn.at(t)))
        out["spin"].append(spin.at(t))
        out["head"].append(tr["head"].at(t))
    for k in out:
        out[k] = np.array(out[k], dtype=np.float64)
    events.sort(key=lambda e: e["t"])
    if IDX != list(range(nW)):                                            # (12/03) 바퀴 번호를 목록 순서 -> 실제 바퀴 번호로 (제어기는 corners[w] 로 바퀴를 찾음)
        for e in events:
            if "w" in e:
                e["w"] = IDX[int(e["w"])]
        for s_ in steps:
            if s_["wheel"] != "":
                s_["wheel"] = IDX[int(s_["wheel"])]
    plan = {"side": side, "back": back, "car": info["key"], "n_wheels": n_wheels, "arrays": out, "events": events, "steps": steps, "marks": marks,
            "park_r": park_r, "park_n": park_n, "jaw_app": jaw_app, "jaw_close": jaw_close, "head_r": [float(r) for r in head_r], "head_up": [NP[w]["up"].tolist() for w in range(nW)], "half_w": half_w,
            "seat_local": {"%d_%d" % (IDX[w], k): NP[w]["seat_local"][k] for w in NP for k in range(5)}, "wheel_idx": list(IDX), "margin_w": margin_w, "margin_n": margin_n,
            "n_tuck": np.degrees(n_tuck), "n_home": np.degrees(n_home), "q_home": q_home, "q_trav": q_trav, "bal": {"center": [float(L.BAL_X), float(back * L.BAL_Y), float(L.BAL_Z)], "hang": float(L.BAL_HANG)}, "rest_z": {k: PL[k]["rest_z"] for k in PL}}
    plan["checks"] = run_checks(plan, info, side, arm, nar, tr, qtr, qn, wheels, stop_r)
    if verbose:
        c = plan["checks"]
        print("  %s %s %dw: end %.1f s | margins RS080N %.1f deg RS013N %.1f deg | robot gap %.3f m @%.1f (%s) | car gap robot %.3f @%.1f (%s), nut robot %.3f @%.1f (%s) | fence %d (worst %.3f) | nut self %.3f | wall %.3f (%s)"
              % (info["key"], side, n_wheels, marks["end"], margin_w, margin_n, c["robot_gap"], c["robot_gap_t"], c["robot_gap_parts"], c["car_gap_w"], c["car_gap_w_t"], c["car_gap_w_part"],
                 c["car_gap_n"], c["car_gap_n_t"], c["car_gap_n_part"], c["fence_n"], c["fence_worst"], c["nut_self"], c["wall_gap"], c["wall_gap_part"]))
    return plan


# ----------------------------------------------------------------------------- 검사
def wheel_robot_geom(arm, q, rail_y, jaw, carrying, half_w, tire_r):
    """휠 로봇의 캡슐 목록 [(a, b, r, 이름)] (한쪽 기준 좌표)"""
    off = np.array([0.0, rail_y, 0.0])
    Ts = link_poses(arm, q)
    P = [T[:3, 3] + off for T in Ts]
    caps = [(P[0] + np.array([0, 0, 0.0]), P[0] + np.array([0, 0, 0.75]), 0.30, "base")]
    caps += [(P[i], P[i + 1], 0.16, "link%d" % i) for i in range(1, 6)]
    Tg = Ts[6] @ arm.T6_tool
    Tg[:3, 3] += off
    Tt = Ts[6] @ arm.T6_tcp
    Tt[:3, 3] += off
    caps.append((P[6], Tg[:3, 3], 0.12, "flange"))
    zc = Tg[:3, 2]
    r_arm = b2.R_OPEN + 0.068
    for ang in b2.JAW_ANGLES:                                   # 고정 팔 4개 + 조 4개(손가락)
        u = Tg[:3, 0] * math.cos(math.radians(ang)) + Tg[:3, 1] * math.sin(math.radians(ang))
        caps.append((Tg[:3, 3] + zc * -0.055, Tg[:3, 3] + zc * -0.055 + u * r_arm, 0.045, "gripper_arm"))
        rf = b2.R_OPEN - jaw
        caps.append((Tg[:3, 3] + u * rf + zc * b2.Z_CARR_BOT, Tg[:3, 3] + u * rf + zc * b2.Z_TIP, 0.04, "finger"))
    wheel = []
    if carrying:
        c, n = Tt[:3, 3], Tt[:3, 2]
        e1 = Tt[:3, 0]
        e2 = np.cross(n, e1)
        for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            u = math.cos(a) * e1 + math.sin(a) * e2
            wheel.append((c + u * tire_r + n * half_w, c + u * tire_r - n * half_w, 0.01, "wheel"))
    return caps, wheel


def nut_robot_geom(nar, q, rail_y):
    off = np.array([0.0, rail_y, 0.0])
    Fk = nar.fk(q)
    P = [T[:3, 3] + off for T in Fk]
    tip, _ = nar.tip(q)
    caps = [(P[0], P[0] + np.array([0, 0, 0.50]), 0.18, "n_base")]
    caps += [(P[i], P[i + 1], 0.10, "n_link%d" % i) for i in range(1, 6)]
    z, x, y = Fk[6][:3, 2], Fk[6][:3, 0], Fk[6][:3, 1]
    caps.append((P[6], P[6] + z * 0.30, L.HEAD["plate_r"], "n_tool"))                  # v14 헤드: 레일 판 + 코어 5개 (다 벌린 크기)
    caps.append((P[6] + z * 0.30, tip + off, 0.5 * L.HEAD["pcd_max"] + L.HEAD["socket_r"], "n_socket"))   # 토크 스틱 + 소켓 5개
    cx_, cy_ = L.head_cam_xy()
    side_off = x * cx_ + y * cy_                                           # D455 (헤드 옆, 스포크 사이)
    caps.append((P[6] + side_off + z * 0.04, P[6] + side_off + z * (L.HEAD["cam_z"] + 0.03), 0.07, "n_camera"))
    return caps


def run_checks(plan, info, side, arm, nar, tr, qtr, qn, wheels, stop_r):
    arr, ev, marks = plan["arrays"], plan["events"], plan["marks"]
    body = L.to_local(side, L.body_points(info["key"], info["T_car"], stride=2))
    body = body[body[:, 0] < 2.30]                                          # 로봇 쪽 절반만
    half_w, tire_r = plan["half_w"], wheels[0]["tire_r"]

    def carrying(t):
        st = False
        for e in ev:
            if e["t"] > t:
                break
            if e["kind"] == "studs_off":
                st = True
            elif e["kind"] in ("rest", "studs_on", "bal_on"):
                st = False
            elif e["kind"] == "grip" and any(x["kind"] == "rest" for x in ev if x["t"] < e["t"] and x.get("w") == e.get("w")):
                st = True                                                 # 탈착기·보관대에서 다시 잡음
        return st

    res = {"robot_gap": 9.0, "robot_gap_t": 0.0, "car_gap_w": 9.0, "car_gap_w_t": 0.0, "car_gap_w_part": "", "car_gap_n": 9.0, "car_gap_n_t": 0.0,
           "wall_gap": 9.0, "wall_gap_t": 0.0, "wall_gap_part": "", "fence_n": 0, "fence_worst": 0.0, "nut_self": 9.0, "robot_gap_parts": "", "car_gap_n_part": ""}
    lo_y, hi_y = sorted([plan["back"] * L.OPEN_Y[0], plan["back"] * L.OPEN_Y[1]])
    on_hub_wheel_zone = [wl["center"] for wl in wheels]
    for t in np.arange(0.0, marks["parked"], 0.1):
        i = min(int(round(t * HZ)), len(arr["t"]) - 1)
        q, ry, jw = arr["q_w"][i], arr["rail_w"][i] + plan["park_r"], arr["jaw"][i]
        qn_, rn = np.radians(arr["q_n"][i]), arr["rail_n"][i] + plan["park_n"]
        cw, wheel = wheel_robot_geom(arm, q, ry, jw, carrying(t), half_w, tire_r)
        cn = nut_robot_geom(nar, qn_, rn)
        # 로봇끼리
        for a1, b1, r1, n1 in cw + wheel:
            for a2, b2_, r2, n2 in cn:
                d = seg_dist(a1, b1, a2, b2_) - r1 - r2
                if d < res["robot_gap"]:
                    res["robot_gap"], res["robot_gap_t"], res["robot_gap_parts"] = d, float(t), "%s/%s" % (n1, n2)
        # 차체: 휠 로봇 (조가 타이어를 감싸는 동안의 휠 하우스 근처도 그대로 잼)
        for a1, b1, r1, nm in cw + wheel:
            m = (np.abs(body[:, 1] - 0.5 * (a1[1] + b1[1])) < 1.2)
            if not np.any(m):
                continue
            d = float(np.min(pts_seg_dist(body[m], a1, b1))) - r1
            if d < res["car_gap_w"]:
                res["car_gap_w"], res["car_gap_w_t"], res["car_gap_w_part"] = d, float(t), nm
        for a1, b1, r1, nm in cn:
            m = (np.abs(body[:, 1] - 0.5 * (a1[1] + b1[1])) < 1.2)
            if not np.any(m):
                continue
            d = float(np.min(pts_seg_dist(body[m], a1, b1))) - r1
            if d < res["car_gap_n"]:
                res["car_gap_n"], res["car_gap_n_t"], res["car_gap_n_part"] = d, float(t), nm
        # 뒷벽 (안쪽 면 y = back * (|WALL_Y| - 0.1))
        for a1, b1, r1, nm in cw + wheel + cn:
            for p in (a1, b1):
                d = (abs(L.WALL_Y) - 0.10) - plan["back"] * p[1] - r1
                if d < res["wall_gap"]:
                    res["wall_gap"], res["wall_gap_t"], res["wall_gap_part"] = d, float(t), nm
        # 펜스
        for a1, b1, r1, nm in cw + wheel:
            for p in (a1, b1):
                if p[0] - r1 < L.FENCE_X[0] + 0.03 and not (lo_y <= p[1] <= hi_y):
                    if res["fence_n"] == 0:
                        res["fence_first"] = (float(t), nm, np.round(p, 3).tolist())
                    res["fence_n"] += 1
                    res["fence_worst"] = max(res["fence_worst"], L.FENCE_X[0] + 0.03 - (p[0] - r1))
        res["nut_self"] = min(res["nut_self"], nut_self_gap(nar, qn_ - np.zeros(6)) if True else 9)
    return res


if __name__ == "__main__":
    arm, nar = load_wheel_arm(), load_nut_arm()
    car = sys.argv[1] if len(sys.argv) > 1 else "avante_cn7"
    nw = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    info = L.car_info(car)
    for s in ("L", "R"):
        plan_side(info, s, nw, arm, nar)
