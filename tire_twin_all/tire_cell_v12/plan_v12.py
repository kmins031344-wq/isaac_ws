# -*- coding: utf-8 -*-
"""
v12 작업 계획: 차량 x 시나리오(앞바퀴 2개 / 휠 4개) x 좌우 마다 두 로봇의 관절 궤적과 사건(너트·휠 붙임/뗌) 시각을 만든다.

  - 허브·스터드·타이어 반경은 차량 USD 의 TF 에서 읽는다 (v12_layout.car_info). 카메라 비전은 쓰지 않음.
  - 휠 로봇 RS080N + 4조 그리퍼(v7 구조, v12 치수), 너트 로봇 RS013N + QST50-150 (380 r/min, 30~150 N·m)
  - 휠 로봇: 허브 -> (빼서 눕혀 들고) -> 탈착기. 놓은 뒤에는 그리퍼를 아래로 둔 채 그 자리에서 대기(차 쪽으로 돌지 않음).
    휠 4개일 때 탈착기가 교체 중이면 옆 보관대에 두고, 교체가 끝나면 새 타이어 휠을 가져가 장착한 뒤 보관대 휠을 탈착기에 올린다.
  - 검사(계획 단계): 로봇끼리 간섭, 로봇·그리퍼·휠·공구와 차체 충돌체 사이 거리, 펜스 침범, 너트 로봇 공구와 자기 몸
결과는 plans/<차>_<시나리오>.npz (build_v12.py 가 만듦)
"""
import math
import os
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import v12_gripper as vg  # noqa: E402   (b2 를 v12 그리퍼 치수로 맞춤)
import v12_layout as L  # noqa: E402

vg.configure()
b2 = vg.b2
sys.path.insert(0, L.V7)
import cell_kinematics as ck  # noqa: E402
import arm_kin as ak  # noqa: E402

HZ = 60
R_TOOL_X = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=float)     # 그리퍼 축이 +x(차 쪽)를 봄
R_TOOL_DOWN = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], dtype=float)   # 그리퍼 축이 아래를 봄
GRIPPER_XF = Gf.Matrix4d(-2.028159260536455e-7, -1, 0, 0, -1, 2.028159260536455e-7, 0, 0, 0, 0, -1, 0, 0.14999979734420776, 0, 2.794999599456787, 1)
V8 = os.path.join(HERE, "assets")          # 12/01: 통합 (예전 ../tire_cell_v8_dummy)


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
    """RS080N(v7 에셋 그대로) + v12 그리퍼. 로봇 기준: 레일 y=0"""
    st = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    rob = st.DefinePrim("/World/RobotA")
    rob.GetReferences().AddReference(os.path.join(L.V7, "rs080n_pzv160_flat.usda"), "/World/RS080N")
    g = UsdGeom.Xform.Define(st, "/World/RobotA/WheelGripper")
    g.GetPrim().GetReferences().AddReference(os.path.join(HERE, "wheel_gripper_4jaw_v12.usda"))
    g.AddTransformOp().Set(GRIPPER_XF)
    arm = ck.Arm(st, "/World/RobotA", "/World/RobotA/WheelGripper", 1.0)
    off = np.eye(4)
    off[:3, 3] = [L.ROBOT_X, 0.0, L.ROBOT_Z]
    arm.T_base = off @ arm.T_base
    return arm


def load_nut_arm():
    ch = ak.Chain(Usd.Stage.Open(os.path.join(V8, "rs013n_flat.usdc")), "/khi_rs013n", L.TOOL_LEN)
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
    return min(seg_dist(a, b, p, q2) - r - 0.05 for p, q2, r in segs)


def find_tuck(nar):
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
                if nut_self_gap(nar, q) < 0.08:
                    continue
                r, h = float(np.max(np.hypot(P[:, 0], P[:, 1]))), float(P[:, 2].max())
                if best is None or r + 0.25 * h < best[0]:
                    best = (r + 0.25 * h, q)
    return best[1]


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
    wheels = [L.wheel_local(info, side, w) for w in range(n_wheels // 2)]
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
    y_out, y_in = back * L.CV_OUT_D - DY, back * L.CV_IN_D - DY        # v12: 반출 / 반입 컨베이어 안쪽 끝 앞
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
    for kind, (px, top) in (("ch", (L.CH_X, L.CH_TOP)), ("buf", (L.BUF_X, L.BUF_TOP)), ("out", (L.CV_X, L.CV_TOP)), ("in", (L.CV_X, L.CV_TOP))):   # v12: out/in = 보관대와 같은 자세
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
        if kind in ("ch", "out", "in"):                                    # 11/30: 컨베이어 받침이 들고 다니는 자리(x CARRY_X)보다 바깥이라 먼저 그 위로 팔을 내밂
            t = go(t, [q_carry, p["q_above"]], name + " 위로 팔 내밀기", w)
        t = go(t, p["down"], name + "에 내려놓기", w, S["v_place"])
        t = jaw(t, jaw_app, "휠 놓기", w)
        ev(t, "rest", w=w, place=kind)
        t = go(t, p["down"][::-1], "위로 빠지기", w, S["v_approach"])
        tr["jaw"].to(t, S["jaw_s"], jaw_close)
        if kind in ("ch", "out", "in"):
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
            if kind in ("out", "in"):                                      # 11/30: 받침 위로 팔 내밀기 (받침이 들고 다니는 자리보다 바깥)
                t = go(t, [q_carry, p["q_above"]], name + " 위로 팔 내밀기", w)
        if kind == "in":                                                   # v12: 반입 컨베이어 위 새 타이어 휠을 위에서 촬영 -> 자리 + 구멍 각도 (예전 밸런서 촬영 역할)
            ev(t + 0.4, "look_in", w=w)
            log("wheel_robot", "카메라로 반입 컨베이어 위 휠 확인 (자리·구멍 각도)", t, t + 0.8, w)
            t += 0.8
        tr["jaw"].to(t, S["jaw_s"], jaw_app)
        t += S["jaw_s"]
        t = go(t, p["pick"], name + "의 휠에 접근", w, S["v_approach"])
        t = jaw(t, jaw_close, "휠 파지", w)
        ev(t, "grip", w=w)
        t = go(t, p["pick"][::-1], "들어 올리기", w, S["v_place"])
        if kind in ("ch", "out", "in"):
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

    cv_dur = abs(L.CV_X - L.CV_END_OUT) / L.CV_V                     # 11/30: 컨베이어로 받침 <-> 작업자 쪽 끝 이동 시간 (1.5 m / 0.5 m/s = 3 s)

    def worker_a(t_rel, w, t_free):
        """11/30: 반출 컨베이어 이동 -> 작업자가 탈착기로 옮김 -> 타이어 교체 1 s -> 밸런서로 옮김 -> 밸런싱 5 s. 밸런싱이 끝난 시각을 돌려줌.
        t_free: 작업자가 앞 휠 일을 끝내는 시각 (작업자는 한 명)"""
        t = t_rel + 0.3
        ev(t, "cv_out", w=w, dur=cv_dur)
        log("conveyor", "반출 컨베이어로 작업자 쪽 끝까지", t, t + cv_dur, w)
        t = max(t + cv_dur, t_free)
        ev(t, "wk_move", w=w, to="changer", dur=S["wk_hand_s"])
        log("worker", "휠을 탈착기로 옮김", t, t + S["wk_hand_s"], w)
        t += S["wk_hand_s"]
        ev(t, "change_start", w=w)
        ev(t + S["tire_change_s"], "change_end", w=w)
        log("worker", "타이어 교체 (헌 타이어 빼기 -> 새 타이어 끼우기)", t, t + S["tire_change_s"], w)
        t += S["tire_change_s"]
        ev(t, "wk_move", w=w, to="balancer", dur=S["wk_hand_s"])
        log("worker", "휠을 밸런서로 옮김", t, t + S["wk_hand_s"], w)
        t += S["wk_hand_s"]
        ev(t, "wk_bal_start", w=w, dur=S["wk_bal_s"])
        ev(t + S["wk_bal_s"], "wk_bal_end", w=w)
        log("worker", "밸런싱", t, t + S["wk_bal_s"], w)
        return t + S["wk_bal_s"]

    def worker_b(t_ready, w, t_in_free):
        """11/30: 작업자가 반입 컨베이어 바깥 끝에 올림 -> 반입 컨베이어로 받침까지. 받침에 도착한 시각을 돌려줌 (받침에는 한 번에 1개: t_in_free 뒤)"""
        t = max(t_ready, t_in_free - S["wk_hand_s"] - cv_dur)
        ev(t, "wk_move", w=w, to="in_start", dur=S["wk_hand_s"])
        log("worker", "휠을 반입 컨베이어에 올림", t, t + S["wk_hand_s"], w)
        t = max(t + S["wk_hand_s"], t_in_free)
        ev(t, "cv_in", w=w, dur=cv_dur)
        log("conveyor", "반입 컨베이어로 받침까지", t, t + cv_dur, w)
        return t + cv_dur + 0.3

    def tire_change(t_rel, w, t_free=0.0, t_in_free=0.0):
        t_bal = worker_a(t_rel, w, t_free)
        return worker_b(t_bal, w, t_in_free), t_bal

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
            qh = nar.solve(np.array([1.25, -back * L.NOFF, L.BOARD_Z0]), [1, 0, 0], [sd])
        except Exception:
            continue
        zmin = min(float(T[2, 3]) for T in nar.fk(qh)[2:])
        cand.append((round(zmin, 2), float(np.min(np.minimum(qh - nar.lo, nar.hi - qh))), -abs(float(qh[3])) - abs(float(qh[5])), qh))
    n_home = max(cand, key=lambda c: c[:3])[3]                              # 팔꿈치가 위로 가는 해 (아래로 가는 해는 팔이 바닥 가까이 늘어져 보임)
    qn = PathTrack(n_home, ak.sample)
    seeds_n = [rad([a, b, c, 0, e, 0]) for a in (-120, -75, -30, 30, 75, 120) for b in (-30, 20) for c in (-120, -80, 80, 120) for e in (-60, 60)]
    X_off = 0.11
    X_near = 0.03                                                          # 스터드·페그 앞 마지막 구간 (천천히)
    NP, TP = {}, {}
    pegs = L.board_pegs(back)                                              # [열][줄] (x, 로봇 축 기준 y, z). 열 w = 바퀴 w 용
    x_trav = L.BOARD_XTIP - 0.045                                          # 옆으로 옮길 때 소켓 끝 x: 물고 있는 너트가 페그 끝을 스치지 않는 거리
    ref = None
    D = [1, 0, 0]
    for w, wl in enumerate(wheels):
        seat_x = wl["center"][0] + wl["axis_out"][0] * wl["pad1"]          # 너트 자리 (포켓 바닥)
        for k in range(5):
            sy, sz = wl["studs"][k][1] - stop_n[w], wl["studs"][k][2]
            tip_seat = np.array([seat_x - 0.005, sy, sz])                   # 너트가 다 조여졌을 때 소켓 끝
            tip_free = tip_seat - np.array([L.THREAD_LEN, 0, 0])            # 나사가 다 풀렸을 때
            tip_near = tip_seat - np.array([X_near, 0, 0])
            tip_pre = np.array([x_trav, sy, sz])                            # 스터드 축 위, 너트판 페그 끝보다 바깥
            tip_far = np.array([1.25, sy, sz])                              # 접은 팔을 펴는 자리 (차체 옆면에서 떨어짐)
            # 팔꿈치가 편한 해(관절 여유가 가장 큰 해)를 스터드 앞 자세에서 고르고, 거기서 뒤로 빼서 접근 시작 자세를 얻음
            q_pre = nar.solve(tip_pre, D, seeds_n) if ref is None else nar.solve_near(tip_pre, D, ref, seeds_n)
            ref = q_pre if ref is None else ref
            p_app = nar.line(q_pre, tip_pre, tip_far, D, n=8)[::-1]
            q_far = p_app[0]
            p_in = nar.line(q_pre, tip_pre, tip_near, D, n=8)
            p_eng = nar.line(p_in[-1], tip_near, tip_seat, D, n=5)
            p_thr = nar.line(p_eng[-1], tip_seat, tip_free, D, n=6)
            p_out = nar.line(p_thr[-1], tip_free, tip_pre, D, n=8)
            p_inf = nar.line(q_pre, tip_pre, tip_free, D, n=8)              # 조일 때: 너트를 물고 스터드 끝까지
            NP[(w, k)] = {"pre": q_pre, "far": q_far, "app": p_app, "in": p_in, "eng": p_eng, "thread": p_thr, "out": p_out, "in_free": p_inf,
                          "tip_pre": tip_pre, "seat_local": np.array([seat_x, wl["studs"][k][1], sz])}
    for w in range(nW):
        for i, k in enumerate(L.ORDER):
            px, py, pz = pegs[w][i]
            peg_pre, peg_on = np.array([x_trav, py, pz]), np.array([px + L.PEG_ON - 0.005, py, pz])
            d = NP[(w, k)]
            to_peg = nar.line(d["pre"], d["tip_pre"], peg_pre, D, n=10)     # 스터드 앞 -> 페그 앞 (옆으로만 이동, 소켓 방향 그대로)
            on = nar.line(to_peg[-1], peg_pre, peg_on, D, n=5)
            nxt = NP[(w, L.ORDER[i + 1])] if i + 1 < 5 else None
            to_next = nar.line(to_peg[-1], peg_pre, nxt["tip_pre"], D, n=10) if nxt else None
            TP[(w, i)] = {"q": to_peg[-1], "to_peg": to_peg, "on": on, "to_next": to_next}
    allq_n = [q for d in NP.values() for key in ("app", "in", "eng", "thread", "out", "in_free") for q in d[key]] + \
             [q for d in TP.values() for key in ("to_peg", "on", "to_next") if d[key] is not None for q in d[key]]
    margin_n = math.degrees(min(float(np.min(np.minimum(q - nar.lo, nar.hi - q))) for q in allq_n))
    dps, dps_search, dps_start, dps_final = S["rpm"] * 6.0, S["rpm_search"] * 6.0, S["rpm_start"] * 6.0, S["rpm_final"] * 6.0

    def ngo(t, path, v=None):
        dur = max(nar.duration(path, 1.5 * S["robot_margin_n"]), 0.3)
        if v:
            pa, pb = nar.tip(path[0])[0], nar.tip(path[-1])[0]
            dur = max(dur, float(np.linalg.norm(pb - pa)) / v * 1.5)
        qn.run(t, dur, path)
        return t + dur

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

    def unscrew(t, w):
        for i, k in enumerate(L.ORDER):
            d, tp = NP[(w, k)], TP[(w, i)]
            t0 = t
            if i == 0:
                t = from_tuck(t, d)
                ev(t + 0.4, "look_nuts", w=w)                              # 너트 러너 카메라로 너트 5개 촬영
                t = ngo(t + 0.8, d["app"], S["v_free"])
            t = ngo(t, d["in"], S["v_free"])
            t = ngo(t, d["eng"], 0.05)
            ev(t, "nut_engage", w=w, k=k)
            spin.set(t, t + S["search_s"], -dps_search)                     # 소켓 육각 맞춤
            t += S["search_s"]
            spin.set(t, t + S["breakaway_s"] + S["thread_s"], -dps)         # 풀림 시작 -> 380 r/min 으로 10 바퀴 (15 mm)
            t += S["breakaway_s"]
            t = nconst(t, d["thread"], S["thread_s"])
            ev(t, "nut_free", w=w, k=k)
            t = ngo(t, d["out"], S["v_free"])
            log("nut_robot", "너트 풀기", t0, t, w)
            t0 = t
            t = ngo(t, tp["to_peg"], S["v_free"])
            t = ngo(t, tp["on"], 0.05)
            t += S["peg_s"]
            ev(t, "nut_on_tray", w=w, k=k, peg=i)
            t = ngo(t, tp["on"][::-1], 0.10)
            if tp["to_next"] is not None:
                t = ngo(t, tp["to_next"], S["v_free"])
            log("nut_robot", "너트판에 보관", t0, t, w)
        t0 = t
        last = NP[(w, L.ORDER[-1])]
        t = ngo(t, [qn.q.copy(), last["far"]], S["v_free"])
        t = ngo(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        log("nut_robot", "팔 접기", t0, t, w)
        ev(t, "clamp_off_ready", w=w)
        return t

    def tighten(t, w):
        for i, k in enumerate(L.ORDER):
            d, tp = NP[(w, k)], TP[(w, i)]
            t0 = t
            if i == 0:
                t = from_tuck(t, d)
                ev(t + 0.4, "look_tighten", w=w)                           # 조이기 직전: 끼운 휠(구멍 속 스터드)을 너트 러너 카메라로 다시 촬영 -> 체결 위치를 이 값으로
                log("nut_robot", "카메라로 끼운 휠 확인 (조이기 직전)", t, t + 0.8, w)
                t = ngo(t + 0.8, d["app"], S["v_free"])
                t = ngo(t, tp["to_peg"], S["v_free"])
            else:
                t = ngo(t, nar.line(qn.q.copy(), nar.tip(qn.q)[0], nar.tip(tp["q"])[0], D, n=8), S["v_free"])   # 앞 스터드 앞 -> 이번 페그 앞
            t = ngo(t, tp["on"], 0.05)
            ev(t, "nut_pick_tray", w=w, k=k, peg=i)
            t += S["peg_s"]
            t = ngo(t, tp["on"][::-1], 0.10)
            log("nut_robot", "너트판에서 너트 회수", t0, t, w)
            t0 = t
            t = ngo(t, tp["to_peg"][::-1], S["v_free"])
            t = ngo(t, d["in_free"], 0.10)
            spin.set(t, t + S["start_s"], dps_start)                        # 첫 나사산 물림 (60 r/min)
            spin.set(t + S["start_s"], t + S["start_s"] + S["thread_s"], dps)   # 380 r/min 으로 조여 들어감
            t = nconst(t, d["thread"][::-1], S["start_s"] + S["thread_s"])
            spin.set(t, t + S["final_s"], dps_final)                        # 최종 조임 (30 r/min, 목표 토크까지)
            t += S["final_s"]
            ev(t, "nut_seat", w=w, k=k)
            t = ngo(t, d["eng"][::-1], 0.10)
            t = ngo(t, d["in"][::-1], S["v_free"])
            log("nut_robot", "너트 조임", t0, t, w)
        t0 = t
        last = NP[(w, L.ORDER[-1])]
        t = ngo(t, [qn.q.copy(), last["far"]], S["v_free"])
        t = ngo(t, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[w]])
        log("nut_robot", "팔 접기", t0, t, w)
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
    tR = rail_w(max(td, tr0), wait_r[0], "주차 위치에서 앞바퀴 뒤 대기 위치로 (대기 자세 그대로)", 0)
    tN = unscrew(tN, 0)                                                    # [너트] 앞바퀴 5개 풀기 -> 트레이
    ev(tN, "clamp_off", w=0)
    tN = rail_n(tN, away_n[0], "비켜 서기", 0)
    tR = to_hub(max(tR, tN - 1.0), 0, "앞바퀴 쪽으로 주행")
    tR = take(tR, 0)                                                       # [휠] 앞바퀴 탈거 -> 눕혀 들기
    tR = rail_w(tR, y_out, "반출 컨베이어 앞으로 주행 (휠 든 채)", 0)
    t_w_at_changer = tR
    tR = place(tR, "out", 0)                                               # [휠] v12: 반출 컨베이어에 올림 -> 1 초 뒤 새 타이어로 반입 컨베이어에 나타남
    c_end0, t_bal0 = tire_change(tR, 0)                                    # 11/30: 컨베이어 이동 + 작업자 교체 1 s + 밸런싱 5 s
    c_end = {0: c_end0}
    if nW == 2:
        tN = rail_n(max(tN, t_w_at_changer), stop_n[1], "뒷바퀴 앞으로 이동", 1)   # 휠 로봇이 뒷바퀴 구역을 지나간 뒤
        tN = unscrew(tN, 1)                                                # [너트] 뒷바퀴 5개 풀기
        ev(tN, "clamp_off", w=1)
        tN = rail_n(tN, away_n[0], "앞바퀴 앞으로 비켜 서기", 1)            # 두 바퀴 사이가 짧은 차(2.7 m)에서도 앞바퀴 작업과 겹치지 않게
        tR = to_hub(max(tR, tN - 1.0), 1, "뒷바퀴 뒤로 주행 (팔 접고 돌기)")
        tR = take(tR, 1)                                                   # [휠] 뒷바퀴 탈거
        tR = rail_w(tR, y_out, "반출 컨베이어 앞으로 주행 (휠 든 채)", 1)
        tR = place(tR, "out", 1)                                           # [휠] v12: 뒷바퀴도 반출 컨베이어로 (앞바퀴는 이미 반입 쪽으로 넘어감)
        t_rear_out = tR
        t_bal1 = worker_a(t_rear_out, 1, t_bal0 + S["wk_hand_s"])          # 11/30: 작업자는 앞바퀴 휠을 반입 컨베이어에 올린 뒤에 뒷바퀴 일을 함
    marks["removed"] = tR
    t_hub_seen = 0.0
    if nW == 1:                                                            # [너트] 휠을 뺀 허브의 스터드 5개를 너트 러너 카메라로 촬영 -> 재장착·체결은 이 값으로
        d0 = NP[(0, L.ORDER[0])]
        tl = rail_n(max(tN, tR), stop_n[0], "허브 앞으로 이동 (스터드 촬영)", 0)
        tl = ngo(tl, [qn.q.copy(), fold_at(d0["far"][0]), d0["far"]])
        ev(tl + 0.4, "look_hub", w=0)
        log("nut_robot", "카메라로 스터드 확인", tl, tl + 0.8, 0)
        tl = ngo(tl + 0.8, [qn.q.copy(), fold_at(qn.q[0]), tuck_w[0]])
        tN = rail_n(tl, away_n[0], "비켜 서기", 0)
        t_hub_seen = tN
    tR = rail_w(tR, y_in, "반입 컨베이어 앞으로", 0)
    if c_end[0] > tR:
        log("wheel_robot", "타이어 교체 대기 (그리퍼 아래 그대로)", tR, c_end[0], 0)
    tR = pick(max(tR, c_end[0]), "in", 0)                                  # [휠] v12: 반입 컨베이어의 새 타이어 앞바퀴 (밸런서는 작업자 쪽에서 끝남)
    if nW == 2:                                                            # 뒷바퀴는 앞바퀴를 집은 뒤에 반입 쪽에 나타나게 (반입 끝에는 한 번에 1개)
        c_end[1] = worker_b(t_bal1, 1, tR + 0.5)                          # 11/30: 앞바퀴를 집은 뒤에 반입 컨베이어로 보냄
    tR = rail_w(tR, stop_r[0], "앞바퀴로 주행 (휠 든 채)", 0)
    tR = put(max(tR, t_hub_seen), 0)                                       # [휠] 앞바퀴 장착
    if nW == 2:
        tR = go(tR, [qtr.q.copy(), sw(qtr.q[0]), sw(q_carry[0]), q_carry], "팔 접고 그리퍼 아래로", 0)
        t_front_clear = rail_w(tR, y_in, "반입 컨베이어로 주행", 1)        # v12: 앞바퀴에서 물러나 반입 쪽으로 (너트 로봇이 앞바퀴를 조임)
        tR = t_front_clear
    else:
        tR = go(tR, [qtr.q.copy(), home_at(qtr.q[0]), q_home], "그리퍼 아래로 내리고 돌기", 0)
        t_front_clear = rail_w(tR, wait_r[0], "앞바퀴에서 물러남", 0)
        tR = t_front_clear
    tN = rail_n(max(tN, t_front_clear), stop_n[0], "앞바퀴 앞으로 이동", 0)
    tN = tighten(tN, 0)                                                    # [너트] 앞바퀴 5개 조임
    ev(tN, "clamp_on", w=0)
    if nW == 2:
        if c_end[1] > tR:
            log("wheel_robot", "타이어 교체 대기 (그리퍼 아래 그대로)", tR, c_end[1], 1)
        tR = pick(max(tR, c_end[1]), "in", 1)                              # [휠] v12: 반입 컨베이어의 새 타이어 뒷바퀴
        tR = rail_w(tR, stop_r[1], "뒷바퀴로 주행 (휠 든 채)", 1)
        tR = put(tR, 1)                                                    # [휠] 뒷바퀴 장착 (너트 로봇은 앞바퀴에 있음)
        tR = go(tR, [qtr.q.copy(), home_at(qtr.q[0]), q_home], "그리퍼 아래로 내리고 돌기", 1)
        tR = rail_w(tR, wait_r[1], "뒷바퀴에서 물러남", 1)
        tN = rail_n(max(tN, tR), stop_n[1], "뒷바퀴 앞으로 이동", 1)
        tN = tighten(tN, 1)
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
    out = {"t": ts, "rail_w": [], "q_w": [], "jaw": [], "rail_n": [], "q_n": [], "spin": []}
    for t in ts:
        out["rail_w"].append(tr["rail_w"].at(t) - park_r)
        out["q_w"].append(qtr.at(t))
        out["jaw"].append(tr["jaw"].at(t))
        out["rail_n"].append(tr["rail_n"].at(t) - park_n)
        out["q_n"].append(np.degrees(qn.at(t)))
        out["spin"].append(spin.at(t))
    for k in out:
        out[k] = np.array(out[k], dtype=np.float64)
    events.sort(key=lambda e: e["t"])
    plan = {"side": side, "back": back, "car": info["key"], "n_wheels": n_wheels, "arrays": out, "events": events, "steps": steps, "marks": marks,
            "park_r": park_r, "park_n": park_n, "jaw_app": jaw_app, "jaw_close": jaw_close, "pegs": pegs, "half_w": half_w,
            "seat_local": {"%d_%d" % key: NP[key]["seat_local"] for key in NP}, "margin_w": margin_w, "margin_n": margin_n,
            "n_tuck": np.degrees(n_tuck), "n_home": np.degrees(n_home), "q_home": q_home, "q_trav": q_trav, "bal": {"center": [float(L.BAL_X), float(back * L.BAL_Y), float(L.BAL_Z)], "hang": float(L.BAL_HANG)}, "rest_z": {k: PL[k]["rest_z"] for k in PL}}
    plan["checks"] = run_checks(plan, info, side, arm, nar, tr, qtr, qn, wheels, stop_r)
    if verbose:
        c = plan["checks"]
        print("  %s %s %dw: end %.1f s | margins RS080N %.1f deg RS013N %.1f deg | robot gap %.3f m @%.1f (%s) | car gap robot %.3f @%.1f (%s), nut robot %.3f @%.1f (%s) | fence %d (worst %.3f) | nut self %.3f | tray %.3f @%.1f (%s) | wall %.3f (%s) | board-car %.3f"
              % (info["key"], side, n_wheels, marks["end"], margin_w, margin_n, c["robot_gap"], c["robot_gap_t"], c["robot_gap_parts"], c["car_gap_w"], c["car_gap_w_t"], c["car_gap_w_part"],
                 c["car_gap_n"], c["car_gap_n_t"], c["car_gap_n_part"], c["fence_n"], c["fence_worst"], c["nut_self"], c["tray_gap"], c["tray_gap_t"], c["tray_gap_part"], c["wall_gap"], c["wall_gap_part"], c["board_car"]))
        print("    wheel-robot self gap %.3f m @%.1f (%s) | conveyor gap %.3f m @%.1f (%s)" % (c["w_self"], c["w_self_t"], c["w_self_part"], c["cv_gap"], c["cv_gap_t"], c["cv_gap_part"]))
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
    caps.append((P[6], tip + off, 0.045, "n_tool"))
    side_off = Fk[6][:3, 0] * 0.075                                       # D455 (공구 옆)
    caps.append((P[6] + side_off, P[6] + side_off + Fk[6][:3, 2] * 0.06, 0.07, "n_camera"))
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
           "wall_gap": 9.0, "wall_gap_t": 0.0, "wall_gap_part": "", "board_car": 9.0, "board_car_t": 0.0, "tray_gap": 9.0, "tray_gap_t": 0.0, "tray_gap_part": "", "fence_n": 0, "fence_worst": 0.0, "nut_self": 9.0, "robot_gap_parts": "", "car_gap_n_part": "",
           "w_self": 9.0, "w_self_t": 0.0, "w_self_part": "", "cv_gap": 9.0, "cv_gap_t": 0.0, "cv_gap_part": ""}   # 11/30: 휠 로봇 그리퍼·휠 <-> 자기 몸체, 로봇 <-> 컨베이어
    cv_boxes = L.conveyor_boxes(plan["back"])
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
        # 11/30: 휠 로봇 자기 몸체 (그리퍼·조·든 휠 <-> 베이스·1·2 링크)
        for a1, b1, r1, n1 in [c_ for c_ in cw if c_[3] in ("gripper_arm", "finger", "flange")] + wheel:
            for a2, b2_, r2, n2 in [c_ for c_ in cw if c_[3] in ("base", "link1", "link2")]:
                d = seg_dist(a1, b1, a2, b2_) - r1 - r2
                if d < res["w_self"]:
                    res["w_self"], res["w_self_t"], res["w_self_part"] = d, float(t), "%s/%s" % (n1, n2)
        # 11/30: 컨베이어 (옆 프레임, 롤러) <-> 휠 로봇 전체와 든 휠, 너트 로봇. 든 휠이 롤러에 얹히는 것은 일부러 가는 곳이라 뺌
        for a1, b1, r1, nm in cw + wheel + cn:
            for c, h, cnm in cv_boxes:
                if nm == "wheel" and cnm == "cv_roller":
                    continue
                c, h = np.array(c), np.array(h)
                for s_ in np.linspace(0, 1, 9):
                    pp = a1 + (b1 - a1) * s_
                    if cnm == "cv_roller":                        # 롤러는 y 축 원기둥: xz 반지름 방향 + 길이 방향
                        dd = np.array([math.hypot(pp[0] - c[0], pp[2] - c[2]) - h[0], abs(pp[1] - c[1]) - h[1]])
                    else:
                        dd = np.abs(pp - c) - h
                    d = float(np.linalg.norm(np.maximum(dd, 0)) + min(dd.max(), 0)) - r1
                    if d < res["cv_gap"]:
                        res["cv_gap"], res["cv_gap_t"], res["cv_gap_part"] = d, float(t), "%s/%s" % (nm, cnm)
        # 너트판(판·기둥·받침 팔): 너트 로봇 팔과 휠 로봇. 소켓이 페그 앞에 와 있을 때의 공구는 뺌 (일부러 가는 곳)
        boxes = L.tray_boxes(plan["back"], rn)
        pc, ph = boxes[0]
        tipn, tdir = nar.tip(qn_)
        tipn = tipn + np.array([0.0, rn, 0.0])
        on_peg = any(math.hypot(tipn[1] - (rn + py), tipn[2] - pz) < 0.006 for col in L.board_pegs(plan["back"]) for (_px, py, pz) in col)
        parts = []
        for a1, b1, r1, nm in cn + cw + wheel:
            if nm in ("n_base", "n_link1"):
                continue
            if nm == "n_tool":                                   # 공구 몸통(굵음)과 소켓(가늠, 물고 있는 너트 포함)을 나눠서 잼
                ax = (b1 - a1) / max(np.linalg.norm(b1 - a1), 1e-9)
                parts.append((a1, tipn - tdir * 0.10, r1, "n_tool"))
                if not on_peg:                                   # 페그 축 위에 있을 때의 소켓은 일부러 들어가는 것
                    parts.append((tipn - tdir * 0.10, tipn + tdir * 0.009, 0.016, "n_socket"))
                continue
            parts.append((a1, b1, r1, nm))
        for a1, b1, r1, nm in parts:
            for c, h in boxes:
                for s_ in np.linspace(0, 1, 9):
                    dd = np.abs(a1 + (b1 - a1) * s_ - c) - h
                    d = float(np.linalg.norm(np.maximum(dd, 0)) + min(dd.max(), 0)) - r1
                    if d < res["tray_gap"]:
                        res["tray_gap"], res["tray_gap_t"], res["tray_gap_part"] = d, float(t), nm
        # 너트판과 차체
        m = np.abs(body[:, 1] - pc[1]) < 0.6
        if np.any(m):
            for c, h in boxes:
                dd = np.abs(body[m] - c) - h
                d = float(np.min(np.linalg.norm(np.maximum(dd, 0), axis=1) + np.minimum(dd.max(axis=1), 0)))
                if d < res["board_car"]:
                    res["board_car"], res["board_car_t"] = d, float(t)
        res["nut_self"] = min(res["nut_self"], nut_self_gap(nar, qn_ - np.zeros(6)) if True else 9)
    return res


if __name__ == "__main__":
    arm, nar = load_wheel_arm(), load_nut_arm()
    car = sys.argv[1] if len(sys.argv) > 1 else "avante_cn7"
    nw = int(sys.argv[2]) if len(sys.argv) > 2 else 2
    info = L.car_info(car)
    for s in ("L", "R"):
        plan_side(info, s, nw, arm, nar)
