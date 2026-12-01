# -*- coding: utf-8 -*-
"""USD 관절 정보로 만든 직렬 6축 팔의 간단한 기구학 (FK, 감쇠 최소자승 IK, 직선 경로). 더미 애니메이션용.
공구 축 = link6 로컬 +Z (플랜지 법선). 각도는 rad"""
import math

import numpy as np
from pxr import UsdGeom, UsdPhysics

AX = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}


def rot(axis, a):
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s], [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _T(p, q):
    w, (x, y, z) = q.GetReal(), q.GetImaginary()
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = p
    return T


class Chain:
    def __init__(self, stage, root, tool_len, joints=("base_link/joint1", "link1/joint2", "link2/joint3", "link3/joint4", "link4/joint5", "link5/joint6")):
        self.L0, self.L1inv, self.axis, lo, hi, vmax = [], [], [], [], [], []
        for jp in joints:
            prim = stage.GetPrimAtPath(root + "/" + jp)
            j = UsdPhysics.RevoluteJoint(prim)
            self.L0.append(_T(np.array(j.GetLocalPos0Attr().Get()), j.GetLocalRot0Attr().Get()))
            self.L1inv.append(np.linalg.inv(_T(np.array(j.GetLocalPos1Attr().Get()), j.GetLocalRot1Attr().Get())))
            self.axis.append(np.array(AX[j.GetAxisAttr().Get()]))
            lo.append(j.GetLowerLimitAttr().Get())
            hi.append(j.GetUpperLimitAttr().Get())
            v = prim.GetAttribute("physxJoint:maxJointVelocity")
            vmax.append(float(v.Get()) if v and v.Get() is not None else 180.0)
        self.lo, self.hi, self.vmax = np.radians(lo) + 0.02, np.radians(hi) - 0.02, np.radians(vmax)      # vmax = 제조사 최대 속도
        # 에셋에서 base_link 가 로봇 뿌리에 대해 돌아가 있을 수 있음 (RS013N 은 Z 둘레 -90도). 이걸 빼먹으면 실제 로봇과 90도 어긋난다
        self.T_base0 = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(root + "/base_link")).GetLocalTransformation()).T
        self.T_base = self.T_base0.copy()
        self.tool_len = tool_len

    def fk(self, q, with_axes=False):
        """[base, link1..link6] 자세 (4x4)"""
        T, out, ax = self.T_base.copy(), [self.T_base.copy()], []
        for i in range(6):
            Tj = T @ self.L0[i]
            ax.append((Tj[:3, :3] @ self.axis[i], Tj[:3, 3].copy()))
            R = np.eye(4)
            R[:3, :3] = rot(self.axis[i], q[i])
            T = Tj @ R @ self.L1inv[i]
            out.append(T.copy())
        return (out, ax) if with_axes else out

    def tip(self, q):
        T = self.fk(q)[6]
        return T[:3, 3] + T[:3, 2] * self.tool_len, T[:3, 2].copy()

    def ik(self, pos, direction, seed, iters=150):
        """소켓 끝 위치 + 공구 축 방향만 맞춤 (축 둘레 회전은 자유)"""
        q = np.array(seed, float)
        d = np.array(direction, float) / np.linalg.norm(direction)
        for _ in range(iters):
            Ts, ax = self.fk(q, True)
            z = Ts[6][:3, 2]
            p = Ts[6][:3, 3] + z * self.tool_len
            e = np.r_[pos - p, np.cross(z, d)]
            if z @ d < -0.9:
                e[3:] = np.cross(z, d + np.array([0.3, 0.2, 0.1]))
            elif np.linalg.norm(e[:3]) < 2e-5 and np.linalg.norm(e[3:]) < 2e-5:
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

    def solve(self, pos, direction, seeds):
        best = None
        for sd in seeds:
            q, ok = self.ik(pos, direction, sd)
            if ok:
                m = float(np.min(np.minimum(q - self.lo, self.hi - q)))
                if best is None or m > best[1]:
                    best = (q, m)
        if best is None:
            raise RuntimeError("nut robot IK failed at %s" % (np.round(pos, 3),))
        return best[0]

    def solve_near(self, pos, direction, ref, seeds=(), min_margin=0.09):
        """기준 자세 ref 와 가장 가까운 해 (손목이 뒤집힌 해로 튀지 않게). ref 에서 바로 풀리면 그것을 쓴다"""
        best = None
        for sd in [ref] + list(seeds):
            q, ok = self.ik(pos, direction, sd)
            if ok and float(np.min(np.minimum(q - self.lo, self.hi - q))) >= min_margin:
                dist = float(np.max(np.abs(q[:5] - np.asarray(ref)[:5])))
                if best is None or dist < best[1]:
                    best = (q, dist)
                if sd is ref and dist < 0.6:
                    break
        if best is None:
            return self.solve(pos, direction, [ref] + list(seeds))
        return best[0]

    def line(self, q0, p0, p1, direction, n=8):
        path, q = [np.array(q0, float)], np.array(q0, float)
        for k in range(1, n + 1):
            q, ok = self.ik(p0 + (p1 - p0) * k / n, direction, q)
            if not ok:
                raise RuntimeError("nut robot line path failed")
            path.append(q)
        return path

    def duration(self, path, margin=1.5):
        return float(sum(np.max(np.abs(b - a) / self.vmax) for a, b in zip(path[:-1], path[1:])) * margin)


def sample(path, u):
    """경유점 사이를 관절 이동량에 비례한 길이로 보간"""
    if len(path) == 1:
        return path[0]
    seg = np.array([max(float(np.max(np.abs(b - a))), 1e-9) for a, b in zip(path[:-1], path[1:])])
    c = np.r_[0.0, np.cumsum(seg)] / seg.sum()
    u = min(max(u, 0.0), 1.0)
    k = min(int(np.searchsorted(c, u, side="right")) - 1, len(seg) - 1)
    return path[k] + (path[k + 1] - path[k]) * ((u - c[k]) / (c[k + 1] - c[k]))
