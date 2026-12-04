# -*- coding: utf-8 -*-
"""
v14 비전: D455 컬러 + 깊이 한 장으로 휠 자세와 너트 5개 위치를 구한다 (OpenCV 형상 + 깊이, 학습 없음).

  1) 깊이 -> 카메라 좌표 점
  2) 휠 앞면: 림(밝은 금속)과 타이어(검정) 경계 원을 찾고, 그 안쪽 점들로 평면을 맞춤 -> 휠 축 방향
  3) 평면에서 벗어난 깊이(포켓: 휠 중앙 면보다 깊음)로 너트 포켓 5개를 찾음 -> PCD 114.3 원 맞춤 -> 휠 중심, 허브 회전각
  4) 결과를 월드 좌표로 바꿔 TF 정답과 비교

좌표: OpenCV 카메라 (x 오른쪽, y 아래, z 앞). T_wc = 카메라 -> 월드 4x4.
Isaac Sim 없이도 돈다 (numpy + cv2). 캡처는 vision_capture.py.
"""
import math
import os

import cv2
import numpy as np

# 맞춤 방식: "ransac" (기본, 현재 방식) | "ls" (RANSAC 적용 전 비교용: 이상치를 거르지 않고 모든 후보 점에 최소제곱)
#   환경 변수 V14_FIT=ls 로 PC1(Isaac)·PC2(비전 노드) 어디서든 바꿀 수 있음. 코드에서는 set_fit("ls")
FIT = os.environ.get("V14_FIT", "ransac").lower()
# 정렬 과정 기록: 리스트를 넣으면 맞춤 단계마다 dict 를 붙임 (compare_fit.py 가 그래프로 씀). None 이면 기록 안 함
TRACE = None


def set_fit(mode):
    global FIT
    FIT = str(mode).lower()


def _trace(stage, mode, n_pts, inl, resid, curve=None, tol=None):
    if TRACE is None:
        return
    resid = np.abs(np.asarray(resid, float))
    inl = np.asarray(inl, bool)
    k = np.linspace(0, len(resid) - 1, min(len(resid), 4000)).astype(int) if len(resid) else np.zeros(0, int)
    TRACE.append({"stage": stage, "mode": mode, "n_pts": int(n_pts), "inlier_ratio": float(inl.mean()) if len(inl) else 0.0, "tol": tol,
                  "resid": resid[k], "inl": inl[k], "curve": None if curve is None else np.asarray(curve, float)})

PCD_R = 0.05715            # 5x114.3
POCKET_R = 0.017
USD_TO_CV = np.diag([1.0, -1.0, -1.0, 1.0])      # USD 카메라(-z 앞, +y 위) -> OpenCV 카메라


def intrinsics(width, height, focal_mm=1.93, h_aperture_mm=3.896):
    f = width * focal_mm / h_aperture_mm          # RTX 는 가로 조리개만 쓰고 세로는 화면비로 정함 -> 정사각 화소
    return np.array([[f, 0, width / 2.0], [0, f, height / 2.0], [0, 0, 1.0]])


def backproject(depth, K):
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    z = depth.astype(np.float64)
    return np.dstack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z])


def project(P, K):
    P = np.atleast_2d(P)
    return np.stack([K[0, 0] * P[:, 0] / P[:, 2] + K[0, 2], K[1, 1] * P[:, 1] / P[:, 2] + K[1, 2]], axis=1)


def add_depth_noise(depth, rng, scale=1.0):
    """D455 깊이 잡음 모형: 표준편차 = 0.002 * z^2 [m] (1 m 에서 2 mm, 제조사 사양 2 % @ 4 m 와 같은 꼴) + 가장자리 빠짐 없음"""
    return depth + rng.normal(0.0, 1.0, depth.shape) * 0.002 * scale * depth ** 2


def fit_plane(P, iters=200, tol=0.004, rng=None, stage="plane"):
    """RANSAC 평면: (법선 n, 평면 위 점 c). n 은 카메라 쪽(-z)을 보게.  FIT == "ls" 이면 모든 점에 최소제곱(SVD) 한 번"""
    rng = rng or np.random.default_rng(0)
    best, bi = None, 0
    n_pts = len(P)
    if FIT == "ls":
        c = P.mean(axis=0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        n = vt[2] if vt[2][2] <= 0 else -vt[2]
        r = (P - c) @ n
        _trace(stage, "ls", n_pts, np.abs(r) < tol, r, tol=tol)
        return n, c, float(np.mean(np.abs(r) < tol))
    curve = []
    for _ in range(iters):
        a, b, c = P[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(b - a, c - a)
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n /= ln
        k = int(np.sum(np.abs((P - a) @ n) < tol))
        if k > bi:
            bi, best = k, (n, a)
        curve.append(bi / float(n_pts))
    n, a = best
    inl = P[np.abs((P - a) @ n) < tol]
    c = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - c, full_matrices=False)
    n = vt[2]
    if n[2] > 0:
        n = -n
    if TRACE is not None:
        r = (P - c) @ n
        _trace(stage, "ransac", n_pts, np.abs((P - a) @ best[0]) < tol, r, curve, tol)
    return n, c, len(inl) / float(n_pts)


def fit_circle_2d(xy):
    """대수 원 맞춤 (Kasa) -> (cx, cy, r)"""
    A = np.c_[2 * xy[:, 0], 2 * xy[:, 1], np.ones(len(xy))]
    b = (xy ** 2).sum(axis=1)
    s, *_ = np.linalg.lstsq(A, b, rcond=None)
    return s[0], s[1], math.sqrt(max(s[2] + s[0] ** 2 + s[1] ** 2, 0.0))


def ransac_circle(xy, iters=300, tol=0.004, rng=None, r_range=(0.15, 0.30), stage="circle"):
    """RANSAC 원 (평면 위 2D 점). FIT == "ls" 이면 모든 점에 대수 원 맞춤 한 번"""
    rng = rng or np.random.default_rng(0)
    best, bi = None, 0
    if FIT == "ls":
        cx, cy, r = fit_circle_2d(xy)
        res = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - r
        _trace(stage, "ls", len(xy), np.abs(res) < tol, res, tol=tol)
        return cx, cy, r, float(np.mean(np.abs(res) < tol))
    curve = []
    for _ in range(iters):
        try:
            cx, cy, r = fit_circle_2d(xy[rng.choice(len(xy), 3, replace=False)])
        except Exception:
            continue
        if not (r_range[0] < r < r_range[1]):
            continue
        k = int(np.sum(np.abs(np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - r) < tol))
        if k > bi:
            bi, best = k, (cx, cy, r)
        curve.append(bi / float(len(xy)))
    if best is None:
        return None
    cx, cy, r = best
    inl = np.abs(np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - r) < tol
    cx, cy, r = fit_circle_2d(xy[inl])
    if TRACE is not None:
        _trace(stage, "ransac", len(xy), inl, np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) - r, curve, tol)
    return cx, cy, r, float(inl.mean())


def plane_basis(n):
    """평면 위 직교 축 (e1, e2): e2 가 되도록 카메라 아래(+y) 방향"""
    e2 = np.array([0.0, 1.0, 0.0]) - n[1] * n
    e2 /= np.linalg.norm(e2)
    e1 = np.cross(e2, n)
    return e1, e2


def detect_wheel(rgb, depth, K, z_range=(0.25, 1.8), debug=None):
    """휠 한 개가 화면 가운데 근처에 정면으로 보이는 장면 -> dict(center, normal, rim_r, nuts[5x3], angle, ...) (카메라 좌표). 실패하면 dict(ok=False, why=...)"""
    rng = np.random.default_rng(1)
    h, w = depth.shape
    gray = cv2.cvtColor(rgb[..., :3], cv2.COLOR_RGB2GRAY)
    valid = np.isfinite(depth) & (depth > z_range[0]) & (depth < z_range[1])
    depth = np.where(valid, depth, 0.0)
    P = backproject(depth, K)
    if valid.sum() < 2000:
        return {"ok": False, "why": "no points in range"}
    # --- 1) 림 바깥 원 후보: 밝은 림 테두리와 검은 타이어의 경계는 차 색과 상관없이 뚜렷한 원 -> 허프 원 (반 해상도)
    #        후보마다 깊이로 실제 반지름을 구해 림 크기(0.19~0.28 m)인 것, 원 안쪽 고리가 바깥 고리보다 밝은 것만 남김
    small = cv2.medianBlur(cv2.resize(gray, (w // 2, h // 2)), 5)
    cl = []
    for meth, kw in ((cv2.HOUGH_GRADIENT_ALT, dict(dp=1.5, minDist=20, param1=200, param2=0.8)), (cv2.HOUGH_GRADIENT_ALT, dict(dp=1.5, minDist=20, param1=120, param2=0.6)),
                     (cv2.HOUGH_GRADIENT, dict(dp=1.0, minDist=40, param1=120, param2=35))):
        cc = cv2.HoughCircles(small, meth, minRadius=30, maxRadius=int(0.45 * w), **kw)
        if cc is not None:
            cl.append(cc[0][:15])
    if not cl:
        return {"ok": False, "why": "no circle in image"}
    cands = [np.vstack(cl)]
    vv, uu = np.mgrid[0:h, 0:w]
    best = None
    for cu, cv_, cr in cands[0][:25] * 2.0:
        rr = np.hypot(uu - cu, vv - cv_)
        ring_in = (rr > 0.90 * cr) & (rr < 0.99 * cr)
        ring_out = (rr > 1.04 * cr) & (rr < 1.14 * cr)
        zin = depth[ring_in & valid & (gray > 90)]
        if len(zin) < 200 or ring_out.sum() < 200:
            continue
        zr = float(np.median(zin))
        r_m = cr * zr / K[0, 0]
        if not (0.19 < r_m < 0.28):
            continue
        contrast = float(gray[ring_in].mean()) - float(gray[ring_out].mean())
        if contrast < 22:                                   # 어두운 곳(밸런서 쪽)에서는 림이 덜 밝음: 27 까지 내려감. 후보가 여럿이면 대비가 가장 큰 것을 고르므로 밝은 장면 결과는 그대로
            continue
        if best is None or contrast > best[0]:
            best = (contrast, cu, cv_, cr, zr)
    if best is None:
        return {"ok": False, "why": "no rim-sized bright ring"}
    _, cu, cv_, cr, zr = best
    rr = np.hypot(uu - cu, vv - cv_)
    dark = (gray < 60)
    bright = valid & (gray > 90) & (rr < 1.06 * cr) & (np.abs(depth - zr) < 0.12)
    tire = dark & (rr > 0.97 * cr) & (rr < 1.5 * cr)
    # --- 2) 휠 앞면 평면: 림 테두리 고리의 밝은 점
    Pb = P[bright & (rr > 0.88 * cr)]
    if len(Pb) < 300:
        return {"ok": False, "why": "rim ring too small"}
    n, c0, _ = fit_plane(Pb[rng.choice(len(Pb), min(len(Pb), 6000), replace=False)], rng=rng, stage="wheel_plane")
    e1, e2 = plane_basis(n)
    # --- 3) 림 바깥 원: 타이어(어두움)와 맞닿은 림(밝음) 화소를 평면 좌표로 옮겨 원 맞춤
    inner = cv2.dilate(tire.astype(np.uint8), np.ones((5, 5), np.uint8)) & (bright & (rr > 0.85 * cr)).astype(np.uint8)
    ys, xs = np.nonzero(inner)
    if len(xs) < 100:
        return {"ok": False, "why": "no rim edge"}
    rays = np.c_[(xs + 0.5 - K[0, 2]) / K[0, 0], (ys + 0.5 - K[1, 2]) / K[1, 1], np.ones(len(xs))]
    t = (c0 @ n) / (rays @ n)
    E = rays * t[:, None]
    xy = np.c_[(E - c0) @ e1, (E - c0) @ e2]
    circ = ransac_circle(xy, rng=rng, stage="rim_circle")
    if circ is None:
        return {"ok": False, "why": "rim circle fit failed"}
    cx, cy, rim_r, rim_inl = circ
    center_rim = c0 + cx * e1 + cy * e2
    Pn = P.reshape(-1, 3)
    okf = valid.reshape(-1)
    grayf = gray.reshape(-1)
    # --- 3b) 평면 다시 맞춤: 림 테두리 고리(0.90~0.99 r)의 밝은 점만 -> 지름 40 cm 넘는 고리라 기울기가 정확함
    for _ in range(2):
        px, py = (Pn - center_rim) @ e1, (Pn - center_rim) @ e2
        rho = np.hypot(px, py)
        ring = okf & (grayf > 90) & (rho > 0.90 * rim_r) & (rho < 0.99 * rim_r) & (np.abs((Pn - center_rim) @ n) < 0.03)
        if ring.sum() < 300:
            break
        Pr = Pn[ring]
        n, c1, _ = fit_plane(Pr[rng.choice(len(Pr), min(len(Pr), 6000), replace=False)], tol=0.003, rng=rng, stage="wheel_plane_2")
        e1, e2 = plane_basis(n)
        t = (c1 @ n) / (rays @ n)
        E = rays * t[:, None]
        circ2 = ransac_circle(np.c_[(E - c1) @ e1, (E - c1) @ e2], rng=rng, stage="rim_circle_2")
        if circ2 is None:
            break
        cx, cy, rim_r, rim_inl = circ2
        center_rim = c1 + cx * e1 + cy * e2
    if not (0.19 < rim_r < 0.28):
        return {"ok": False, "why": "rim radius out of range (%.3f m)" % rim_r}
    # --- 4) 중앙 면 높이와 너트 포켓: n 은 카메라 쪽을 봄 -> 깊이 d = -(P - 중심)·n (+ = 림 평면보다 안쪽)
    d_plane = -((Pn - center_rim) @ n)
    px, py = (Pn - center_rim) @ e1, (Pn - center_rim) @ e2
    rho = np.hypot(px, py)
    hubm = okf & (rho < 0.100) & (np.abs(d_plane) < 0.15)
    if hubm.sum() < 200:
        return {"ok": True, "center_rim": center_rim, "center": center_rim, "normal": n, "rim_r": rim_r, "rim_inlier": rim_inl, "n_blobs": 0, "nuts": None, "angle": None, "why": "hub region not visible"}
    # 중앙 면 = 허브 영역(반지름 35~95 mm)에서 가장 많은 깊이 (1 mm 칸 히스토그램의 최빈값)
    dh = d_plane[hubm & (rho > 0.035)]
    hist, edges = np.histogram(dh, bins=np.arange(dh.min(), dh.max() + 0.002, 0.001))
    hs = np.convolve(hist, np.ones(3), mode="same")
    face_d = float(edges[int(np.argmax(hs))] + 0.0005)
    dd = d_plane - face_d
    z_c = float(center_rim[2])
    thr = max(0.004, 3.0 * 0.002 * z_c ** 2)                    # 깊이 잡음(1 m 에서 2 mm)의 3배보다 깊은 곳만 포켓으로
    pocket = (hubm & (rho > 0.030) & (rho < 0.085) & (dd > thr) & (dd < 0.055)).reshape(h, w)
    pocket_u8 = cv2.morphologyEx(pocket.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n2, lab2, st2, _ = cv2.connectedComponentsWithStats(pocket_u8, 8)
    blobs = []
    px_per_m = K[0, 0] / max(z_c, 1e-6)
    a_min = math.pi * (POCKET_R * px_per_m) ** 2 * 0.12
    lab2f = lab2.reshape(-1)
    for i in range(1, n2):
        if st2[i, cv2.CC_STAT_AREA] < a_min:
            continue
        m = lab2f == i
        # 화면에서 포켓으로 보이는 영역의 테두리 = 포켓 입구 원(중앙 면 위)의 투영 (구멍 안은 입구를 통해서만 보이므로).
        # -> 덩어리를 채운 뒤 화소 광선과 중앙 면의 교점을 평균: 비스듬히 봐도 입구 중심이 나옴 (구멍 바닥 점을 쓰면 가려진 쪽으로 치우침)
        cnts, _ = cv2.findContours((lab2 == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        fill = np.zeros((h, w), np.uint8)
        cv2.drawContours(fill, cnts, -1, 1, -1)
        vs, us = np.nonzero(fill)
        ry_ = np.c_[(us + 0.5 - K[0, 2]) / K[0, 0], (vs + 0.5 - K[1, 2]) / K[1, 1], np.ones(len(us))]
        pf = center_rim - face_d * n
        Ef = ry_ * ((pf @ n) / (ry_ @ n))[:, None]
        # 공구 등에 일부가 가려진 포켓은 중심이 치우침 -> 표시해 두고, 온전한 것이 3개 이상이면 쓰지 않음
        #  (1) 덩어리 둘레에 중앙 면보다 3 cm 넘게 카메라 쪽으로 나온 화소(가리는 물체)가 있음  (2) 덩어리가 원에서 많이 벗어남
        ring_px = cv2.dilate(fill, np.ones((7, 7), np.uint8)).astype(bool) & ~fill.astype(bool)
        occl = bool(np.any((dd.reshape(h, w)[ring_px] < -0.03) & valid[ring_px]))
        (_, _), rad_px = cv2.minEnclosingCircle(np.vstack(cnts).astype(np.float32))
        roundness = float(fill.sum()) / max(math.pi * rad_px * rad_px, 1.0)
        blobs.append((st2[i, cv2.CC_STAT_AREA], np.array([((Ef - center_rim) @ e1).mean(), ((Ef - center_rim) @ e2).mean()]), float(np.median(dd[m])), occl or roundness < 0.72))
    out = {"ok": True, "center_rim": center_rim, "normal": n, "rim_r": rim_r, "rim_inlier": rim_inl, "n_blobs": len(blobs), "face_d": face_d}
    if debug is not None:
        debug["tire"], debug["bright"], debug["pocket"] = tire, bright, pocket_u8
    if len(blobs) < 3:
        out.update({"center": center_rim - face_d * n, "nuts": None, "angle": None, "why": "pockets found: %d" % len(blobs)})
        return out
    # 반지름이 PCD 에 가까운 덩어리만 (림 중심 기준 ±12 mm), 큰 것부터 5개까지
    blobs = [b_ for b_ in blobs if abs(np.hypot(*b_[1]) - PCD_R) < 0.012]
    clean = [b_ for b_ in blobs if not b_[3]]
    if len(clean) >= 3:
        blobs = clean
    blobs = sorted(blobs, key=lambda b_: -b_[0])[:5]
    if len(blobs) < 3:
        out.update({"center": center_rim - face_d * n, "nuts": None, "angle": None, "why": "pockets on PCD: %d" % len(blobs)})
        return out
    q = np.array([b_[1] for b_ in blobs])
    # 5개가 반지름 57.15 mm 원 위에 72도 간격: 중심(2) + 위상(1)을 맞춤. 공구에 가려 3~4개만 보여도 됨 (림 중심에서 시작)
    c = np.zeros(2)
    step = 2 * math.pi / 5
    for _ in range(6):
        ang = np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0])
        a0 = math.atan2(np.sin(5 * ang).mean(), np.cos(5 * ang).mean()) / 5
        idx = np.round((ang - a0) / step).astype(int)
        mq = np.c_[np.cos(a0 + idx * step), np.sin(a0 + idx * step)] * PCD_R
        c = (q - mq).mean(axis=0)
    res = float(np.sqrt(((q - (c + mq)) ** 2).sum(axis=1).mean()))
    model = np.c_[np.cos(a0 + np.arange(5) * step), np.sin(a0 + np.arange(5) * step)] * PCD_R
    out["n_used"] = len(q)
    center = center_rim + c[0] * e1 + c[1] * e2 - face_d * n            # 중앙 면 위의 PCD 중심
    nuts = np.array([center + m[0] * e1 + m[1] * e2 for m in model])
    out.update({"center": center, "nuts": nuts, "angle": a0, "pcd_res": res, "e1": e1, "e2": e2,
                "pcd_r": float(np.hypot(q[:, 0] - c[0], q[:, 1] - c[1]).mean())})      # v14: 잰 PCD 반지름 (맞춤은 그대로 57.15 mm 모형. 헤드 벌림 값으로만 씀)
    return out


def to_world(T_wc, P):
    P = np.atleast_2d(P)
    return P @ T_wc[:3, :3].T + T_wc[:3, 3]


def compare(det, T_wc, gt):
    """gt: dict(center(휠 중앙 면 위 PCD 중심, 월드), axis_out(월드, 바깥 방향), studs[5x3](월드), rim_r)
    -> 오차 dict [mm, deg]"""
    if not det.get("ok"):
        return {"ok": False, "why": det.get("why")}
    n_w = T_wc[:3, :3] @ det["normal"]
    ax = np.array(gt["axis_out"], float)
    tilt = math.degrees(math.acos(min(1.0, abs(float(n_w @ ax)))))
    c_w = to_world(T_wc, det["center"])[0]
    d = c_w - np.array(gt["center"], float)
    ax_err = float(d @ ax)
    rad_err = float(np.linalg.norm(d - ax_err * ax))
    out = {"ok": True, "tilt_deg": tilt, "center_radial_mm": 1000 * rad_err, "center_axial_mm": 1000 * ax_err,
           "rim_r_mm": 1000 * det["rim_r"] if det.get("rim_r") else None, "rim_r_err_mm": 1000 * (det["rim_r"] - gt["rim_r"]) if (gt.get("rim_r") and det.get("rim_r")) else None, "n_blobs": det["n_blobs"]}
    if det.get("nuts") is not None:
        nw = to_world(T_wc, det["nuts"])
        S = np.array(gt["studs"], float)
        # 너트마다 가장 가까운 스터드까지, 축 방향 성분은 빼고(면 안 오차)
        errs = []
        for p in nw:
            dd = S - p
            dd = dd - np.outer(dd @ ax, ax)
            errs.append(float(np.linalg.norm(dd, axis=1).min()))
        out["nut_max_mm"], out["nut_mean_mm"] = 1000 * max(errs), 1000 * float(np.mean(errs))
    else:
        out["nut_max_mm"] = out["nut_mean_mm"] = None
        out["why"] = det.get("why")
    return out


def rim_inch(rim_r):
    """림 테두리(플랜지) 반지름 -> 림 호칭 지름 [inch]. 플랜지가 호칭 지름보다 반지름으로 약 6.2 mm 큼 (4차종 28장에서 +5.5~+6.5 mm)"""
    return 2.0 * (rim_r - 0.0062) / 0.0254


def detect_nuts(rgb, depth, K, debug=None):
    return detect_wheel(rgb, depth, K, debug=debug)


def tire_and_clearance(depth, K, det, jaw_deg=(45, 135, 225, 315), reach=0.20, z_range=(0.25, 1.8)):
    """그리퍼가 타이어를 바깥에서 잡을 때 필요한 값: 타이어 바깥 반지름과, 타이어 둘레 바깥쪽 빈 공간(펜더·차체까지의 반지름 방향 여유).
    det = detect_wheel 결과. 반환 dict(tire_r, clearance{각도: m}, min_clearance, profile[72]) - 각도는 화면 오른쪽 0도, 아래쪽 +90도 (평면 축 e1, e2)
    여유는 휠 앞면에서 안쪽으로 reach(조 길이) 까지의 공간에서 타이어 반지름보다 바깥에 있는 가장 가까운 점까지 거리. 0.15 m 넘으면 0.15 로 자름"""
    valid = np.isfinite(depth) & (depth > z_range[0]) & (depth < z_range[1])
    P = backproject(np.where(valid, depth, 0.0), K).reshape(-1, 3)
    ok = valid.reshape(-1)
    n, c = det["normal"], det["center_rim"]
    e1, e2 = plane_basis(n)
    d = -((P - c) @ n)
    px, py = (P - c) @ e1, (P - c) @ e2
    rho, th = np.hypot(px, py), np.degrees(np.arctan2(py, px)) % 360.0
    # 타이어 옆면: 림 바깥 ~ 림 반지름 + 0.16 m, 앞면에서 -3~+6 cm 안의 점. 각도 칸(5도)마다 가장 바깥 반지름 -> 중앙값
    side = ok & (rho > det["rim_r"] + 0.01) & (rho < det["rim_r"] + 0.16) & (d > -0.03) & (d < 0.06)
    bins = (th // 5).astype(int)
    r_out = []
    for b in range(72):
        m = side & (bins == b)
        if m.sum() > 20:
            rr = np.sort(rho[m])
            # 타이어는 림에서부터 이어진 고리: 1 cm 넘게 끊기면 그 뒤는 다른 물체(펜더)
            gaps = np.nonzero(np.diff(rr) > 0.010)[0]
            r_out.append(rr[gaps[0]] if len(gaps) else rr[-1])
    if len(r_out) < 20:
        return {"ok": False, "why": "tire sidewall not visible"}
    tire_r = float(np.median(r_out)) + 0.0028           # 정면에서 보이는 옆면 끝이 실제 바깥 반지름보다 조금 안쪽: 4차종 17장에서 -2.6~-3.0 mm -> 보정
    # (12/04) 타이어 자신을 장애물로 보지 않게: 방향마다 타이어 가장자리(평균 반지름보다 몇 mm 더 나온 옆면 끝·숄더)에서
    #         1 cm 넘는 틈 없이 이어진 점들은 타이어로 보고 뺌 (이어진 끝이 30 mm 안일 때만. 더 길면 붙은 물체로 보고 예전처럼 보수적으로)
    space = ok & (rho > tire_r - 0.01) & (rho < tire_r + 0.15) & (d > -0.02) & (d < reach)
    prof = np.full(72, 0.15)
    for b in range(72):
        rr = np.sort(rho[space & (bins == b)]) - tire_r
        k = 0
        if len(rr) and rr[0] < 0.004:                                # 타이어 가장자리에서 시작하는 점들
            gaps = np.nonzero(np.diff(rr) > 0.010)[0]
            end = rr[gaps[0]] if len(gaps) else rr[-1]
            if end <= TIRE_EDGE_ALLOW:
                k = gaps[0] + 1 if len(gaps) else len(rr)
        rest = rr[k:]
        rest = rest[rest > 0.004]
        if len(rest) > 8:
            prof[b] = float(np.percentile(rest, 2))
    clr = {}
    for a in jaw_deg:
        idx = [(int(a // 5) + k) % 72 for k in (-2, -1, 0, 1, 2)]                   # 조 폭 ±12 도
        clr[int(a)] = float(prof[idx].min())
    return {"ok": True, "tire_r": tire_r, "clearance": clr, "min_clearance": float(min(clr.values())), "profile": prof.tolist()}



def fit_pcd(q):
    """평면 좌표 점들(3~5개)에 반지름 57.15 mm, 72도 간격 모형을 맞춤 -> (중심, 위상, 잔차 rms, 모형 5점)"""
    step = 2 * math.pi / 5
    c = np.asarray(fit_circle_2d(q)[:2]) if len(q) >= 3 else q.mean(axis=0)
    for _ in range(8):
        ang = np.arctan2(q[:, 1] - c[1], q[:, 0] - c[0])
        a0 = math.atan2(np.sin(5 * ang).mean(), np.cos(5 * ang).mean()) / 5
        idx = np.round((ang - a0) / step).astype(int)
        mq = np.c_[np.cos(a0 + idx * step), np.sin(a0 + idx * step)] * PCD_R
        c = (q - mq).mean(axis=0)
    res = float(np.sqrt(((q - (c + mq)) ** 2).sum(axis=1).mean()))
    model = c + np.c_[np.cos(a0 + np.arange(5) * step), np.sin(a0 + np.arange(5) * step)] * PCD_R
    return c, a0, res, model


def detect_hub(rgb, depth, K, z_range=(0.35, 1.6), debug=None, keep=None):
    """휠을 뺀 허브: 스터드 5개(허브 면에서 카메라 쪽으로 튀어나온 가는 원기둥)의 끝을 찾아 PCD 원을 맞춤.
    -> dict(ok, center(스터드 끝 평면 위 PCD 중심), normal(카메라 쪽), nuts(스터드 끝 5점), n_blobs, ...) 카메라 좌표. 공구에 1개가 가려도 됨
    keep: (선택) depth 와 같은 크기의 bool 그림. 주면 스터드 후보 중 끝면이 이 영역에 닿는 것만 씀 (예: YOLO 스터드 박스). None = 예전과 같음"""
    from itertools import combinations
    h, w = depth.shape
    valid = np.isfinite(depth) & (depth > z_range[0]) & (depth < z_range[1])
    if valid.sum() < 2000:
        return {"ok": False, "why": "no points in range"}
    dz = np.where(valid, depth, 0.0).astype(np.float32)
    P = backproject(dz, K)
    zc = float(np.percentile(dz[h // 4:3 * h // 4, w // 4:3 * w // 4][valid[h // 4:3 * h // 4, w // 4:3 * w // 4]], 15))   # 가운데 영역의 가까운 쪽 깊이 = 허브까지 거리 (중앙값은 휠 하우스 안쪽이라 너무 멂)
    px = K[0, 0] / zc                                           # 화소 / m
    k = int(1.8 * 0.012 * px) | 1                               # 스터드 지름(12 mm)보다 조금 큰 창 (너무 크면 허브 턱 너머 디스크까지 닿아 높이가 부풀려짐)
    # 탑햇(top-hat): 창보다 작은 돌출만 남김. 넓은 면의 가장자리(허브 턱, 디스크 테두리)는 창보다 커서 안 남음
    near = np.where(valid, 2.0 - dz, 0.0).astype(np.float32)   # 가까울수록 큰 값
    prot = cv2.morphologyEx(near, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))   # 튀어나온 높이 [m]
    mask = (valid & (prot > 0.008) & (prot < 0.05)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask, 8)
    a_stud = math.pi * (0.006 * px) ** 2
    cands = []
    for i in range(1, n):
        a = st[i, cv2.CC_STAT_AREA]
        if not (0.35 * a_stud < a < 6.0 * a_stud):
            continue
        m = lab == i
        pr = prot[m]
        top = m & (prot >= 0.75 * np.percentile(pr, 95))        # 끝면 (가장 많이 튀어나온 부분)
        if top.sum() < 5:
            continue
        if keep is not None and not keep[top].any():               # 허용 영역(YOLO 스터드 박스) 밖의 후보는 버림
            continue
        cands.append((P[top].mean(axis=0), float(np.percentile(pr, 95)), int(a)))
    if debug is not None:
        debug["pocket"] = mask * 255
    if len(cands) < 3:
        return {"ok": False, "why": "stud candidates: %d" % len(cands), "n_blobs": len(cands)}
    cands = sorted(cands, key=lambda c: abs(c[0][0]) + abs(c[0][1]))[:14]      # 화면 가운데에 가까운 것부터
    pts = np.array([c[0] for c in cands])
    best = None
    if FIT == "ls":                                             # RANSAC 적용 전: 후보 전부로 평면·원 최소제곱 한 번 (가짜 후보를 거르지 않음)
        c_ = pts.mean(axis=0)
        _, _, vt = np.linalg.svd(pts - c_, full_matrices=False)
        nrm = vt[2] if vt[2][2] < 0 else -vt[2]
        e1, e2 = plane_basis(nrm)
        q_all = np.c_[(pts - c_) @ e1, (pts - c_) @ e2]
        cx, cy, r = fit_circle_2d(q_all) if len(pts) >= 3 else (0.0, 0.0, PCD_R)
        cen = c_ + cx * e1 + cy * e2
        res_ = np.hypot(q_all[:, 0] - cx, q_all[:, 1] - cy) - PCD_R
        _trace("stud_circle", "ls", len(pts), np.abs(res_) < 0.004, res_, tol=0.004)
        best = ((len(pts), 0.0), np.arange(len(pts)), cen, nrm)
    _curve = []
    for i, j, l in (combinations(range(len(pts)), 3) if best is None else []):
        _curve.append(best[0][0] / float(len(pts)) if best is not None else 0.0)     # 지금까지 가장 좋은 가설의 인라이어 비율 (정렬 과정 기록용)
        a, b_, c_ = pts[i], pts[j], pts[l]
        nrm = np.cross(b_ - a, c_ - a)
        ln = np.linalg.norm(nrm)
        if ln < 1e-6:
            continue
        nrm /= ln
        if abs(nrm[2]) < 0.8:                                   # 허브 면은 카메라를 거의 정면으로 봄
            continue
        e1, e2 = plane_basis(nrm if nrm[2] < 0 else -nrm)
        q3 = np.c_[(pts[[i, j, l]] - a) @ e1, (pts[[i, j, l]] - a) @ e2]
        cx, cy, r = fit_circle_2d(q3)
        if abs(r - PCD_R) > 0.004:
            continue
        cen = a + cx * e1 + cy * e2
        dpl = np.abs((pts - cen) @ nrm)
        rr = np.linalg.norm((pts - cen) - np.outer((pts - cen) @ nrm, nrm), axis=1)
        inl = np.nonzero((dpl < 0.004) & (np.abs(rr - PCD_R) < 0.004))[0]
        if len(inl) < 3:
            continue
        qi = np.c_[(pts[inl] - cen) @ e1, (pts[inl] - cen) @ e2]
        c2, a0, res, model = fit_pcd(qi)
        if res > 0.003:
            continue
        score = (len(inl), -res)
        if best is None or score > best[0]:
            best = (score, inl, cen, nrm if nrm[2] < 0 else -nrm)
    if best is None:
        return {"ok": False, "why": "no 5x114.3 stud circle among %d candidates" % len(pts), "n_blobs": len(pts)}
    _, inl, cen, nrm = best
    if FIT != "ls" and TRACE is not None:
        rel_ = pts - cen
        rr_ = np.linalg.norm(rel_ - np.outer(rel_ @ nrm, nrm), axis=1) - PCD_R
        m_ = np.zeros(len(pts), bool)
        m_[inl] = True
        _trace("stud_circle", "ransac", len(pts), m_, rr_, _curve + [best[0][0] / float(len(pts))], 0.004)
    S = pts[inl]
    # 스터드 끝 평면: 끝점들로 다시 맞춤 (4개 이상이면 최소제곱)
    c0 = S.mean(axis=0)
    if len(S) >= 4:
        _, _, vt = np.linalg.svd(S - c0, full_matrices=False)
        nrm = vt[2] if vt[2][2] < 0 else -vt[2]
    # 축 방향은 더 넓은 면(브레이크 디스크·허브 면: 중심에서 70~140 mm 고리의 배경 깊이)으로 정밀화
    Pn = P.reshape(-1, 3)
    okf = valid.reshape(-1)
    rel = Pn - cen
    dax = rel @ nrm
    rho = np.linalg.norm(rel - np.outer(dax, nrm), axis=1)
    ring = okf & (rho > 0.075) & (rho < 0.140) & (dax < -0.02) & (dax > -0.12)
    if ring.sum() > 2000:
        rng = np.random.default_rng(3)
        Pr = Pn[ring]
        n2, _, frac = fit_plane(Pr[rng.choice(len(Pr), min(len(Pr), 6000), replace=False)], tol=0.002, rng=rng, stage="disc_plane")
        if frac > 0.35 and abs(float(n2 @ nrm)) > 0.995:
            nrm = n2 if n2 @ nrm > 0 else -n2
    e1, e2 = plane_basis(nrm)
    q = np.c_[(S - c0) @ e1, (S - c0) @ e2]
    c2, a0, res, model = fit_pcd(q)
    center = c0 + c2[0] * e1 + c2[1] * e2
    tips = np.array([c0 + m_[0] * e1 + m_[1] * e2 for m_ in model])
    return {"ok": True, "center": center, "center_rim": center, "normal": nrm, "rim_r": None, "nuts": tips, "angle": a0, "pcd_res": res, "n_blobs": len(cands), "n_used": len(S),
            "pcd_r": float(np.hypot(q[:, 0] - c2[0], q[:, 1] - c2[1]).mean())}


def seat_check(depth, K, det, r_in=0.0045, nominal=0.023):
    """재장착 뒤 확인: 너트 구멍 안에 보이는 스터드 끝이 휠 면에서 얼마나 들어가 있는지 [m].
    제대로 걸리면 5개 모두 nominal(23 mm) 근처. 휠이 떠 있으면 그만큼 깊게, 기울면 5개 값이 서로 달라짐.
    -> dict(ok, depths[5], proud_mm(평균-명목), spread_mm(최대-최소))"""
    if not det.get("ok") or det.get("nuts") is None:
        return {"ok": False, "why": "no nut holes found"}
    P = backproject(depth, K).reshape(-1, 3)
    P = P[np.isfinite(P).all(1) & (P[:, 2] > 0.2)]
    n = np.array(det["normal"], float)
    n = n / np.linalg.norm(n)
    if n @ np.array(det["center"], float) < 0:                    # n = 카메라에서 멀어지는 방향
        n = -n
    out = []
    for q in np.array(det["nuts"], float):
        d = P - q
        along = d @ n
        lat = np.linalg.norm(d - np.outer(along, n), axis=1)
        v = along[(lat < r_in) & (along > 0.006) & (along < 0.045)]
        if len(v) < 6:
            out.append(None)
            continue
        v = np.sort(v)
        out.append(float(np.median(v[: max(3, int(0.5 * len(v)))])))
    good = [x for x in out if x is not None]
    if len(good) < 3:
        return {"ok": False, "why": "stud tips seen in %d holes" % len(good), "depths": out}
    return {"ok": True, "depths": out, "proud_mm": 1000 * (float(np.mean(good)) - nominal), "spread_mm": 1000 * (max(good) - min(good)), "n": len(good)}


TIRE_EDGE_ALLOW = 0.030   # (12/04) 타이어 가장자리에서 이어진 점을 타이어로 볼 최대 거리 [m]
JAW_NEED = 0.079          # 집게 하나가 타이어 바깥으로 차지하는 두께 74 mm + 여유 5 mm
JAW_HALF_W = 0.045        # 집게 패드 폭 90 mm 의 절반


def draw_clearance(im, depth, K, det, jaw_th=(45.0, 135.0, 225.0, 315.0), need=JAW_NEED, scale=1.0):
    """그림(im, RGB) 위에 여유 공간 계산을 그림:
    하늘색 원 = 타이어 겉면, 네모 4개 = 집게가 들어갈 자리 (초록 = 공간 충분, 빨강 = 부족), 숫자 = 타이어 겉면에서 차체까지 거리 [mm] (150 넘으면 >150),
    노란 선 = 타이어 겉면에서 차체까지. 반환 = tire_and_clearance 결과 + jaw(각도별 거리) (못 구하면 ok False)"""
    if not det.get("ok") or not det.get("rim_r"):
        return {"ok": False, "why": "no wheel"}
    tc = tire_and_clearance(depth, K, det)
    if not tc.get("ok"):
        return tc
    prof, tr = np.array(tc["profile"], float), tc["tire_r"]
    c, n = np.array(det["center_rim"], float), np.array(det["normal"], float)
    e1, e2 = plane_basis(n)
    a = np.linspace(0, 2 * np.pi, 180)
    C = c[None] + tr * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
    cv2.polylines(im, [project(C, K).astype(np.int32)], True, (0, 220, 255), max(1, int(2 * scale)))
    jaw = {}
    for th in jaw_th:
        ar = math.radians(float(th))
        u, v = math.cos(ar) * e1 + math.sin(ar) * e2, -math.sin(ar) * e1 + math.cos(ar) * e2
        free = float(min(prof[(int(float(th) // 5) + k) % 72] for k in (-2, -1, 0, 1, 2)))
        jaw[round(float(th), 1)] = free
        ok = free >= need
        col = (0, 255, 0) if ok else (255, 40, 40)
        box = np.array([c + r * u + s * v for r, s in ((tr, -JAW_HALF_W), (tr + need - 0.005, -JAW_HALF_W), (tr + need - 0.005, JAW_HALF_W), (tr, JAW_HALF_W))])
        cv2.polylines(im, [project(box, K).astype(np.int32)], True, col, max(2, int(3 * scale)))
        if free < 0.149:                                           # 차체가 있는 곳까지 노란 선 + 끝에 가로 눈금
            p0, p1 = c + tr * u, c + (tr + free) * u
            q = project(np.array([p0, p1, p1 - 0.03 * v, p1 + 0.03 * v]), K).astype(int)
            cv2.line(im, tuple(q[0]), tuple(q[1]), (255, 230, 0), max(1, int(2 * scale)))
            cv2.line(im, tuple(q[2]), tuple(q[3]), (255, 230, 0), max(1, int(2 * scale)))
        tx = project((c + (tr + need + 0.075) * u)[None], K)[0]
        txt = (">150" if free >= 0.149 else "%.0f" % (1000 * free)) + " mm"
        org = (int(min(max(tx[0] - 38 * scale, 2), im.shape[1] - 110 * scale)), int(min(max(tx[1] + 6 * scale, 16 * scale), im.shape[0] - 6)))
        cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * scale, (0, 0, 0), max(2, int(4 * scale)), cv2.LINE_AA)
        cv2.putText(im, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7 * scale, col, max(1, int(2 * scale)), cv2.LINE_AA)
    mn = min(jaw.values())
    tc.update({"jaw": jaw, "jaw_min": mn, "need": need, "fits": mn >= need,
               "text": "tire r %.0f mm | jaw needs %.0f mm | free %s mm -> %s" % (1000 * tr, 1000 * need, ">150" if mn >= 0.149 else "%.0f" % (1000 * mn), "OK" if mn >= need else "NOT ENOUGH")})
    return tc
