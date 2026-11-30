# -*- coding: utf-8 -*-
"""
합성 시험 장면: D455 컬러 + 깊이 한 장을 수식으로 그린다 (Isaac Sim 없이, 정답을 정확히 앎).
compare_fit.py 가 RANSAC 적용 전/후를 같은 조건에서 비교할 때 씀. 실제 촬영본(logs/vision/*.npz)이 없을 때의 대체이자,
이상치 양을 단계적으로 바꿔 볼 수 있는 통제 실험용.

  wheel(...) : 휠 정면 (림 테두리·타이어·스포크 5개·중앙 면·너트 포켓 5개·뒤쪽 디스크·차체)  -> look_nuts / look_wheel 같은 장면
  hub(...)   : 휠을 뺀 허브 (허브 면·스터드 5개·디스크 고리·차체)                         -> look_hub 같은 장면

이상치 (clutter 0~3)
  0 : 없음 (Isaac 시뮬레이션 영상과 비슷)
  1 : 날아다니는 화소 (D455 가 깊이 경계에서 앞·뒤 깊이를 섞어 내는 점, 경계 화소의 30 %)
  2 : 1 + 반사광 (림 테두리 근처에 림과 같은 밝기·비슷한 깊이의 엉뚱한 점: 캘리퍼·그리퍼 조 반사)
  3 : 2 + 가짜 돌기 (허브: 스터드 크기의 볼트 머리 3개 / 휠: 밸런스 웨이트 2개)
반환: rgb (H,W,3 uint8), depth (H,W float32, m, 0 = 무효), K, T_wc (카메라 = 월드), gt (compare 와 같은 형식)
좌표: OpenCV 카메라 (x 오른쪽, y 아래, z 앞)
"""
import math

import numpy as np

import vision_v10 as VZ

W_, H_ = 1280, 800


def _basis(n):
    e1, e2 = VZ.plane_basis(n)
    return e1, e2


def _rays(K, w=W_, h=H_):
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    return np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], axis=-1)


def _hit(R, O, n):
    """광선 R(z=1) 과 평면 (점 O, 법선 n) 의 교점까지 깊이 t (= z) 와 교점"""
    t = (O @ n) / (R @ n)
    return t, R * t[..., None]


def _pose(rng, dist, tilt_deg):
    c = np.array([rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), dist])
    a = math.radians(tilt_deg)
    th = rng.uniform(0, 2 * math.pi)
    n = np.array([math.sin(a) * math.cos(th), math.sin(a) * math.sin(th), -math.cos(a)])        # 카메라 쪽을 보는 휠 축
    return c, n / np.linalg.norm(n)


def _flying(depth, rng, frac=0.3):
    """깊이 경계(이웃과 3 cm 넘게 차이)의 화소 일부를 앞·뒤 깊이 사이 아무 값으로 (D455 의 flying pixel)"""
    d = depth.copy()
    gx = np.zeros_like(d)
    gy = np.zeros_like(d)
    gx[:, 1:] = np.abs(np.diff(d, axis=1))
    gy[1:, :] = np.abs(np.diff(d, axis=0))
    edge = (np.maximum(gx, gy) > 0.03) & (d > 0)
    ys, xs = np.nonzero(edge)
    pick = rng.random(len(ys)) < frac
    ys, xs = ys[pick], xs[pick]
    for dy, dx in ((0, 1), (1, 0), (0, -1), (-1, 0)):
        y2, x2 = np.clip(ys + dy, 0, d.shape[0] - 1), np.clip(xs + dx, 0, d.shape[1] - 1)
        far = np.maximum(depth[ys, xs], depth[y2, x2])
        near = np.minimum(depth[ys, xs], depth[y2, x2])
        d[ys, xs] = np.where(far - near > 0.03, near + rng.random(len(ys)) * (far - near), d[ys, xs])
    return d


def wheel(seed=0, clutter=0, dist=0.95, tilt_deg=3.0, rim_r=0.2286 + 0.0062, face_d=0.040, K=None):
    """휠 정면. rim_r 기본 = 18 인치 림 플랜지 반지름"""
    rng = np.random.default_rng(seed)
    K = VZ.intrinsics(W_, H_) if K is None else K
    R = _rays(K)
    C0, n = _pose(rng, dist, tilt_deg)                  # C0 = 림 테두리 면 중심
    e1, e2 = _basis(n)
    spin = rng.uniform(0, 2 * math.pi / 5)
    tire_r = rim_r + 0.115
    depth = np.zeros((H_, W_))
    gray = np.zeros((H_, W_))
    done = np.zeros((H_, W_), bool)

    def layer(d_back, mask_fn, g):
        nonlocal depth, gray, done
        t, P = _hit(R, C0 - d_back * n, n)
        rel = P - (C0 - d_back * n)
        px, py = rel @ e1, rel @ e2
        m = mask_fn(np.hypot(px, py), np.arctan2(py, px)) & ~done & (t > 0)
        depth[m] = t[m]
        gray[m] = g if np.isscalar(g) else g[m]
        done |= m

    pk = [(VZ.PCD_R * math.cos(spin + i * 2 * math.pi / 5), VZ.PCD_R * math.sin(spin + i * 2 * math.pi / 5)) for i in range(5)]

    def in_pocket(rho, ang):
        x, y = rho * np.cos(ang), rho * np.sin(ang)
        m = np.zeros_like(rho, bool)
        for (a, b) in pk:
            m |= np.hypot(x - a, y - b) < 0.0105
        return m

    spoke = lambda rho, ang: (np.cos(5 * (ang - spin - math.pi / 5)) > 0.55)    # noqa: E731   스포크 5개 (포켓 사이)
    layer(-0.012, lambda rho, ang: (rho >= rim_r) & (rho < tire_r), 32.0)                                      # 타이어 (조금 앞으로 부풂)
    layer(0.0, lambda rho, ang: (rho >= 0.93 * rim_r) & (rho < rim_r), 205.0)                                 # 림 테두리 (밝은 금속)
    layer(0.020, lambda rho, ang: (rho >= 0.105) & (rho < 0.93 * rim_r) & spoke(rho, ang), 150.0)            # 스포크
    layer(face_d, lambda rho, ang: (rho < 0.105) & ~in_pocket(rho, ang), 150.0)                              # 중앙 면
    layer(face_d + 0.022, lambda rho, ang: in_pocket(rho, ang), 45.0)                                         # 너트 포켓 바닥
    layer(0.06, lambda rho, ang: (rho >= 0.80 * rim_r) & (rho < 1.05 * rim_r), 70.0)                          # 림 안쪽 통(barrel): 스포크 사이 바깥쪽을 가림
    layer(0.12, lambda rho, ang: rho < 1.10 * rim_r, 80.0)                                                    # 스포크 사이로 보이는 디스크·캘리퍼
    t_bg = np.full((H_, W_), C0[2] + 0.30)                                                                     # 차체 (펜더)
    m = ~done
    depth[m], gray[m] = t_bg[m], 110.0
    gray = gray + rng.normal(0, 4.0, gray.shape)

    if clutter >= 2:                                      # 반사광: 림 테두리 바로 안쪽/바깥에 림만큼 밝고 깊이가 비슷한 엉뚱한 점 (림 평면에서 2~10 cm 앞뒤)
        for _ in range(3):
            a0 = rng.uniform(0, 2 * math.pi)
            off = rng.uniform(0.02, 0.10) * rng.choice([-1, 1])
            t, P = _hit(R, C0 - off * n, n)
            rel = P - (C0 - off * n)
            rho, ang = np.hypot(rel @ e1, rel @ e2), np.arctan2(rel @ e2, rel @ e1)
            dang = np.abs((ang - a0 + math.pi) % (2 * math.pi) - math.pi)
            m = (dang < 0.35) & (rho > 0.86 * rim_r) & (rho < 1.04 * rim_r)
            depth[m], gray[m] = t[m], 215.0
    if clutter >= 3:                                      # 밸런스 웨이트 (림 안쪽 테두리, 반짝이는 덩어리 2개)
        for _ in range(2):
            a0 = rng.uniform(0, 2 * math.pi)
            t, P = _hit(R, C0 + 0.025 * n, n)
            rel = P - (C0 + 0.025 * n)
            x, y = rel @ e1, rel @ e2
            m = np.hypot(x - 0.88 * rim_r * math.cos(a0), y - 0.88 * rim_r * math.sin(a0)) < 0.018
            depth[m], gray[m] = t[m], 225.0
    if clutter >= 1:
        depth = _flying(depth, rng)
    rgb = np.repeat(np.clip(gray, 0, 255).astype(np.uint8)[..., None], 3, axis=2)

    center = C0 - face_d * n
    studs = np.array([center + a * e1 + b * e2 for a, b in pk])
    gt = {"center": center, "axis_out": n, "studs": studs, "rim_r": rim_r}
    return rgb, depth.astype(np.float32), K, np.eye(4), gt


def hub(seed=0, clutter=0, dist=0.80, tilt_deg=3.0, stud_len=0.027, K=None):
    """휠을 뺀 허브: 허브 면(반지름 70 mm) 위로 스터드 5개(지름 12 mm)가 카메라 쪽으로 튀어나옴"""
    rng = np.random.default_rng(seed)
    K = VZ.intrinsics(W_, H_) if K is None else K
    R = _rays(K)
    H0, n = _pose(rng, dist, tilt_deg)                  # H0 = 허브 면 중심
    e1, e2 = _basis(n)
    spin = rng.uniform(0, 2 * math.pi / 5)
    pk = [(VZ.PCD_R * math.cos(spin + i * 2 * math.pi / 5), VZ.PCD_R * math.sin(spin + i * 2 * math.pi / 5)) for i in range(5)]
    bolts = []
    if clutter >= 3:                                      # 가짜 돌기: 디스크 고정 볼트 머리 등 (스터드와 같은 크기, PCD 밖)
        for i in range(3):
            a = rng.uniform(0, 2 * math.pi)
            r = rng.choice([0.035, 0.085, 0.095])
            bolts.append((r * math.cos(a), r * math.sin(a)))
    depth = np.zeros((H_, W_))
    gray = np.zeros((H_, W_))
    done = np.zeros((H_, W_), bool)

    def layer(d_back, mask_fn, g):
        nonlocal depth, gray, done
        t, P = _hit(R, H0 - d_back * n, n)
        rel = P - (H0 - d_back * n)
        m = mask_fn(rel @ e1, rel @ e2) & ~done & (t > 0)
        depth[m], gray[m] = t[m], g
        done |= m

    def near_any(x, y, pts, r):
        m = np.zeros_like(x, bool)
        for a, b in pts:
            m |= np.hypot(x - a, y - b) < r
        return m

    layer(-stud_len, lambda x, y: near_any(x, y, pk, 0.006), 170.0)                 # 스터드 끝면
    if bolts:
        layer(-stud_len, lambda x, y: near_any(x, y, bolts, 0.006), 170.0)          # 가짜 돌기 (같은 높이)
    layer(0.0, lambda x, y: np.hypot(x, y) < 0.070, 120.0)                          # 허브 면
    layer(0.025, lambda x, y: (np.hypot(x, y) >= 0.070) & (np.hypot(x, y) < 0.150), 95.0)   # 브레이크 디스크
    m = ~done
    depth[m], gray[m] = H0[2] + 0.25, 70.0                                           # 너클·휠하우스
    gray = gray + rng.normal(0, 4.0, gray.shape)
    if clutter >= 2:                                      # 반사광: 디스크 면에서 1~3 cm 떠 있는 밝은 점 무리
        for _ in range(3):
            a0 = rng.uniform(0, 2 * math.pi)
            off = rng.uniform(0.005, 0.03)
            t, P = _hit(R, H0 - (0.025 - off) * n, n)
            rel = P - (H0 - (0.025 - off) * n)
            x, y = rel @ e1, rel @ e2
            m = (np.hypot(x - 0.11 * math.cos(a0), y - 0.11 * math.sin(a0)) < 0.02)
            depth[m], gray[m] = t[m], 220.0
    if clutter >= 1:
        depth = _flying(depth, rng)
    rgb = np.repeat(np.clip(gray, 0, 255).astype(np.uint8)[..., None], 3, axis=2)
    tip = H0 + stud_len * n
    studs = np.array([tip + a * e1 + b * e2 for a, b in pk])
    gt = {"center": tip, "axis_out": n, "studs": studs, "rim_r": None}
    return rgb, depth.astype(np.float32), K, np.eye(4), gt
