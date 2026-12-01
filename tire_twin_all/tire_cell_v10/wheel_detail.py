# -*- coding: utf-8 -*-
"""
휠·타이어 정밀 외형 (v10). 물리(충돌체·질량·치수)는 v7 차량 에셋 그대로 두고, 보이는 모양만 바꾼다.

  add_detail(stage, wheel_path, key, corner)   -> wheel_path/detail/... 메시 추가 (충돌 없음)
  hide_old(stage, wheel_path)                  -> v7 의 단순 외형(타이어·림·직선 스포크)을 guide 로 돌려 안 보이게 (충돌체는 그대로 동작)

타이어: 비드 - 사이드월 볼록면 - 림 프로텍터 - 숄더 - 트레드(세로 홈 4줄 + 숄더 가로 홈). 규격은 차종 실제값 (225/45R17 등)
휠: 림 플랜지(다이아몬드 컷 느낌의 밝은 립) + 배럴 + 오목한 스포크 + 센터 캡 + 밸브. 스포크 구성은 차종 순정 휠의 구성(갈래 수·형태)을 따름:
    아반떼 CN7 17"  : 5 갈래 V 형 쌍 스포크 (투톤)
    K5 DL3 18"      : 5 갈래 Y 형 스포크 (투톤)
    그랜저 GN7 18"  : 10 갈래 사선(터빈형) 스포크 (투톤)
    K9 RJ 19"       : 10 쌍(20 가닥) 가는 멀티 스포크 (실버)
"""
import json
import math
import os

from pxr import Gf, UsdGeom

HERE = os.path.dirname(os.path.abspath(__file__))
V7 = os.path.normpath(os.path.join(HERE, "..", "tire_cell_v12", "assets"))   # 12/01: v7 폴더를 v12/assets 로 통합
LOOKS = "/World/Looks"
OLD_VISUALS = ("tire", "rim_barrel", "pad_inner", "pad_outer") + tuple("pad_web_%d" % i for i in range(5)) + tuple("lug_seat_%d" % i for i in range(5))
# 너트 포켓 (승용 알로이 휠): 너트는 휠 중앙 면보다 안쪽에 앉음
SEAT_T = 0.012          # 허브 장착면 -> 너트 자리(60도 테이퍼 시트)까지 살 두께 [가정: 스터드 노출 27 mm, 나사 물림 15 mm]
FACE_T = 0.050          # 허브 장착면 -> 휠 중앙 바깥면 (포켓 깊이 = FACE_T - SEAT_T = 38 mm) [가정]
POCKET_R = 0.017        # 포켓 반지름 (지름 34 mm: 21 mm 육각용 얇은 벽 소켓 지름 28 mm + 여유 3 mm) [가정]
NUT_LEN = 0.0315        # 현대·기아 순정 호환 너트 M12x1.5, 21 mm 육각, 60도 테이퍼, 길이 31.5 mm (52950-M1000 호환품 표기값)
STUD_EXPOSED = 0.027    # 스터드 노출 길이 [가정, 일반 승용 25~30 mm]
STYLES = {
    "avante_cn7": {"kind": "v_pair", "groups": 5, "spread": 14.0, "w": (0.024, 0.017), "two_tone": True},
    "k5_dl3": {"kind": "y", "groups": 5, "spread": 15.0, "w": (0.036, 0.026, 0.017), "two_tone": True},
    "grandeur_gn7": {"kind": "swept", "groups": 10, "sweep": 11.0, "w": (0.028, 0.019), "two_tone": True},
    "k9_rj": {"kind": "twin", "groups": 10, "gap": 4.2, "w": (0.013, 0.010), "two_tone": False},
}


def geom(key, corner):
    spec = json.load(open(os.path.join(V7, "car_specs.json")))
    ax = spec[key]["front" if corner[0] == "F" else "rear"]
    w, asp, inch = ax["tire"]
    g = {"HW": w / 2000.0, "RIM_R": inch * 0.0254 / 2}
    g["R"] = g["RIM_R"] + w / 1000.0 * asp / 100.0
    g["PAD0"] = ax["offset_mm"] / 1000.0
    g["PAD1"] = g["PAD0"] + 0.025
    g["SEAT"], g["FACE"] = g["PAD0"] + SEAT_T, g["PAD0"] + FACE_T
    g["PCD_R"] = spec["_common"]["pcd_mm"] / 2000.0
    g["BORE_R"] = spec["_common"]["hub_bore_mm"] / 2000.0
    g["label"] = "%d/%dR%d" % (w, asp, inch)
    return g


def _mat(stage, name, rgb, metal, rough):
    from pxr import Sdf, UsdShade
    path = LOOKS + "/" + name
    m = UsdShade.Material.Get(stage, path)
    if m and m.GetPrim().IsValid():
        return m
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m


def _mesh(stage, path, pts, counts, idx, mat, smooth=False):
    from pxr import UsdShade
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    if smooth:                                               # 꼭짓점 법선 평균 -> 둥근 면이 매끈하게 보임
        import numpy as np
        P = np.array(pts, dtype=float)
        N = np.zeros_like(P)
        k = 0
        for c in counts:
            f = idx[k:k + c]
            n = np.cross(P[f[1]] - P[f[0]], P[f[2]] - P[f[0]])
            for i in f:
                N[i] += n
            k += c
        ln = np.linalg.norm(N, axis=1)
        ln[ln == 0] = 1.0
        N /= ln[:, None]
        m.CreateNormalsAttr([Gf.Vec3f(*[float(v) for v in n]) for n in N])
        m.SetNormalsInterpolation("vertex")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    return m


def revolve(profile, n, mod=None):
    """열린 단면 [(r, z)...] 을 Z 축 둘레로 회전. mod(k, j) -> 반경 보정 [m] (k: 각도 칸, j: 단면 점)"""
    pts, counts, idx = [], [], []
    m = len(profile)
    for k in range(n):
        a = 2 * math.pi * k / n
        c, s = math.cos(a), math.sin(a)
        for j, (r, z) in enumerate(profile):
            rr = r + (mod(k, j) if mod else 0.0)
            pts.append((rr * c, rr * s, z))
    for k in range(n):
        k2 = (k + 1) % n
        for j in range(m - 1):
            idx += [k * m + j, k2 * m + j, k2 * m + j + 1, k * m + j + 1]
            counts.append(4)
    return pts, counts, idx


# ----------------------------------------------------------------------------- 타이어
def tire_profile(g):
    """바깥 윤곽 (r, z): -z 쪽 비드에서 +z 쪽 비드까지. 반환: (점, 숄더 홈이 들어갈 점 번호, 세로 홈 바닥 점 번호)"""
    R, RR, HW = g["R"], g["RIM_R"], g["HW"]
    H = R - RR
    half = [(RR - 0.006, 0.80 * HW), (RR + 0.004, 0.86 * HW), (RR + 0.014, 0.905 * HW),          # 비드, 림 프로텍터
            (RR + 0.020, 0.955 * HW), (RR + 0.026, 0.93 * HW),
            (RR + 0.22 * H + 0.012, 0.975 * HW), (RR + 0.42 * H, 1.000 * HW), (RR + 0.60 * H, 0.992 * HW),   # 사이드월 볼록면
            (RR + 0.74 * H, 0.985 * HW), (RR + 0.745 * H, 0.972 * HW), (RR + 0.80 * H, 0.968 * HW), (RR + 0.805 * H, 0.958 * HW),  # 글자 띠(돋음)
            (R - 0.030, 0.945 * HW), (R - 0.016, 0.905 * HW), (R - 0.007, 0.855 * HW), (R - 0.0025, 0.790 * HW)]  # 숄더
    sh = [len(half) - 3, len(half) - 2, len(half) - 1]         # 숄더 블록 점 (반쪽 기준)
    tread, bottoms = [], []
    TW = 0.790 * HW
    crown = lambda z: R - 0.0025 * (z / TW) ** 2               # noqa: E731  트레드 크라운
    gz = [0.56 * TW, 0.19 * TW]
    edges = []
    for zc in (-gz[0], -gz[1], gz[1], gz[0]):
        edges.append((zc - 0.0055, zc + 0.0055))
    z_prev = -TW
    for z0, z1 in edges:
        tread += [(crown(z0), z0), (crown(z0) - 0.0075, z0 + 0.0012), (crown(z1) - 0.0075, z1 - 0.0012), (crown(z1), z1)]
    left = [(r, -z) for r, z in half]                           # -z 쪽: 비드 -> 숄더
    prof = left + tread + half[::-1]
    nL = len(left)
    sh_idx = [i for i in sh] + [len(prof) - 1 - i for i in sh]
    bottoms = [nL + 4 * i + 1 for i in range(4)] + [nL + 4 * i + 2 for i in range(4)]
    return prof, set(sh_idx), set(bottoms)


def build_tire(stage, root, g, n=180):
    rubber = _mat(stage, "tire_rubber_v10", (0.022, 0.022, 0.024), 0.0, 0.82)
    prof, sh, _ = tire_profile(g)
    lat = lambda k, j: (-0.0045 if (j in sh and k % 5 == 0) else 0.0)   # noqa: E731  숄더 가로 홈 (36 개)
    return _mesh(stage, root + "/tire", *revolve(prof, n, lat), rubber)


# ----------------------------------------------------------------------------- 림
def build_rim(stage, root, g, two_tone):
    RR, HW = g["RIM_R"], g["HW"]
    bright = _mat(stage, "alloy_cut_v10", (0.86, 0.87, 0.89), 1.0, 0.16)
    body = _mat(stage, "alloy_dark_v10", (0.13, 0.135, 0.15), 0.9, 0.38) if two_tone else _mat(stage, "alloy_silver_v10", (0.74, 0.75, 0.77), 1.0, 0.24)
    zf = HW - 0.0125                                           # 플랜지 바깥면
    lip = [(RR - 0.030, zf - 0.014), (RR - 0.022, zf - 0.004), (RR - 0.008, zf), (RR + 0.006, zf), (RR + 0.0125, zf - 0.003), (RR + 0.0125, zf - 0.010)]
    _mesh(stage, root + "/rim_lip", *revolve(lip, 96), bright, smooth=True)
    barrel = [(RR + 0.0125, zf - 0.010), (RR + 0.002, zf - 0.016), (RR - 0.001, zf - 0.030), (RR - 0.022, zf - 0.060), (RR - 0.030, 0.0),
              (RR - 0.022, -(zf - 0.060)), (RR - 0.001, -(zf - 0.030)), (RR + 0.002, -(zf - 0.016)), (RR + 0.0125, -(zf - 0.010)), (RR + 0.0125, -zf), (RR - 0.012, -zf),
              (RR - 0.030, -(zf - 0.050)), (RR - 0.040, 0.0), (RR - 0.036, zf - 0.050), (RR - 0.030, zf - 0.014)]
    _mesh(stage, root + "/rim_barrel", *revolve(barrel, 96), body, smooth=True)
    # 밸브
    a = math.radians(18.0)
    v = UsdGeom.Cylinder.Define(stage, root + "/valve")
    v.CreateRadiusAttr(0.0045)
    v.CreateHeightAttr(0.034)
    v.CreateAxisAttr("Z")
    vx = UsdGeom.Xformable(v)
    vx.AddTranslateOp().Set(Gf.Vec3d((RR - 0.034) * math.cos(a), (RR - 0.034) * math.sin(a), zf - 0.040))
    vx.AddRotateZOp().Set(18.0)
    vx.AddRotateYOp().Set(-35.0)
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(v.GetPrim()).Bind(_mat(stage, "tire_rubber_v10", (0.022, 0.022, 0.024), 0.0, 0.82))
    return bright, body


# ----------------------------------------------------------------------------- 스포크
def ribbon(path_fn, w_fn, zf_fn, t_fn, n=14):
    """스포크 한 가닥: 중심선 path_fn(s) -> (r, 각도 rad), 폭 w_fn(s), 윗면 z zf_fn(r), 두께 t_fn(s). 윗면/옆·아랫면을 따로 반환"""
    top, side = ([], [], []), ([], [], [])
    ring = []
    for i in range(n + 1):
        s = i / n
        r, a = path_fn(s)
        r2, a2 = path_fn(min(1.0, s + 1e-3))
        r1, a1 = path_fn(max(0.0, s - 1e-3))
        p = (r * math.cos(a), r * math.sin(a))
        d = (r2 * math.cos(a2) - r1 * math.cos(a1), r2 * math.sin(a2) - r1 * math.sin(a1))
        ln = math.hypot(*d) or 1.0
        nx, ny = -d[1] / ln, d[0] / ln
        hw, z, t = w_fn(s) / 2, zf_fn(r), t_fn(s)
        cz = 0.0025                                           # 모서리 따냄
        ring.append([(p[0] + nx * (hw - cz), p[1] + ny * (hw - cz), z), (p[0] - nx * (hw - cz), p[1] - ny * (hw - cz), z),
                     (p[0] - nx * hw, p[1] - ny * hw, z - cz), (p[0] - nx * hw * 0.8, p[1] - ny * hw * 0.8, z - t),
                     (p[0] + nx * hw * 0.8, p[1] + ny * hw * 0.8, z - t), (p[0] + nx * hw, p[1] + ny * hw, z - cz)])
    for i in range(n + 1):
        top[0].extend(ring[i][:2])
        side[0].extend(ring[i])
    for i in range(n):
        top[2].extend([2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1])
        top[1].append(4)
        for j in range(1, 6):
            j2 = (j + 1) % 6
            side[2].extend([6 * i + j, 6 * i + 6 + j, 6 * i + 6 + j2, 6 * i + j2])
            side[1].append(4)
    return top, side


def _merge(parts):
    pts, counts, idx = [], [], []
    for p, c, i in parts:
        b = len(pts)
        pts += p
        counts += c
        idx += [b + v for v in i]
    return pts, counts, idx


def build_spokes(stage, root, g, style, lug0, bright, body):
    RR, HW, P1 = g["RIM_R"], g["HW"], g["FACE"]
    r_a, r_b = 0.080, RR - 0.026
    z_a, z_b = P1 - 0.001, HW - 0.024
    zf = lambda r: z_a + (z_b - z_a) * max(0.0, min(1.0, (r - r_a) / (r_b - r_a))) ** 1.7      # noqa: E731  오목한 면
    tk = lambda s: 0.026 - 0.008 * s                             # noqa: E731
    rad = math.radians
    tops, sides = [], []
    G = style["groups"]
    for k in range(G):
        a0 = rad(lug0 + 360.0 / G * (k + 0.5))                   # 너트 구멍 사이
        kind = style["kind"]
        if kind == "v_pair":
            for sgn in (-1, 1):
                w0, w1 = style["w"]
                pf = lambda s, sgn=sgn: (r_a + (r_b - r_a) * s, a0 + sgn * rad(2.5 + (style["spread"] - 2.5) * s))   # noqa: E731
                t, sd = ribbon(pf, lambda s: w0 + (w1 - w0) * s, zf, tk)
                tops.append(t)
                sides.append(sd)
        elif kind == "y":
            w0, w1, w2 = style["w"]
            r_m = r_a + 0.52 * (r_b - r_a)
            t, sd = ribbon(lambda s: (r_a + (r_m - r_a) * s, a0), lambda s: w0 + (w1 - w0) * s, zf, tk, n=8)
            tops.append(t)
            sides.append(sd)
            for sgn in (-1, 1):
                pf = lambda s, sgn=sgn: (r_m - 0.012 + (r_b - r_m + 0.012) * s, a0 + sgn * rad(style["spread"]) * s ** 0.85)   # noqa: E731
                t, sd = ribbon(pf, lambda s: w1 * 0.72 + (w2 - w1 * 0.72) * s, zf, lambda s: 0.022 - 0.006 * s, n=10)
                tops.append(t)
                sides.append(sd)
        elif kind == "swept":
            w0, w1 = style["w"]
            pf = lambda s: (r_a + (r_b - r_a) * s, a0 + rad(style["sweep"]) * s ** 1.3)     # noqa: E731
            t, sd = ribbon(pf, lambda s: w0 + (w1 - w0) * s, zf, tk)
            tops.append(t)
            sides.append(sd)
        elif kind == "twin":
            w0, w1 = style["w"]
            for sgn in (-1, 1):
                pf = lambda s, sgn=sgn: (r_a + (r_b - r_a) * s, a0 + sgn * rad(style["gap"]))   # noqa: E731
                t, sd = ribbon(pf, lambda s: w0 + (w1 - w0) * s, zf, tk)
                tops.append(t)
                sides.append(sd)
    _mesh(stage, root + "/spoke_faces", *_merge(tops), bright)
    _mesh(stage, root + "/spoke_sides", *_merge(sides), body, smooth=False)
    build_center(stage, root, g, lug0, bright, body)


def build_center(stage, root, g, lug0, bright, body):
    """휠 중앙부: 바깥면(너트 포켓 5개가 뚫린 면) + 포켓 벽·바닥 + 옆면 + 센터 캡"""
    P0, SEAT, FACE, BR, PCD = g["PAD0"], g["SEAT"], g["FACE"], g["BORE_R"], g["PCD_R"]
    r_in, r_out = BR + 0.004, 0.094
    lugs = [(PCD * math.cos(math.radians(lug0 + 72.0 * i)), PCD * math.sin(math.radians(lug0 + 72.0 * i))) for i in range(5)]
    # 바깥면: 극좌표 격자에서 포켓 안쪽 칸을 뺌 (가장자리는 아래 모따기 링이 덮음)
    nr, nt = 30, 360                                          # 촘촘한 격자: 포켓 둘레 톱니가 깃(collar) 아래에 다 가려짐
    pts, counts, idx = [], [], []
    for a in range(nt):
        th = 2 * math.pi * a / nt
        for b in range(nr + 1):
            r = r_in + (r_out - r_in) * b / nr
            pts.append((r * math.cos(th), r * math.sin(th), FACE))
    for a in range(nt):
        a2 = (a + 1) % nt
        for b in range(nr):
            q = [a * (nr + 1) + b, a2 * (nr + 1) + b, a2 * (nr + 1) + b + 1, a * (nr + 1) + b + 1]
            cx = sum(pts[i][0] for i in q) / 4
            cy = sum(pts[i][1] for i in q) / 4
            if any(math.hypot(cx - lx, cy - ly) < POCKET_R + 0.004 for lx, ly in lugs):
                continue
            idx += q
            counts.append(4)
    _mesh(stage, root + "/center_face", pts, counts, idx, bright)
    wall_m = _mat(stage, "alloy_pocket_v10", (0.30, 0.31, 0.33), 1.0, 0.45)
    for i, (lx, ly) in enumerate(lugs):
        def at(prof, n=28):
            p, c, ix = revolve(prof, n)
            return [(x + lx, y + ly, z) for x, y, z in p], c, ix
        _mesh(stage, "%s/pocket_wall_%d" % (root, i), *at([(POCKET_R, SEAT), (POCKET_R, FACE - 0.0020)], n=48), wall_m, smooth=True)
        # 포켓 둘레 깃: 둥근 모따기 + 평평한 링 (바깥면 격자의 톱니 모양 가장자리를 덮음)
        _mesh(stage, "%s/pocket_chamfer_%d" % (root, i), *at([(POCKET_R, FACE - 0.0020), (POCKET_R + 0.0008, FACE - 0.0006), (POCKET_R + 0.0022, FACE + 0.0003),
                                                             (POCKET_R + 0.0085, FACE + 0.0003), (POCKET_R + 0.0090, FACE - 0.0004)], n=48), bright, smooth=True)
        _mesh(stage, "%s/pocket_seat_%d" % (root, i), *at([(0.0068, SEAT - 0.004), (0.0115, SEAT), (POCKET_R, SEAT)]), wall_m, smooth=True)
    # 옆면 (스포크 뿌리 쪽으로 내려감), 보어 벽
    _mesh(stage, root + "/center_side", *revolve([(r_out, FACE), (r_out + 0.004, FACE - 0.006), (r_out + 0.004, P0 + 0.004), (0.078, P0)], 96), body, smooth=True)
    _mesh(stage, root + "/center_bore", *revolve([(r_in, FACE), (BR + 0.0005, FACE - 0.004), (BR + 0.0005, P0)], 64), wall_m, smooth=True)
    _mesh(stage, root + "/center_back", *revolve([(BR + 0.0005, P0), (0.078, P0)], 64), wall_m)
    capm = _mat(stage, "center_cap_v10", (0.07, 0.07, 0.08), 0.6, 0.3)
    cap = [(0.0, FACE + 0.007), (0.016, FACE + 0.0068), (0.027, FACE + 0.0055), (0.0335, FACE + 0.003), (0.0355, FACE)]
    _mesh(stage, root + "/center_cap", *revolve(cap, 48), capm, smooth=True)
    _mesh(stage, root + "/center_ring", *revolve([(0.0355, FACE), (0.0375, FACE + 0.0022), (0.0395, FACE)], 48), bright, smooth=True)


def pocket_colliders(g, lug0):
    """휠 중앙부 충돌 형상 (볼록 조각들의 꼭짓점 목록). 포켓 안은 비어 있고 바닥은 너트 자리 높이.
    v7 의 평평한 패드 충돌체(bore_*, pad_outer_*, web_*, hole_*_*)를 대신함"""
    P0, SEAT, FACE, BR, PCD = g["PAD0"], g["SEAT"], g["FACE"], g["BORE_R"], g["PCD_R"]
    out = []

    def wedge(r0, r1, a_c, a_half, z0, z1, center=(0.0, 0.0)):
        c = math.cos(math.radians(a_half))
        pts = []
        for r in (r0 / c, r1 / c) if r0 > 0 else (r0, r1 / c):
            for sg in (-1, 1):
                a = math.radians(a_c + sg * a_half)
                for z in (z0, z1):
                    pts.append((center[0] + r * math.cos(a), center[1] + r * math.sin(a), z))
        return pts
    r_pi, r_po = PCD - POCKET_R, PCD + POCKET_R
    for k in range(16):
        out.append(("bore_%d" % k, wedge(BR + 0.0003, r_pi, 22.5 * k, 11.25, P0, FACE)))
        out.append(("outer_%d" % k, wedge(r_po, 0.094, 22.5 * k, 11.25, P0, FACE)))
    for i in range(5):
        a = lug0 + 72.0 * i
        for j, da in enumerate((27.5, 44.5)):                 # 포켓 사이 살
            out.append(("web_%d_%d" % (i, j), wedge(r_pi, r_po, a + da, 8.5, P0, FACE)))
        lx, ly = PCD * math.cos(math.radians(a)), PCD * math.sin(math.radians(a))
        for k in range(8):                                    # 포켓 바닥 (스터드 구멍 둘레)
            out.append(("seat_%d_%d" % (i, k), wedge(0.0072, POCKET_R, 45.0 * k, 22.5, P0, SEAT, center=(lx, ly))))
    return out


OLD_COLLIDERS = ["bore_%d" % k for k in range(16)] + ["pad_outer_%d" % k for k in range(16)] + ["web_%d" % i for i in range(5)] + ["hole_%d_%d" % (i, k) for i in range(5) for k in range(8)]


def lug_angle0():
    import importlib.util
    spec = importlib.util.spec_from_file_location("b2v7", os.path.join(V7, "build_scene_v2.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.lug_angle(0)


_LUG0 = None


def add_detail(stage, wheel_path, key, corner, tire_only=False):
    global _LUG0
    if _LUG0 is None:
        _LUG0 = lug_angle0()
    g = geom(key, corner)
    root = wheel_path + "/detail"
    UsdGeom.Xform.Define(stage, root)
    build_tire(stage, root, g)
    if tire_only:
        return g
    st = STYLES[key]
    bright, body = build_rim(stage, root, g, st["two_tone"])
    build_spokes(stage, root, g, st, _LUG0, bright, body)
    g["lug0"] = _LUG0
    return g


def hide_old(stage, wheel_path):
    """v7 의 단순 외형을 안 보이게: 메시(타이어·림)는 숨기고, 스포크 상자(충돌체 겸용)는 guide 로 (충돌은 계속 계산됨)"""
    for n in OLD_VISUALS:
        UsdGeom.Imageable(stage.OverridePrim(wheel_path + "/" + n)).CreatePurposeAttr("guide")
    for n in OLD_COLLIDERS:                                   # 평평한 패드 충돌체는 끔 -> pocket_colliders 로 대신 (build_v10 에서 추가)
        p = stage.GetPrimAtPath("%s/colliders/%s" % (wheel_path, n))
        if p:
            stage.OverridePrim(p.GetPath()).SetActive(False)
    for k in range(24):
        p = stage.GetPrimAtPath("%s/spoke_%d" % (wheel_path, k))
        if not p:
            break
        UsdGeom.Imageable(stage.OverridePrim(p.GetPath())).CreatePurposeAttr("guide")


if __name__ == "__main__":
    import sys
    from pxr import Usd
    key = sys.argv[1] if len(sys.argv) > 1 else "avante_cn7"
    st = Usd.Stage.CreateNew("/tmp/wheel_%s.usda" % key)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.Xform.Define(st, "/World")
    w = UsdGeom.Xform.Define(st, "/World/W")
    w.GetPrim().GetReferences().AddReference(os.path.join(V7, "cars", key + ".usda"), "/Vehicle/Wheel_FL")
    hide_old(st, "/World/W")
    add_detail(st, "/World/W", key, "FL")
    st.GetRootLayer().Save()
    print("saved", st.GetRootLayer().identifier)
