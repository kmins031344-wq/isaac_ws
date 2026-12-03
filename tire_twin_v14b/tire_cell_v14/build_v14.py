# -*- coding: utf-8 -*-
"""
tire_cell_v14 - 물리 씬 (차량 4종 무작위, 앞바퀴 2개 / 휠 4개)

  - 차량: ../assets/cars/*.usda (차체·서스펜션·허브·스터드·휠·너트 체결 관절이 들어 있는 물리 차량)를
          /World/Car 의 변형(variant) 4개로 넣음. 리프트 패드(정적 충돌체) 위에 차체 잭 포인트가 얹힘.
  - 휠 로봇: Kawasaki RS080N (v7 에셋 그대로) + 4조 그리퍼 (v7 구조, 조 행정·채널 폭만 4종 타이어에 맞춤) + 주행축
  - 너트 로봇: Kawasaki RS013N + v14 5축 너트 헤드 (임팩트 코어 5개, PCD 100~130 가변: 직선 관절 5 + 스핀들 회전 관절 5 + 캠 링) + RealSense D455 + 주행축,
              (v14: 너트 트레이 없음. 소켓 5개가 너트를 문 채로 기다림)
  - 휠 탈착기(펜스 밖, 뒤쪽), 보관대(펜스 안, 탈착기 옆), 철망 펜스(뒤로 걷힘), 라이트 커튼, 작업자 구역
  - 너트 20개: 키네마틱 강체. 붙어 있는 대상(허브·소켓)의 물리 자세(TF)를 따라감 -> cell_v14.py 가 움직임
  - 스터드 안내 관절(차축 방향 직선 관절): 너트가 다 풀리면 체결 관절 대신 켜져서 휠이 스터드에 걸려 있게 함
실행: python3 build_v14.py   (usd-core)   ->  tire_cell_v14.usdc  (plans/ 는 make_plans.py 로 먼저 만들어 둠)
"""
import json
import math
import os
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plan_v14 as P  # noqa: E402
import wheel_detail as WD  # noqa: E402
import make_textures as MT  # noqa: E402
import v14_layout as L  # noqa: E402

b2, ck = P.b2, P.ck
OUT = os.path.join(HERE, "tire_cell_v14.usdc")
V7R, V8R = "../assets", "../assets"   # 차량·로봇 에셋 (V14: assets/ 한 곳)
LOOKS = "/World/Looks"
PHYS = {"hz": 120, "carriage_w": 150.0, "carriage_n": 60.0, "tool_mass": 8.0, "spindle_mass": 0.25,   # v14: 헤드 합계 8.0 kg (나눔은 L.HEAD), 스핀들 1개 0.25 kg
         "nut_mass": 0.06,
        "rs080n_max_torque": [4000.0, 5500.0, 2500.0, 500.0, 500.0, 300.0],
        "rs013n_max_torque": [700.0, 900.0, 400.0, 60.0, 60.0, 40.0],
        "spindle_max_torque": 150.0, "spindle_rpm": 380.0,
        "rail_max_force_w": 8000.0, "rail_max_force_n": 3000.0}


def mat(name, rgb, metal=0.0, rough=0.5, opacity=1.0):
    return b2.material(STAGE, name, rgb, metal, rough, opacity, root=LOOKS)


def quatf(q):
    return Gf.Quatf(float(q[0]), Gf.Vec3f(float(q[1]), float(q[2]), float(q[3])))


def M4(T):
    return Gf.Matrix4d(*[float(v) for v in np.array(T).T.reshape(-1)])


def collide(prim, approx=None):
    UsdPhysics.CollisionAPI.Apply(prim)
    if approx:
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approx)
    return prim


def hex_ring(af, n, z, phase=0.0):
    """맞변 af 육각형 둘레를 n 등분 각도로 찍은 점 (n 은 6 의 배수: 꼭짓점이 정확히 들어감). 맞변 법선 = phase, phase+60, ..."""
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        d = (a - phase + math.pi / 6) % (math.pi / 3) - math.pi / 6       # 가장 가까운 맞변 법선과의 각도
        r = 0.5 * af / math.cos(d)
        pts.append((r * math.cos(a), r * math.sin(a), z))
    return pts


def socket_mesh(path, r_out, af, depth, z0, z1, body_mat, mouth_mat, n=36):
    """(12/02) 소켓 모양: 바깥 원통(z0~z1) + 입구(z1)의 육각 구멍(맞변 af, 깊이 depth) + 구멍 바닥. 입구 면은 밝은 색으로 따로 그림"""
    zb = z1 - depth
    outer0 = [(r_out * math.cos(2 * math.pi * i / n), r_out * math.sin(2 * math.pi * i / n), z0) for i in range(n)]
    outer1 = [(x, y, z1) for x, y, _ in outer0]
    inner1, innerb = hex_ring(af, n, z1), hex_ring(af, n, zb)
    pts = outer0 + outer1 + inner1 + innerb + [(0.0, 0.0, z0), (0.0, 0.0, zb)]
    c0, cb = 4 * n, 4 * n + 1
    counts, idx = [], []
    for i in range(n):
        j = (i + 1) % n
        idx += [i, j, n + j, n + i]                           # 바깥 옆면
        idx += [2 * n + i, 2 * n + j, 3 * n + j, 3 * n + i]   # 육각 구멍 옆면
        idx += [c0, j, i]                                     # 뒤 끝 막음
        idx += [cb, 3 * n + i, 3 * n + j]                     # 구멍 바닥
        counts += [4, 4, 3, 3]
    b2.mesh(STAGE, path, pts, counts, idx, body_mat)
    mi, mc = [], []
    for i in range(n):                                        # 입구 면: 바깥 원 -> 육각형 (환형)
        j = (i + 1) % n
        mi += [i, j, n + j, n + i]
        mc.append(4)
    b2.mesh(STAGE, path + "_mouth", outer1 + [(x, y, z1 + 0.0002) for x, y, _ in inner1], mc, mi, mouth_mat)


def contact_report(prim):
    prim.AddAppliedSchema("PhysxContactReportAPI")
    prim.CreateAttribute("physxContactReport:threshold", Sdf.ValueTypeNames.Float).Set(0.0)


# ----------------------------------------------------------------------------- 환경
def picture(path, name, origin, u_dir, size):
    """벽에 붙이는 그림 한 장 (네모 판 + 그림 파일). origin = 왼쪽 아래 모서리, u_dir = 그림의 가로 방향(단위 벡터), 세로는 +z"""
    w, h = size
    u = np.array(u_dir, float)
    o = np.array(origin, float)
    pts = [o, o + u * w, o + u * w + np.array([0, 0, h]), o + np.array([0, 0, h])]
    m = UsdGeom.Mesh.Define(STAGE, path)
    m.CreatePointsAttr([Gf.Vec3f(*[float(v) for v in p]) for p in pts])
    m.CreateFaceVertexCountsAttr([4])
    m.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
    mp = LOOKS + "/pic_" + name
    mt = UsdShade.Material.Get(STAGE, mp)
    if not (mt and mt.GetPrim().IsValid()):
        mt = UsdShade.Material.Define(STAGE, mp)
        sh = UsdShade.Shader.Define(STAGE, mp + "/shader")
        sh.CreateIdAttr("UsdPreviewSurface")
        rd = UsdShade.Shader.Define(STAGE, mp + "/st")
        rd.CreateIdAttr("UsdPrimvarReader_float2")
        rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tx = UsdShade.Shader.Define(STAGE, mp + "/tex")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./textures/%s.png" % name))
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result")
        tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb")
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.85)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        mt.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mt)
    return m


ROOM = {"x": (-7.00, L.CX2 + 4.20), "y": (L.WALL_Y + 0.10, 8.50), "h": 4.2}      # 22.6 m x 15.5 m

# 안전 규정 반영 (ISO 10218-2:2025, ISO 13855, ISO 13857:2019, 산업안전보건기준에 관한 규칙 제223조). 로봇 경로·공정 순서는 그대로 두고 씬 에셋만 바꿈
SAFE = {
    "mesh_pitch": 0.020,                       # 철망 간격 75 -> 20 mm (구멍 15 mm). ISO 13857: 구멍 20 mm 이하 -> 위험원까지 120 mm 이상. 휠 이동 자세(CARRY_X)는 펜스에서 0.70 m
    "handover_beams": (0.30, 0.60, 0.90, 1.20),  # 개구부 다중 빔 4줄 (ISO 13855 몸 감지 배치). 이전 0.95~1.83 m 5줄은 숙여서 아래로 지나갈 수 있었음
    "wait_gap": 0.50,                          # 작업자 대기 자리: 감시 구역(로봇 팔이 들어오는 작업자 구역) 바깥 가장자리에서 0.5 m
    "zone_w": 2.6,                             # 작업자 구역(= 영역 스캐너 감시 구역) 폭 [m], 펜스에서 바깥쪽으로
}


def worker_wait_xy(si):
    """작업자 대기 자리 (월드). si = 0 왼쪽, 1 오른쪽. 감시 구역 바깥, 탈착기와 같은 y"""
    if si == 0:
        return L.FENCE_X[0] - SAFE["zone_w"] - SAFE["wait_gap"], -L.CH_D
    return L.FENCE_X[1] + SAFE["zone_w"] + SAFE["wait_gap"], -L.CH_D


def build_lift(root, cx):
    """리프트(외형): 바퀴 안쪽 두 줄 런웨이 + 가위 다리"""
    blue = mat("lift_blue", (0.08, 0.22, 0.55), 0.5, 0.45)
    yel = mat("lift_yellow", (0.9, 0.68, 0.05), 0.4, 0.5)
    top = L.LIFT_TOP - 0.10
    for i, dx in enumerate((-0.42, 0.42)):
        x = cx + dx
        b2.box(STAGE, f"{root}/base_{i}", (0.28, 2.6, 0.05), (x, -1.55, 0.025), blue)
        b2.box(STAGE, f"{root}/runway_{i}", (0.24, 2.4, 0.08), (x, -1.55, top - 0.04), blue)
        h = top - 0.10
        Ls, ang = math.hypot(1.9, h), math.degrees(math.atan2(h, 1.9))
        for j, s in enumerate((1, -1)):
            b2.box(STAGE, f"{root}/leg_{i}_{j}", (0.05, Ls, 0.09), (x + 0.08 * s, -1.55, 0.05 + h / 2), yel, rot_x=s * ang)


def build_env():
    """정비소 (v7 환경과 같은 분위기, 가볍게): 바닥·벽·셔터·기둥·바닥선은 단순 형상, 랙·작업대·공구함 등 소품은 벽면 그림"""
    (x0, x1), (y0, y1), H = ROOM["x"], ROOM["y"], ROOM["h"]
    floor = mat("floor", (0.36, 0.37, 0.39), 0.0, 0.55)
    wall = mat("wall", (0.82, 0.83, 0.80), 0.0, 0.8)
    dado = mat("wall_dado", (0.52, 0.55, 0.56), 0.0, 0.7)
    col = mat("column", (0.70, 0.71, 0.69), 0.0, 0.8)
    yel = mat("line_yellow", (0.95, 0.78, 0.05), 0.0, 0.5)
    blu = mat("line_blue", (0.10, 0.40, 0.85), 0.0, 0.5)
    shut = mat("shutter", (0.66, 0.68, 0.70), 0.7, 0.4)
    g = b2.box(STAGE, "/World/Ground", (x1 - x0 + 0.4, y1 - y0 + 0.4, 0.1), ((x0 + x1) / 2, (y0 + y1) / 2, -0.05), floor)
    collide(g.GetPrim())
    R = "/World/Room"
    b2.box(STAGE, "/World/Wall_rear", (x1 - x0 + 0.4, 0.2, H), ((x0 + x1) / 2, L.WALL_Y, H / 2), wall)       # 로봇이 붙어 대기하는 벽
    b2.box(STAGE, R + "/dado_rear", (x1 - x0, 0.01, 1.2), ((x0 + x1) / 2, y0 + 0.005, 0.6), dado)
    b2.box(STAGE, R + "/wall_left", (0.2, y1 - y0, H), (x0 - 0.1, (y0 + y1) / 2, H / 2), wall)
    b2.box(STAGE, R + "/dado_left", (0.01, y1 - y0, 1.2), (x0 + 0.005, (y0 + y1) / 2, 0.6), dado)
    b2.box(STAGE, R + "/wall_right", (0.2, y1 - y0, H), (x1 + 0.1, (y0 + y1) / 2, H / 2), wall)
    b2.box(STAGE, R + "/dado_right", (0.01, y1 - y0, 1.2), (x1 - 0.005, (y0 + y1) / 2, 0.6), dado)
    # 앞벽 + 셔터 2개 (차는 앞에서 들어옴)
    doors = [(L.CX - 1.8, L.CX + 1.8), (L.CX2 - 1.8, L.CX2 + 1.8)]
    segs = [(x0, doors[0][0]), (doors[0][1], doors[1][0]), (doors[1][1], x1)]
    for i, (a, c) in enumerate(segs):
        b2.box(STAGE, f"{R}/wall_front_{i}", (c - a, 0.2, H), ((a + c) / 2, y1 + 0.1, H / 2), wall)
    for i, (a, c) in enumerate(doors):
        b2.box(STAGE, f"{R}/lintel_{i}", (c - a, 0.2, H - 3.2), ((a + c) / 2, y1 + 0.1, 3.2 + (H - 3.2) / 2), wall)
        b2.box(STAGE, f"{R}/shutter_box_{i}", (c - a + 0.2, 0.34, 0.34), ((a + c) / 2, y1 - 0.18, 3.38), shut)
        b2.box(STAGE, f"{R}/shutter_curtain_{i}", (c - a, 0.02, 0.6), ((a + c) / 2, y1 + 0.02, 2.9), shut)         # 열려 있는 셔터 (위쪽만 내려와 있음)
        for j, xx in enumerate((a, c)):
            b2.box(STAGE, f"{R}/shutter_rail_{i}_{j}", (0.08, 0.10, 3.2), (xx, y1 + 0.02, 1.6), shut)
    for i, (cx_, cy_) in enumerate(((x0 + 0.15, y0 + 0.15), (x0 + 0.15, y1 - 0.15), (x1 - 0.15, y0 + 0.15), (x1 - 0.15, y1 - 0.15), ((doors[0][1] + doors[1][0]) / 2, y1 - 0.15))):
        b2.box(STAGE, f"{R}/column_{i}", (0.3, 0.3, H), (cx_, cy_, H / 2), col)
    # 바닥선: 베이 2 테두리(노랑), 통로(파랑 점선)
    bx0, bx1, by0, by1 = L.CX2 - 1.45, L.CX2 + 1.45, -4.4, 1.5
    for i, (cx_, cy_, sx, sy) in enumerate((((bx0 + bx1) / 2, by0, bx1 - bx0, 0.08), ((bx0 + bx1) / 2, by1, bx1 - bx0, 0.08), (bx0, (by0 + by1) / 2, 0.08, by1 - by0), (bx1, (by0 + by1) / 2, 0.08, by1 - by0))):
        b2.box(STAGE, f"/World/Lines/bay2_{i}", (sx, sy, 0.003), (cx_, cy_, 0.002), yel)
    k = 0
    xx = x0 + 1.0
    while xx < x1 - 1.0:
        b2.box(STAGE, f"/World/Lines/walk_{k}", (0.6, 0.08, 0.003), (xx, 4.6, 0.002), blu)
        xx += 1.1
        k += 1
    # 벽면 그림 (왼쪽 벽: 타이어 랙 2개·공구함·작업대, 뒷벽: 컴프레서·드럼통·표지판)
    xl = x0 + 0.012
    y = 5.6
    for nm in ("rack_new", "rack_used", "toolchest", "workbench"):       # 왼쪽 벽: 방 안에서 보면 +y 가 오른쪽
        w, h = MT.SIZES[nm]
        picture(f"{R}/pic_{nm}", nm, (xl, y - w, 0.0), (0, 1, 0), (w, h))
        y -= w + 0.35
    UsdLux.DomeLight.Define(STAGE, "/World/DomeLight").CreateIntensityAttr(900.0)
    sun = UsdLux.DistantLight.Define(STAGE, "/World/SunLight")
    sun.CreateIntensityAttr(2200.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(40, 25, 0))
    build_lift("/World/Lift", L.CX)
    import decor_v14                                              # v14b: 정비소 분위기 장식 (바닥·벽 색, 벽 띠, 기둥 줄무늬)
    decor_v14.apply(STAGE, ROOM, (doors[0][1] + doors[1][0]) / 2, L.CX)


def strip_physics(root):
    """그 아래의 물리(강체·관절·충돌)를 모두 뗌 -> 세워 둔 외형만 남음"""
    off = [p.GetPath() for p in Usd.PrimRange(STAGE.GetPrimAtPath(root)) if p.IsA(UsdPhysics.Joint) or p.GetName() == "colliders"]
    for pth in off:
        if STAGE.GetPrimAtPath(pth):
            STAGE.OverridePrim(pth).SetActive(False)
    for p in list(Usd.PrimRange(STAGE.GetPrimAtPath(root))):
        kill = [s for s in p.GetAppliedSchemas() if s.startswith("Physics") or s.startswith("Physx")]
        if kill:
            STAGE.OverridePrim(p.GetPath()).SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=kill))


def build_bay2(key="k5_dl3"):
    """옆 리프트 + 대기 차량 (외형만, 물리 없음)"""
    info = L.car_info(key)
    dx = L.CX2 - L.CX
    build_lift("/World/Bay2/Lift", L.CX2)
    T = np.array(info["T_car"]).copy()
    T[0, 3] += dx
    v = UsdGeom.Xform.Define(STAGE, "/World/Bay2/Car")
    v.GetPrim().GetReferences().AddReference(V7R + "/" + info["file"], "/Vehicle")
    v.AddTransformOp().Set(M4(T))
    strip_physics("/World/Bay2/Car")
    padm = mat("lift_pad", (0.03, 0.03, 0.03), 0.0, 0.9)
    for i, j in enumerate(info["jacks"]):
        b2.cyl(STAGE, f"/World/Bay2/pad_{i}", 0.055, 0.04, (j[0] + dx, j[1], L.LIFT_TOP - 0.02), padm)


def build_station():
    """작업자 구역 바닥 표시 (양쪽 펜스 밖: v14 컨베이어 바깥 끝 + 탈착기·공기주입기·밸런서 U자)"""
    zone = mat("worker_zone", (0.10, 0.55, 0.25), 0.0, 0.6)
    ya, yb = -L.WK_ZONE[2], -L.WK_ZONE[1]
    zw = L.FENCE_X[0] - L.WK_ZONE[0]
    zb = L.BEAM_X - L.WK_ZONE[0]                    # (12/01) 터널(펜스 ~ 빔) 안은 작업자 구역이 아님
    yt = -L.TUNNEL_Y[0]
    for i, sg in enumerate((-1.0, 1.0)):                                                      # 양쪽 동일 (오른쪽은 x 대칭)
        xf = L.FENCE_X[i]
        b2.box(STAGE, f"/World/WorkerZone/floor_{i}", (zb, yb - ya, 0.002), (xf + sg * (zw - zb / 2), (ya + yb) / 2, 0.001), zone)
        b2.box(STAGE, f"/World/WorkerZone/floor_front_{i}", (zw - zb, yb - yt, 0.002), (xf + sg * (zw - zb) / 2, (yt + yb) / 2, 0.001), zone)
    build_safety(ya, yb)


def build_safety(ya, yb):
    """안전 장치 (외형만, 충돌 없음). 로봇 RS080N 이 개구부로 탈착기·밸런서까지 팔을 뻗으므로 작업자 구역을 감시 구역으로 둠:
      - 영역 스캐너 2대 (개구부 양 끝, 바닥 0.2 m): 작업자 구역 바닥 전체가 감시 구역 (ISO 10218-2:2025 감응형 방호장치)
      - 감시 구역 테두리 노란·검정 줄
      - 작업자 대기 자리 (감시 구역 밖) + 비상정지·리셋 스탠드 (재시작은 구역 밖에서 리셋 버튼으로만)
      - 차량 진입부 양쪽 비상정지 스탠드
    동작 규칙(인터록)은 /World customData "v14:safety" 에 적어 둠 (cell_v14 은 읽지 않음)"""
    tape_y, tape_k = mat("safety_tape_yellow", (0.95, 0.80, 0.05), 0.0, 0.6), mat("safety_tape_black", (0.05, 0.05, 0.05), 0.0, 0.6)
    scan_y, scan_k = mat("scanner_yellow", (0.95, 0.75, 0.05), 0.2, 0.4), mat("scanner_window", (0.05, 0.05, 0.06), 0.0, 0.1)
    estop_r, post = mat("estop_red", (0.85, 0.05, 0.05), 0.0, 0.4), mat("estop_post", (0.95, 0.78, 0.05), 0.2, 0.5)
    reset_b, wait_m = mat("reset_blue", (0.10, 0.30, 0.85), 0.0, 0.4), mat("wait_spot", (0.92, 0.92, 0.90), 0.0, 0.6)
    T, zw = 0.05, L.FENCE_X[0] - L.WK_ZONE[0]            # v14: 작업자 구역 표시 폭 (감시 구역 아님: 로봇 팔이 들어오지 않음)

    def stand(path, x, y):
        """비상정지 + 리셋 스탠드: 기둥 1.0 m, 노란 함, 빨간 버섯 버튼, 파란 리셋 버튼"""
        b2.box(STAGE, path + "/foot", (0.30, 0.30, 0.02), (x, y, 0.01), post)
        b2.box(STAGE, path + "/post", (0.06, 0.06, 1.00), (x, y, 0.51), post)
        b2.box(STAGE, path + "/box", (0.14, 0.14, 0.14), (x, y, 1.08), post)
        b2.cyl(STAGE, path + "/estop", 0.035, 0.03, (x, y, 1.165), estop_r)
        b2.cyl(STAGE, path + "/reset", 0.015, 0.015, (x + 0.075, y, 1.10), reset_b, axis="X")

    for i, (xf, sgn) in enumerate(((L.FENCE_X[0], -1.0), (L.FENCE_X[1], 1.0))):
        Z = f"/World/Safety/zone_{i}"
        xo = xf + sgn * zw                                     # 감시 구역 바깥 가장자리
        # 테두리 줄 (펜스 쪽은 펜스가 경계라 생략): 바깥 1줄 + 앞뒤 2줄, 노랑 바탕에 검정 마디
        for k, (cx_, cy_, sx_, sy_) in enumerate(((xo, (ya + yb) / 2, T, yb - ya), (xf + sgn * zw / 2, ya, zw, T), (xf + sgn * zw / 2, yb, zw, T))):
            b2.box(STAGE, f"{Z}/tape_{k}", (sx_, sy_, 0.003), (cx_, cy_, 0.0025), tape_y)
            n = int(max(sx_, sy_) / 0.30)
            for j in range(0, n, 2):
                t = -0.5 + (j + 0.5) / n
                if sx_ > sy_:
                    b2.box(STAGE, f"{Z}/tape_{k}_k{j}", (sx_ / n, T, 0.0032), (cx_ + t * sx_, cy_, 0.0026), tape_k)
                else:
                    b2.box(STAGE, f"{Z}/tape_{k}_k{j}", (T, sy_ / n, 0.0032), (cx_, cy_ + t * sy_, 0.0026), tape_k)
        # v14: 로봇이 작업자 구역에 들어오지 않으므로 영역 스캐너·대기 자리는 없음. 작업자 자리 옆에 비상정지·리셋 스탠드
        wxl = L.WK_WORKER[0] - 0.60
        stand(f"{Z}/estop_worker", wxl if i == 0 else 2 * L.CX - wxl, -L.WK_WORKER[1] + 0.55)
        # 차량 진입부 비상정지 (펜스 바깥, 앞 라이트 커튼 옆)
        stand(f"/World/Safety/estop_front_{i}", xf + sgn * 0.55, L.FENCE_Y[1] - 0.40)     # 펜스 레일(x 바깥 0.25 m 까지)과 겹치지 않게


# ----------------------------------------------------------------------------- 차량 (변형 4개)
def build_cars():
    car = UsdGeom.Xform.Define(STAGE, "/World/Car")
    vs = car.GetPrim().GetVariantSets().AddVariantSet("model")
    infos = {}
    padm = mat("lift_pad", (0.03, 0.03, 0.03), 0.0, 0.9)
    band = mat("new_tire_band", (0.10, 0.45, 0.95), 0.0, 0.5)
    WD.LOOKS = LOOKS
    for nm, rgb, me, ro in (("tire_rubber_v14", (0.022, 0.022, 0.024), 0.0, 0.82), ("alloy_cut_v14", (0.86, 0.87, 0.89), 1.0, 0.16),
                            ("alloy_dark_v14", (0.13, 0.135, 0.15), 0.9, 0.38), ("alloy_silver_v14", (0.74, 0.75, 0.77), 1.0, 0.24),
                            ("center_cap_v14", (0.07, 0.07, 0.08), 0.6, 0.3)):
        WD._mat(STAGE, nm, rgb, me, ro)                      # 변형(variant) 밖에 미리 만들어 둠
    for key in L.CARS:
        info = L.car_info(key)
        infos[key] = info
        vs.AddVariant(key)
        vs.SetVariantSelection(key)
        with vs.GetVariantEditContext():
            v = UsdGeom.Xform.Define(STAGE, "/World/Car/Vehicle")
            v.GetPrim().GetReferences().AddReference(V7R + "/" + info["file"], "/Vehicle")
            v.AddTransformOp().Set(M4(info["T_car"]))
            for c in ("FL", "FR", "RL", "RR"):
                STAGE.OverridePrim(f"/World/Car/Vehicle/Hub_{c}/nuts").SetActive(False)       # 허브의 너트 외형 -> 따로 만든 너트 20개로 대신
                w = STAGE.OverridePrim(f"/World/Car/Vehicle/Wheel_{c}")
                fp = UsdPhysics.FilteredPairsAPI.Apply(w)                                       # 휠-허브 접촉 대신 체결/스터드 안내 관절로
                fp.CreateFilteredPairsRel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Hub_{c}"), Sdf.Path("/World/Car/Vehicle/Body")])   # 휠-차체: 처짐 자세에서 휠하우스 판과 겹침 -> 제외 (휠과 차체 간격은 계획 단계에서 검사)
                contact_report(w)
                WD.hide_old(STAGE, f"/World/Car/Vehicle/Wheel_{c}")       # 휠·타이어 정밀 외형 (물리는 그대로)
                g = WD.add_detail(STAGE, f"/World/Car/Vehicle/Wheel_{c}", key, c)
                for nm, pts in WD.pocket_colliders(g, g["lug0"]):               # 휠 중앙부 충돌체: 너트 포켓이 뚫린 형상
                    cm = UsdGeom.Mesh.Define(STAGE, f"/World/Car/Vehicle/Wheel_{c}/detail/col/{nm}")
                    cm.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                    cm.CreateFaceVertexCountsAttr([3] * (len(pts) - 2))
                    cm.CreateFaceVertexIndicesAttr([i for k in range(1, len(pts) - 1) for i in (0, k, k + 1)])
                    cm.CreateSubdivisionSchemeAttr("none")
                    cm.CreatePurposeAttr("guide")
                    cp = cm.GetPrim()
                    collide(cp, "convexHull")
                    cp.AddAppliedSchema("PhysxCollisionAPI")
                    cp.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(0.0004)
                    cp.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
                for i in range(5):                                             # 스터드 외형: 노출 27 mm (너트 안에 들어가게)
                    sp = STAGE.GetPrimAtPath(f"/World/Car/Vehicle/Hub_{c}/stud_{i}")
                    if sp:
                        so = STAGE.OverridePrim(sp.GetPath())
                        tr = so.GetAttribute("xformOp:translate").Get()
                        L_new = WD.STUD_EXPOSED + 0.004
                        so.GetAttribute("height").Set(L_new)
                        so.GetAttribute("xformOp:translate").Set(Gf.Vec3d(tr[0], tr[1], g["PAD0"] - 0.004 + L_new / 2))
            contact_report(STAGE.OverridePrim("/World/Car/Vehicle/Body"))
            armm = mat("lift_arm", (0.95, 0.72, 0.05), 0.0, 0.6)
            for i, j in enumerate(info["jacks"]):                                              # 리프트 패드 (정적 충돌체)
                pd = b2.cyl(STAGE, f"/World/Car/LiftPads/pad_{i}", 0.055, 0.04, (j[0], j[1], L.LIFT_TOP - 0.02), padm)
                collide(pd.GetPrim())
                UsdShade.MaterialBindingAPI.Apply(pd.GetPrim()).Bind(UsdShade.Material(STAGE.GetPrimAtPath("/World/PhysMats/rubber")), UsdShade.Tokens.weakerThanDescendants, "physics")
                # 받침 팔: 리프트 상판(윗면 0.795)에서 잭 포인트까지 뻗어 패드를 받침. 차가 떠 보이지 않게 굵고 노랗게 (보이기만 함, 충돌체 아님)
                b2.box(STAGE, f"/World/Car/LiftPads/arm_{i}", (abs(j[0] - L.CX) - 0.30, 0.16, 0.06),
                       ((j[0] + L.CX + 0.42 * np.sign(j[0] - L.CX)) / 2, j[1], L.LIFT_TOP - 0.070), armm)
                b2.box(STAGE, f"/World/Car/LiftPads/block_{i}", (0.15, 0.15, 0.04), (j[0], j[1], L.LIFT_TOP - 0.020), padm)
            # 타이어 교체 표시용 타이어 (그 차의 타이어 메시 참조): 헌 것, 새 것(파란 띠)
            for c in ("FL", "FR", "RL", "RR"):
                tr = info["corners"][c]["tire_r"]
                # 헌 타이어: 작업자가 림에서 떼어 바닥 더미에 둔 것 (타이어 메시만)
                x = UsdGeom.Xform.Define(STAGE, f"/World/Car/Tires/{c}_old")
                x.AddTransformOp().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(0, 0, -5.0)))
                WD.add_detail(STAGE, f"/World/Car/Tires/{c}_old", key, c, tire_only=True)
                UsdGeom.Imageable(x).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
                # 새 타이어 표시: 휠을 따라다니는 파란 띠 2줄 (휠 좌표계, 차축 = z)
                x = UsdGeom.Xform.Define(STAGE, f"/World/Car/Tires/{c}_new")
                x.AddTransformOp().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(0, 0, -5.0)))
                hw = float(str(info["corners"][c]["tire"]).split("/")[0]) / 2000.0
                for k, z in enumerate((-hw * 0.55, hw * 0.55)):
                    b2.lathe(STAGE, f"/World/Car/Tires/{c}_new/band_{k}", [(tr + 0.0005, z - 0.010), (tr + 0.004, z - 0.010), (tr + 0.004, z + 0.010), (tr + 0.0005, z + 0.010)], band, n=96)
                UsdGeom.Imageable(x).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
            car.GetPrim().SetCustomDataByKey("v14:%s" % key, json.dumps({"T_car": np.array(info["T_car"]).tolist(), "label": info["label"],
                                                                          "wheelbase": info["wheelbase"]}))
    vs.SetVariantSelection("avante_cn7")
    # 스터드 안내 관절 (차축 방향 직선): 너트가 다 풀리면 켬. 허브와 휠의 원점·방향이 같으므로 관절 틀은 0
    for c in ("FL", "FR", "RL", "RR"):
        j = UsdPhysics.PrismaticJoint.Define(STAGE, f"/World/CarJoints/stud_guide_{c}")
        j.CreateBody0Rel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Hub_{c}")])
        j.CreateBody1Rel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Wheel_{c}")])
        j.CreateAxisAttr("Z")
        for a in (j.CreateLocalPos0Attr, j.CreateLocalPos1Attr):
            a(Gf.Vec3f(0, 0, 0))
        for a in (j.CreateLocalRot0Attr, j.CreateLocalRot1Attr):
            a(Gf.Quatf(1, 0, 0, 0))
        j.CreateLowerLimitAttr(-0.001)
        j.CreateUpperLimitAttr(0.060)
        j.CreateJointEnabledAttr(False)
        j.GetPrim().AddAppliedSchema("PhysxJointAPI")
        j.GetPrim().CreateAttribute("physxJoint:jointFriction", Sdf.ValueTypeNames.Float).Set(0.05)
    # 파지 관절 (그리퍼 몸체 - 휠): 꺼 둔 채로 두고, 잡는 순간의 상대 자세로 틀을 맞춰 켬 (cell_v14.py)
    for side in L.ACTIVE_SIDES:
        for c in L.corners(side):
            jb = UsdPhysics.FixedJoint.Define(STAGE, f"/World/Grasp/bal_{c}")             # 밸런서 축 - 휠: 끼워진 순간의 자세로 켬
            jb.CreateBody0Rel().SetTargets([Sdf.Path(f"/World/Side{side}/Balancer/carrier")])
            jb.CreateBody1Rel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Wheel_{c}")])
            for a in (jb.CreateLocalPos0Attr, jb.CreateLocalPos1Attr):
                a(Gf.Vec3f(0, 0, 0))
            for a in (jb.CreateLocalRot0Attr, jb.CreateLocalRot1Attr):
                a(Gf.Quatf(1, 0, 0, 0))
            jb.CreateJointEnabledAttr(False)
            j = UsdPhysics.FixedJoint.Define(STAGE, f"/World/Grasp/grip_{c}")
            j.CreateBody0Rel().SetTargets([Sdf.Path(f"/World/Side{side}/RobotW/WheelGripper/base")])
            j.CreateBody1Rel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Wheel_{c}")])
            for a in (j.CreateLocalPos0Attr, j.CreateLocalPos1Attr):
                a(Gf.Vec3f(0, 0, 0))
            for a in (j.CreateLocalRot0Attr, j.CreateLocalRot1Attr):
                a(Gf.Quatf(1, 0, 0, 0))
            j.CreateJointEnabledAttr(False)
    return infos


# ----------------------------------------------------------------------------- 로봇
def mount_on_rail(R, T_root_world, travel, carriage_mass, max_force):
    A = R + "/rail_anchor"
    anchor = UsdGeom.Xform.Define(STAGE, A).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(anchor)
    ma = UsdPhysics.MassAPI.Apply(anchor)
    ma.CreateMassAttr(10.0)
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(1.0, 1.0, 1.0))
    rj = STAGE.OverridePrim(R + "/root_joint")
    rj.CreateRelationship("physics:body1").SetTargets([Sdf.Path(A)])
    rj.CreateAttribute("physics:localPos0", Sdf.ValueTypeNames.Point3f).Set(Gf.Vec3f(*[float(v) for v in T_root_world[:3, 3]]))
    rj.CreateAttribute("physics:localRot0", Sdf.ValueTypeNames.Quatf).Set(quatf(ck.R_to_quat(T_root_world[:3, :3])))
    wl = STAGE.OverridePrim(R + "/world")
    mw = UsdPhysics.MassAPI.Apply(wl)
    mw.CreateMassAttr(carriage_mass)
    mw.CreateDiagonalInertiaAttr(Gf.Vec3f(8.0, 10.0, 16.0))
    pj = UsdPhysics.PrismaticJoint.Define(STAGE, R + "/track_joint")
    pj.CreateBody0Rel().SetTargets([Sdf.Path(A)])
    pj.CreateBody1Rel().SetTargets([Sdf.Path(R + "/world")])
    pj.CreateAxisAttr("Y")
    for a in (pj.CreateLocalPos0Attr, pj.CreateLocalPos1Attr):
        a(Gf.Vec3f(0, 0, 0))
    for a in (pj.CreateLocalRot0Attr, pj.CreateLocalRot1Attr):
        a(Gf.Quatf(1, 0, 0, 0))
    pj.CreateLowerLimitAttr(float(travel[0]))
    pj.CreateUpperLimitAttr(float(travel[1]))
    d = UsdPhysics.DriveAPI.Apply(pj.GetPrim(), "linear")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(2.0e5)
    d.CreateDampingAttr(3.0e4)
    d.CreateMaxForceAttr(max_force)
    d.CreateTargetPositionAttr(0.0)


def init_joints(R, joints, q_deg):
    for jp, q in zip(joints, q_deg):
        p = STAGE.OverridePrim(R + "/" + jp)
        p.AddAppliedSchema("PhysicsJointStateAPI:angular")
        p.CreateAttribute("state:angular:physics:position", Sdf.ValueTypeNames.Float).Set(float(q))
        p.CreateAttribute("state:angular:physics:velocity", Sdf.ValueTypeNames.Float).Set(0.0)
        p.CreateAttribute("drive:angular:physics:targetPosition", Sdf.ValueTypeNames.Float).Set(float(q))


def pose_links(S, R, joints, q_deg):
    """멈춘 화면에서도 대기 자세로 보이게 링크 프림의 변환을 관절 각도대로 돌려 둠 (관절 상태만 쓰면 Play 전에는 0도 자세 = 꼿꼿이 선 모습).
    밑동 관절부터 차례로: 관절 축(월드) 둘레로 그 아래에 달린 모든 강체를 돌림"""
    edges = []
    for p in Usd.PrimRange(STAGE.GetPrimAtPath(S)):
        if p.IsA(UsdPhysics.Joint):
            j = UsdPhysics.Joint(p)
            a, c = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
            if a and c:
                edges.append((p.GetPath(), a[0], c[0]))
    for jp, q in zip(joints, q_deg):
        jpath = Sdf.Path(R + "/" + jp)
        j = UsdPhysics.RevoluteJoint(STAGE.GetPrimAtPath(jpath))
        b0, b1 = j.GetBody0Rel().GetTargets()[0], j.GetBody1Rel().GetTargets()[0]
        xc = UsdGeom.XformCache()
        W0 = np.array(xc.GetLocalToWorldTransform(STAGE.GetPrimAtPath(b0)), float).T
        W0[:3, :3] /= np.linalg.norm(W0[:3, :3], axis=0)
        L0 = np.eye(4)
        qr = j.GetLocalRot0Attr().Get()
        L0[:3, :3] = np.array(Gf.Matrix3d(Gf.Quatd(qr.GetReal(), *qr.GetImaginary())), float).T
        L0[:3, 3] = np.array(j.GetLocalPos0Attr().Get(), float)
        Tj = W0 @ L0
        Rq = np.eye(4)
        Rq[:3, :3] = ck.rot_axis({"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}[j.GetAxisAttr().Get()], math.radians(float(q)))
        Rw = Tj @ Rq @ np.linalg.inv(Tj)
        seen, todo = {b1}, [b1]
        while todo:
            cur = todo.pop()
            for ep, a, c in edges:
                if ep == jpath:
                    continue
                for u, v in ((a, c), (c, a)):
                    if u == cur and v not in seen and v != b0:
                        seen.add(v)
                        todo.append(v)
        for body in sorted(seen, key=lambda s: len(str(s))):
            if any(body.HasPrefix(o) and body != o for o in seen):
                continue                                                   # 다른 강체 프림 안에 든 것은 같이 따라감
            prim = STAGE.GetPrimAtPath(body)
            Wb = np.array(xc.GetLocalToWorldTransform(prim), float).T
            Wp = np.array(xc.GetLocalToWorldTransform(prim.GetParent()), float).T
            UsdGeom.Xformable(STAGE.OverridePrim(body)).MakeMatrixXform().Set(M4(np.linalg.inv(Wp) @ Rw @ Wb))


def mirror_q(q, side):
    """계획은 움직이는 쪽(왼쪽) 것 -> 더미 쪽은 좌우를 뒤집은 자세 (1·4·6축 부호 반대)"""
    q = np.array(q, float)
    return q if side in L.ACTIVE_SIDES else q * np.array([-1, 1, 1, -1, 1, -1.0])


def build_conveyor(path, y, direction, dark, steel, yel):
    """v14 롤러 컨베이어. x: 펜스 안 끝(로봇이 놓고 집는 자리) ~ 작업자 쪽 끝 L.CV_X_OUT. direction: -1 = 바깥으로(반출), +1 = 안으로(반입) -> 바닥 화살표
    (11/30 수정) 노란 받침판을 없애고 끝까지 롤러로 함. 폭을 휠보다 좁게(L.CV_W) 해서 그리퍼 턱이 롤러 바깥으로 내려가게 함.
    로봇이 놓고 집는 구간(L.CV_X ± 0.45 m)의 롤러만 정적 충돌체 (휠이 그 위에 놓임). 안쪽 끝은 끝막이 대신 광전 센서로 멈춘다고 봄
    (끝막이를 두면 휠이 끝 너머로 0.1 m 나와 있어 타이어에 박히고, 그리퍼 조가 지나가는 자리와도 겹침)"""
    xi, xo, top, w = L.CV_END, L.CV_X_OUT, L.CV_TOP, L.CV_W                  # (11/30) 로봇 쪽 끝을 25 cm 당김 (-0.05 -> -0.30)
    ln, xc = xi - xo, (xi + xo) / 2
    r_roll, roll_len = 0.028, w - 0.02                                         # 롤러 반지름, 길이 (0.28 m -> |y| <= 0.14)
    for k, dy in enumerate((-w / 2, w / 2)):                                    # 옆 프레임: 롤러 축 높이 아래 (윗면 = 롤러 윗면 - 40 mm)
        b2.box(STAGE, f"{path}/rail_{k}", (ln, 0.03, 0.06), (xc, y + dy, top - 0.07), steel)
    n = int(ln / 0.10)
    for k in range(n):                                                         # 롤러 (축 = y), 간격 약 0.10 m
        xr = xo + 0.05 + k * (ln - 0.10) / max(1, n - 1)
        cy = b2.cyl(STAGE, f"{path}/roller_{k:02d}", r_roll, roll_len, (xr, y, top - r_roll), steel, axis="Y")
        if abs(xr - L.CV_X) <= 0.45:                                           # 휠이 놓이는 구간은 충돌체
            collide(cy.GetPrim())
    for k, xx in enumerate((xo + 0.10, xc, xi - 0.10)):                        # 다리
        for j, dy in enumerate((-w / 2, w / 2)):
            b2.box(STAGE, f"{path}/leg_{k}_{j}", (0.05, 0.05, top - 0.10), (xx, y + dy, (top - 0.10) / 2), dark)
    if direction < 0:                                                          # 반출: 작업자 쪽 끝에 끝막이
        b2.box(STAGE, f"{path}/end_stop", (0.04, w, 0.08), (xo - 0.02, y, top + 0.02), dark)
    else:                                                                      # 반입: 안쪽 끝 광전 센서(외형) - 롤러 아래 옆에 작게
        b2.box(STAGE, f"{path}/photo_eye", (0.04, 0.04, 0.06), (xi - 0.03, y + w / 2 + 0.03, top - 0.12), dark)
    for k in range(3):                                                         # 바닥 화살표 (흐르는 방향)
        ax_ = xo + (0.25 + 0.25 * k) * ln
        b2.box(STAGE, f"{path}/arrow_{k}", (0.20, 0.06, 0.003), (ax_, y, 0.004), yel, rot_z=0.0)
        b2.box(STAGE, f"{path}/arrow_{k}_h0", (0.12, 0.05, 0.003), (ax_ + direction * 0.08, y + 0.04, 0.004), yel, rot_z=direction * 45.0)
        b2.box(STAGE, f"{path}/arrow_{k}_h1", (0.12, 0.05, 0.003), (ax_ + direction * 0.08, y - 0.04, 0.004), yel, rot_z=-direction * 45.0)


def build_side(side, meta):
    T_side, back = L.side_frame(side)
    S = "/World/Side" + side
    sx = UsdGeom.Xform.Define(STAGE, S)
    if side == "R":
        sx.AddTranslateOp().Set(Gf.Vec3d(2 * L.CX, 0, 0))
        sx.AddRotateZOp().Set(180.0)
    alu = mat("unit_alu", (0.78, 0.79, 0.80), 0.9, 0.35)
    dark = mat("unit_dark", (0.10, 0.10, 0.11), 0.5, 0.5)
    blue = mat("unit_blue", (0.16, 0.22, 0.62), 0.3, 0.45)
    yel = mat("unit_yellow", (0.92, 0.72, 0.05), 0.3, 0.5)
    steel = mat("unit_steel", (0.62, 0.63, 0.65), 1.0, 0.3)
    red = mat("machine_red", (0.72, 0.07, 0.06), 0.3, 0.45)
    park_r, park_n = back * L.PARK_R, back * L.PARK_N
    rail_lo, rail_hi = sorted([back * 6.6, -back * 1.95])
    # ---------- 레일 바닥 (정적 외형)
    for nm, x, w in (("RailW", L.ROBOT_X, 0.58), ("RailN", L.RAIL_X, 0.30)):
        b2.box(STAGE, f"{S}/{nm}/bed", (w, rail_hi - rail_lo, 0.08), (x, (rail_lo + rail_hi) / 2, 0.04), alu)
        for i, dx in enumerate((-w / 2 + 0.05, w / 2 - 0.05)):
            b2.box(STAGE, f"{S}/{nm}/guide_{i}", (0.035, rail_hi - rail_lo, 0.025), (x + dx, (rail_lo + rail_hi) / 2, 0.0925), steel)
        for i, y in enumerate((rail_lo, rail_hi)):
            b2.box(STAGE, f"{S}/{nm}/stop_{i}", (w + 0.02, 0.05, 0.14), (x, y, 0.07), yel)
    # ---------- 휠 로봇 RS080N (v7 에셋 그대로) + 주행축 + 그리퍼
    RW = S + "/RobotW"
    rob = UsdGeom.Xform.Define(STAGE, RW)
    rob.GetPrim().GetReferences().AddReference(V7R + "/rs080n_pzv160_flat.usda", "/World/RS080N")
    rob.GetPrim().AddAppliedSchema("PhysxArticulationAPI")
    rob.GetPrim().CreateAttribute("physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(64)
    rob.GetPrim().CreateAttribute("physxArticulation:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(4)
    rob.GetPrim().CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(False)
    rob.GetPrim().CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(L.ROBOT_X, park_r, L.ROBOT_Z))
    rob.GetPrim().CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatd).Set(Gf.Quatd(1, 0, 0, 0))
    STAGE.OverridePrim(RW + "/Gripper").SetActive(False)
    T_root = np.eye(4)
    T_root[:3, 3] = [L.ROBOT_X, park_r, L.ROBOT_Z]
    mount_on_rail(RW, T_side @ T_root, sorted([rail_lo - park_r + 0.1, rail_hi - park_r - 0.1]), PHYS["carriage_w"], PHYS["rail_max_force_w"])
    for jp, mf in zip(ck.ARM_JOINTS, PHYS["rs080n_max_torque"]):
        STAGE.OverridePrim(RW + "/" + jp).CreateAttribute("drive:angular:physics:maxForce", Sdf.ValueTypeNames.Float).Set(mf)
    init_joints(RW, ck.ARM_JOINTS, mirror_q(meta["q_home"], side))       # 대기 자세: 그리퍼를 아래로 (보관대 위)
    b2.box(STAGE, RW + "/world/carriage", (0.62, 0.66, 0.06), (0, 0, -0.03), dark)
    b2.box(STAGE, RW + "/world/drive", (0.16, 0.20, 0.16), (-0.20, 0.42 * -back, 0.03), yel)
    G = RW + "/WheelGripper"
    grip = UsdGeom.Xform.Define(STAGE, G)
    grip.GetPrim().GetReferences().AddReference("./wheel_gripper_4jaw_v14.usda")
    grip.GetPrim().SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=["PhysicsArticulationRootAPI"]))
    grip.AddTransformOp().Set(P.GRIPPER_XF)
    fj = UsdPhysics.FixedJoint.Define(STAGE, G + "/flange_mount_joint")
    fj.CreateBody0Rel().SetTargets([Sdf.Path(RW + "/link6")])
    fj.CreateBody1Rel().SetTargets([Sdf.Path(G + "/base")])
    fj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot0Attr(Gf.Quatf(0, 1, 0, 0))
    fj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    # 그리퍼 손바닥 중앙의 D455 (휠·허브를 정면으로 봄: 나중에 카메라로 파지 위치 보정할 때 씀). 그리퍼 몸체에 붙은 외형 + 카메라
    gcam = UsdGeom.Xform.Define(STAGE, G + "/base/D455")
    gcam.GetPrim().GetReferences().AddReference(V8R + "/rsd455_flat.usdc", "/Root/RSD455")
    gx = UsdGeom.Xformable(gcam)
    gx.ClearXformOpOrder()
    gx.AddTranslateOp(opSuffix="mount").Set(Gf.Vec3d(0.0, 0.0, -0.094))
    gx.AddRotateYOp(opSuffix="mount").Set(-90.0)
    for p in Usd.PrimRange(STAGE.GetPrimAtPath(G + "/base/D455")):
        kill = [s for s in p.GetAppliedSchemas() if s.startswith("Physics") or s.startswith("Physx")]
        if kill:
            STAGE.OverridePrim(p.GetPath()).SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=kill))
    STAGE.OverridePrim(G + "/base/D455/Imu_Sensor").SetActive(False)
    for pth in [RW + "/" + n for n in ("link1", "link2", "link3", "link4", "link5", "link6")] + [G + "/base"] + [f"{G}/jaw_{i}" for i in range(4)]:
        contact_report(STAGE.OverridePrim(pth))
    # ---------- 너트 로봇 RS013N + 주행축 + v14 5축 너트 헤드 + D455
    RN = S + "/RobotN"
    nrob = UsdGeom.Xform.Define(STAGE, RN)
    nrob.GetPrim().GetReferences().AddReference(V8R + "/rs013n_flat.usdc", "/khi_rs013n")
    nrob.GetPrim().AddAppliedSchema("PhysxArticulationAPI")
    nrob.GetPrim().CreateAttribute("physxArticulation:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(32)
    nrob.GetPrim().CreateAttribute("physxArticulation:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(4)
    nrob.GetPrim().CreateAttribute("physxArticulation:enabledSelfCollisions", Sdf.ValueTypeNames.Bool).Set(False)
    nrob.GetPrim().CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(L.RAIL_X, park_n, L.NUT_Z))
    for n in ("onrobot_rg2_base_link", "left_outer_knuckle", "left_inner_finger", "gripper_center", "left_inner_knuckle",
              "right_inner_knuckle", "right_outer_knuckle", "right_inner_finger", "link6/rs013n2rg2"):
        STAGE.OverridePrim(f"{RN}/{n}").SetActive(False)
    T_root = np.eye(4)
    T_root[:3, 3] = [L.RAIL_X, park_n, L.NUT_Z]
    mount_on_rail(RN, T_side @ T_root, sorted([rail_lo - park_n + 0.1, rail_hi - park_n - 0.1]), PHYS["carriage_n"], PHYS["rail_max_force_n"])
    njoints = ["base_link/joint1", "link1/joint2", "link2/joint3", "link3/joint4", "link4/joint5", "link5/joint6"]
    for jp, mf in zip(njoints, PHYS["rs013n_max_torque"]):
        STAGE.OverridePrim(RN + "/" + jp).CreateAttribute("drive:angular:physics:maxForce", Sdf.ValueTypeNames.Float).Set(mf)
    init_joints(RN, njoints, mirror_q(meta["n_home"], side))             # 대기 자세: 소켓이 차 쪽을 보는 작업 준비 자세
    C = RN + "/world"
    b2.box(STAGE, C + "/carriage", (0.46, 0.54, 0.04), (0, 0, -0.075), dark)      # v14: 너트판이 없어져 로봇 받침만
    # (12/02) 너트 보관판 (모양만, 충돌체 없음. 공정에는 아직 안 씀): 캐리지 옆 받침대 위의 원판 + 스터드 5개 (PCD 114.3, 너트를 조여 보관)
    NP = L.NUT_PLATE
    px, py, ptop = NP["x"], NP["y"], NP["top_z"]
    zc = -0.055                                                          # 캐리지 윗면
    b2.box(STAGE, C + "/NutPlate/arm2", (0.05, py - 0.22 + 0.025, 0.03), (0.20, 0.5 * (py + 0.22 - 0.025), zc - 0.035), dark)   # 캐리지 모서리에서 내민 ㄱ자 팔
    b2.box(STAGE, C + "/NutPlate/arm", (px + 0.03 - 0.175, 0.05, 0.03), (0.5 * (px + 0.03 + 0.175), py, zc - 0.035), dark)
    b2.cyl(STAGE, C + "/NutPlate/post", 0.025, ptop - NP["t"] - (zc - 0.05), (px, py, 0.5 * (ptop - NP["t"] + zc - 0.05)), steel)
    b2.cyl(STAGE, C + "/NutPlate/disk", NP["r"], NP["t"], (px, py, ptop - 0.5 * NP["t"]), alu)
    # (12/02 수정) 홈 대신 허브처럼 스터드 5개: 너트를 조여 두므로 캐리지가 움직여도 흔들리지 않음. 스터드 각도 = 헤드 스포크 각도 (헤드가 J6 로 맞춰 내려옴)
    b2.cyl(STAGE, C + "/NutPlate/boss", NP["boss_r"], NP["boss_h"], (px, py, ptop + 0.5 * NP["boss_h"]), steel)   # 가운데 허브 보스 (모양)
    sr, sl = NP["stud_r"], NP["stud_len"]
    for ri, (pcd_r, a_off) in enumerate(NP["rings"]):                    # (12/02 밤) 볼트 원 2개: 바깥(130) + 안쪽(100, 36도 돌림) = 너트 10개
        rg, rp = ("", "B")[ri], 0.5 * pcd_r
        for k, ang in enumerate(L.HEAD_ANG):
            sx, sy = px + rp * math.cos(math.radians(ang + a_off)), py + rp * math.sin(math.radians(ang + a_off))
            b2.cyl(STAGE, f"{C}/NutPlate/stud{rg}_{k}", sr, sl - 0.002, (sx, sy, ptop + 0.5 * (sl - 0.002)), steel)        # M12x1.5 스터드 (노출 27 mm)
            b2.cyl(STAGE, f"{C}/NutPlate/stud{rg}_{k}_tip", sr - 0.0015, 0.002, (sx, sy, ptop + sl - 0.001), steel)       # 끝 모따기
            for i in range(6):                                                                                       # 나사산 표시 (어두운 띠)
                b2.cyl(STAGE, f"{C}/NutPlate/stud{rg}_{k}_th{i}", sr + 0.0003, 0.0008, (sx, sy, ptop + 0.006 + 0.003 * i), dark)
            b2.cyl(STAGE, f"{C}/NutPlate/stud{rg}_{k}_head", 0.009, 0.004, (sx, sy, ptop - NP["t"] - 0.002), dark)       # 판 아래 스터드 머리 (압입)
    b2.box(STAGE, C + "/pedestal", (0.36, 0.34, L.NUT_Z - 0.145), (-0.05, 0.0, -(L.NUT_Z - 0.145) / 2), dark)
    # ---------- v14: 5축 너트 헤드 (PCD 100~130 가변). 너트판 없음: 자석 소켓 5개가 푼 너트를 문 채로 기다림
    #   Tool(레일 판, link6 에 고정) - CamRing(캠 링, 회전) / Core_k(임팩트 코어, 반지름 방향 직선 이동) - Spindle_k(토크 스틱 + 소켓, 회전)
    #   공구 틀 = link6 틀: 축 +Z, 스포크 k 각도 = L.HEAD_ANG[k] (스포크 0 = +Y). 치수·질량은 L.HEAD (가정값)
    H = L.HEAD
    Z0, Q0 = Gf.Vec3d(0, 0, 2.043), Gf.Quatd(0.7071067811865476, Gf.Vec3d(0, 0, -0.7071067811865476))   # 관절 0 자세의 link6 틀 (관절이 실제 위치로 당김)

    def head_body(path, mass, com, inertia, Tloc=None):
        x = UsdGeom.Xform.Define(STAGE, path)
        x.AddTranslateOp().Set(Z0)
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Q0)
        if Tloc is not None:
            x.AddTransformOp().Set(M4(Tloc))
        UsdPhysics.RigidBodyAPI.Apply(x.GetPrim())
        m = UsdPhysics.MassAPI.Apply(x.GetPrim())
        m.CreateMassAttr(mass)
        m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
        return x

    def quat_z(deg):
        return Gf.Quatf(math.cos(math.radians(deg) / 2), 0, 0, math.sin(math.radians(deg) / 2))

    Tl = RN + "/Tool"
    head_body(Tl, H["base_mass"], (0.02, 0, 0.04), (0.012, 0.012, 0.018))
    tj = UsdPhysics.FixedJoint.Define(STAGE, Tl + "/flange_joint")
    tj.CreateBody0Rel().SetTargets([Sdf.Path(RN + "/link6")])
    tj.CreateBody1Rel().SetTargets([Sdf.Path(Tl)])
    for a in (tj.CreateLocalPos0Attr, tj.CreateLocalPos1Attr):
        a(Gf.Vec3f(0, 0, 0))
    for a in (tj.CreateLocalRot0Attr, tj.CreateLocalRot1Attr):
        a(Gf.Quatf(1, 0, 0, 0))
    b2.box(STAGE, Tl + "/bracket", (0.09, 0.09, 0.03), (0, 0, 0.015), blue)
    collide(b2.cyl(STAGE, Tl + "/rail_plate", H["plate_r"], H["plate_t"], (0, 0, 0.030 + H["plate_t"] / 2), alu).GetPrim())
    for k, ang in enumerate(L.HEAD_ANG):                                  # 레일 5개 (보이는 모양)
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        b2.box(STAGE, f"{Tl}/rail_{k}", (0.075, 0.022, 0.006), (0.066 * ca, 0.066 * sa, 0.045), dark, rot_z=ang)
    cxy = L.head_cam_xy()
    cu = (cxy[0] / H["cam_r"], cxy[1] / H["cam_r"])
    rm = 0.5 * (H["plate_r"] - 0.02 + H["cam_r"])
    b2.box(STAGE, Tl + "/cam_arm", (H["cam_r"] - H["plate_r"] + 0.05, 0.035, 0.008), (rm * cu[0], rm * cu[1], 0.034), blue, rot_z=H["cam_ang"])
    b2.box(STAGE, Tl + "/cam_bracket", (0.03, 0.14, H["cam_z"] - 0.045), (cxy[0], cxy[1], 0.5 * (H["cam_z"] - 0.007 + 0.038)), blue, rot_z=H["cam_ang"])
    cam = UsdGeom.Xform.Define(STAGE, Tl + "/D455")
    cam.GetPrim().GetReferences().AddReference(V8R + "/rsd455_flat.usdc", "/Root/RSD455")
    cx = UsdGeom.Xformable(cam)
    cx.ClearXformOpOrder()
    cx.AddTranslateOp(opSuffix="mount").Set(Gf.Vec3d(cxy[0], cxy[1], H["cam_z"]))
    cx.AddRotateZOp(opSuffix="spoke").Set(H["cam_ang"])                  # v12 의 +X 쪽 장착을 헤드 축 둘레로 돌린 것 (스포크 사이)
    cx.AddRotateYOp(opSuffix="mount").Set(90.0)
    for p in Usd.PrimRange(STAGE.GetPrimAtPath(Tl + "/D455")):
        kill = [s for s in p.GetAppliedSchemas() if s.startswith("Physics") or s.startswith("Physx")]
        if kill:
            STAGE.OverridePrim(p.GetPath()).SetMetadata("apiSchemas", Sdf.TokenListOp.Create(deletedItems=kill))
    STAGE.OverridePrim(Tl + "/D455/Imu_Sensor").SetActive(False)
    # 캠 링: 돌면 나선 홈이 코어 5개를 같이 밀어 줌. 시뮬에서는 모양만 돌고(충돌체 없음), 코어 5개는 같은 목표값을 받는 직선 구동
    Cr = RN + "/CamRing"
    head_body(Cr, H["cam_mass"], (0, 0, 0.052), (0.002, 0.002, 0.004))
    b2.cyl(STAGE, Cr + "/ring", H["plate_r"] - 0.008, H["cam_t"], (0, 0, 0.048 + H["cam_t"] / 2), steel)
    for k, ang in enumerate(L.HEAD_ANG):                                  # 나선 홈 표시 (노란 띠 5개: 링이 도는 것이 보이게)
        a2 = math.radians(ang - 22.0)
        b2.box(STAGE, f"{Cr}/slot_{k}", (0.050, 0.008, 0.002), (0.062 * math.cos(a2), 0.062 * math.sin(a2), 0.048 + H["cam_t"]), yel, rot_z=ang - 62.0)
    cj = UsdPhysics.RevoluteJoint.Define(STAGE, Cr + "/cam_joint")
    cj.CreateBody0Rel().SetTargets([Sdf.Path(Tl)])
    cj.CreateBody1Rel().SetTargets([Sdf.Path(Cr)])
    cj.CreateAxisAttr("Z")
    for a in (cj.CreateLocalPos0Attr, cj.CreateLocalPos1Attr):
        a(Gf.Vec3f(0, 0, 0))
    for a in (cj.CreateLocalRot0Attr, cj.CreateLocalRot1Attr):
        a(Gf.Quatf(1, 0, 0, 0))
    cd = UsdPhysics.DriveAPI.Apply(cj.GetPrim(), "angular")
    cd.CreateTypeAttr("force")
    cd.CreateStiffnessAttr(20.0)                                         # [N·m/deg]
    cd.CreateDampingAttr(1.0)
    cd.CreateMaxForceAttr(30.0)
    cd.CreateTargetPositionAttr(0.0)
    head_paths = [Tl]
    for k, ang in enumerate(L.HEAD_ANG):
        Tk = np.eye(4)
        Tk[:3, :3] = ck.rot_axis([0, 0, 1], math.radians(ang))           # 코어 틀: +X = 반지름 방향, 원점 = 헤드 축에서 관절 위치만큼 나간 곳
        Tk[:3, 3] = Tk[:3, :3] @ np.array([L.HEAD_R0, 0, 0])
        Co = f"{RN}/Core_{k}"
        head_body(Co, H["core_mass"], (0, 0, H["core_z"] + 0.5 * H["core_len"]), (0.0010, 0.0010, 0.0003), Tk)
        b2.box(STAGE, Co + "/slider", (0.040, 0.040, H["core_z"] - 0.056), (0, 0, 0.5 * (H["core_z"] + 0.056)), dark)
        collide(b2.cyl(STAGE, Co + "/core", 0.5 * H["core_d"], H["core_len"], (0, 0, H["core_z"] + 0.5 * H["core_len"]), yel).GetPrim())   # 임팩트 코어 (모터 + 타격부)
        b2.cyl(STAGE, Co + "/nose", 0.016, 0.02, (0, 0, H["core_z"] + H["core_len"] + 0.01), dark)
        pj = UsdPhysics.PrismaticJoint.Define(STAGE, Co + "/slide_joint_%d" % k)
        pj.CreateBody0Rel().SetTargets([Sdf.Path(Tl)])
        pj.CreateBody1Rel().SetTargets([Sdf.Path(Co)])
        pj.CreateAxisAttr("X")
        pj.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0))
        pj.CreateLocalRot0Attr(quat_z(ang))
        pj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        pj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        pj.CreateLowerLimitAttr(0.5 * H["pcd_min"] - 0.001)
        pj.CreateUpperLimitAttr(0.5 * H["pcd_max"] + 0.001)
        pd = UsdPhysics.DriveAPI.Apply(pj.GetPrim(), "linear")
        pd.CreateTypeAttr("force")
        pd.CreateStiffnessAttr(H["slide_k"])
        pd.CreateDampingAttr(H["slide_d"])
        pd.CreateMaxForceAttr(H["slide_f"])
        pd.CreateTargetPositionAttr(L.HEAD_R0)
        pj.GetPrim().AddAppliedSchema("PhysicsJointStateAPI:linear")
        pj.GetPrim().CreateAttribute("state:linear:physics:position", Sdf.ValueTypeNames.Float).Set(L.HEAD_R0)
        pj.GetPrim().CreateAttribute("state:linear:physics:velocity", Sdf.ValueTypeNames.Float).Set(0.0)
        # 스핀들: 코어에 대한 회전 관절 (속도 구동). 플로팅 슬리브 + 토크 스틱(연장대) + 자석 소켓
        Sp = f"{RN}/Spindle_{k}"
        head_body(Sp, H["spindle_mass"], (0, 0, L.TOOL_LEN - 0.08), (2e-4, 2e-4, 5e-5), Tk)
        z_n = H["core_z"] + H["core_len"] + 0.02
        z_s = L.TOOL_LEN - H["socket_len"]
        b2.cyl(STAGE, Sp + "/float", 0.012, 0.04, (0, 0, z_n + 0.02), steel)                     # 플로팅 슬리브 (너트 높이 차이 흡수: 모양만)
        b2.cyl(STAGE, Sp + "/torque_stick", H["stick_r"], z_s - z_n - 0.04, (0, 0, 0.5 * (z_n + 0.04 + z_s)), blue)   # 토크 스틱: 117 N·m 제한 겸 연장대
        sock = b2.cyl(STAGE, Sp + "/socket", H["socket_r"], H["socket_len"], (0, 0, L.TOOL_LEN - 0.5 * H["socket_len"]), None)   # 21 mm 육각 얇은 벽 소켓: 너트 포켓(지름 34 mm)에 들어감
        UsdGeom.Imageable(sock).CreatePurposeAttr("guide")                 # (12/02) 원통은 충돌체로만 남기고, 화면에는 육각 구멍 소켓을 보임
        collide(sock.GetPrim())
        socket_mesh(Sp + "/socket_vis", H["socket_r"], H["socket_af"], H["socket_depth"], L.TOOL_LEN - H["socket_len"], L.TOOL_LEN, dark, steel)
        b2.box(STAGE, Sp + "/mark", (0.006, 0.0285, 0.03), (0, 0, L.TOOL_LEN - 0.075), yel)
        sj = UsdPhysics.RevoluteJoint.Define(STAGE, Sp + "/spindle_joint_%d" % k)
        sj.CreateBody0Rel().SetTargets([Sdf.Path(Co)])
        sj.CreateBody1Rel().SetTargets([Sdf.Path(Sp)])
        sj.CreateAxisAttr("Z")
        for a in (sj.CreateLocalPos0Attr, sj.CreateLocalPos1Attr):
            a(Gf.Vec3f(0, 0, 0))
        for a in (sj.CreateLocalRot0Attr, sj.CreateLocalRot1Attr):
            a(Gf.Quatf(1, 0, 0, 0))
        dv = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), "angular")
        dv.CreateTypeAttr("force")
        dv.CreateStiffnessAttr(0.0)
        dv.CreateDampingAttr(50.0)                                       # 속도 구동 [N·m·s/deg]
        dv.CreateMaxForceAttr(PHYS["spindle_max_torque"])
        dv.CreateTargetVelocityAttr(0.0)
        sj.GetPrim().AddAppliedSchema("PhysxJointAPI")
        sj.GetPrim().CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(PHYS["spindle_rpm"] * 6.0 * 1.05)
        # 소켓은 속이 빈 통: 스터드 끝이 안으로 들어감 -> 소켓과 허브(스터드) 충돌 제외. 휠과는 충돌 계산 (너트 구멍 통과 확인)
        UsdPhysics.FilteredPairsAPI.Apply(STAGE.GetPrimAtPath(Sp)).CreateFilteredPairsRel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Hub_{c}") for c in L.corners(side)])
        head_paths += [Co, Sp]
    for pth in [RN + "/" + n for n in ("link1", "link2", "link3", "link4", "link5", "link6")] + head_paths:
        contact_report(STAGE.OverridePrim(pth))
    # ---------- 휠 밸런서 (가로축, 작업자 구역): 축·플랜지는 키네마틱 강체 (구동기가 돌림), 몸체는 정적
    Bl = S + "/Balancer"
    bx, by, bz = L.WK_BAL[0], back * L.WK_BAL[1], L.BAL_Z         # v14: 작업자 쪽 U자 (로봇은 밸런서에 가지 않음)
    grey = mat("machine_grey", (0.80, 0.80, 0.78), 0.2, 0.5)
    collide(b2.box(STAGE, Bl + "/body", (0.62, 0.70, 1.22), (bx - 0.51, by, 0.61), grey).GetPrim())
    b2.box(STAGE, Bl + "/weight_tray", (0.62, 0.70, 0.04), (bx - 0.51, by, 1.24), dark)
    b2.box(STAGE, Bl + "/display", (0.05, 0.36, 0.26), (bx - 0.70, by, 1.48), dark, rot_y=-12.0)
    b2.box(STAGE, Bl + "/display_post", (0.05, 0.05, 0.22), (bx - 0.74, by, 1.33), dark)
    car_ = UsdGeom.Xform.Define(STAGE, Bl + "/carrier")                     # 휠이 붙는 보이지 않는 키네마틱 물체: 축 위에서 밀려 들어가고(작업자) 같이 돎
    car_.AddTransformOp().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(bx + L.BAL_HANG, by, bz)))
    UsdPhysics.RigidBodyAPI.Apply(car_.GetPrim()).CreateKinematicEnabledAttr(True)
    spn = UsdGeom.Xform.Define(STAGE, Bl + "/spindle")
    spn.AddTransformOp().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(bx, by, bz)))
    UsdPhysics.RigidBodyAPI.Apply(spn.GetPrim()).CreateKinematicEnabledAttr(True)
    b2.cyl(STAGE, Bl + "/spindle/hub", 0.085, 0.20, (-0.05, 0, 0), steel, axis="X")            # 플랜지 (휠 장착면이 닿는 곳: 휠 중심 + ET)
    b2.cyl(STAGE, Bl + "/spindle/shaft", 0.019, 0.26, (0.18, 0, 0), steel, axis="X")
    b2.cyl(STAGE, Bl + "/spindle/wing_nut", 0.045, 0.03, (0.30, 0, 0), dark, axis="X")
    b2.box(STAGE, Bl + "/spindle/mark", (0.02, 0.012, 0.172), (-0.05, 0, 0), yel)
    # ---------- 휠 탈착기 (펜스 밖, 정적 충돌체), 보관대 (펜스 안)
    chx, chy = L.WK_CH[0], back * L.WK_CH[1]                         # v14: 작업자 쪽 U자 (반출 컨베이어 끝 앞)
    Cg = S + "/TireChanger"
    collide(b2.box(STAGE, Cg + "/base", (0.76, 1.00, 0.46), (chx - 0.08, chy, 0.23), red).GetPrim())
    collide(b2.cyl(STAGE, Cg + "/turntable", 0.27, 0.035, (chx, chy, L.CH_TOP - 0.0175), steel).GetPrim())
    for k in range(4):
        a = math.radians(45 + 90 * k)
        b2.box(STAGE, f"{Cg}/clamp_{k}", (0.07, 0.05, 0.02), (chx + 0.21 * math.cos(a), chy + 0.21 * math.sin(a), L.CH_TOP - 0.045), dark, rot_z=math.degrees(a))
    px, py = chx - 0.36, chy - back * 0.46
    b2.box(STAGE, Cg + "/column", (0.14, 0.14, 1.45), (px, py, 0.46 + 0.725), red)
    b2.box(STAGE, Cg + "/swing_arm", (0.52, 0.09, 0.09), (px - 0.20, py, 1.80), red)
    b2.cyl(STAGE, Cg + "/mount_shaft", 0.022, 0.75, (px - 0.42, py, 1.42), steel)
    b2.box(STAGE, Cg + "/bead_breaker", (0.08, 0.50, 0.06), (chx - 0.30, chy + back * 0.66, 0.36), red)
    for k in range(3):
        b2.box(STAGE, f"{Cg}/pedal_{k}", (0.14, 0.07, 0.02), (chx - 0.50, chy - 0.20 + 0.14 * k, 0.07), dark)
    # ---------- v14: 컨베이어 2개 (반출 = 헌 타이어 휠, 반입 = 새 타이어 휠). 보관대 자리에 반입 컨베이어 끝이 옴
    build_conveyor(S + "/ConveyorOut", back * L.CV_OUT_D, -1.0, dark, steel, yel)
    build_conveyor(S + "/ConveyorIn", back * L.CV_IN_D, 1.0, dark, steel, yel)
    # ---------- 작업자 (외형)
    suit, skin, vest = mat("worker_suit", (0.10, 0.20, 0.45), 0.0, 0.8), mat("worker_skin", (0.85, 0.68, 0.55), 0.0, 0.7), mat("worker_vest", (0.95, 0.55, 0.05), 0.0, 0.7)
    wx, wy = L.WK_WORKER[0], back * L.WK_WORKER[1]                    # v14: U자 가운데 (컨베이어 바깥 끝, 탈착기, 공기주입기, 밸런서가 모두 한 걸음 거리)
    Wk = S + "/Worker"
    for i, dy in enumerate((-0.10, 0.10)):
        b2.cyl(STAGE, f"{Wk}/leg_{i}", 0.07, 0.85, (wx, wy + dy, 0.425), suit)
        b2.cyl(STAGE, f"{Wk}/arm_{i}", 0.045, 0.60, (wx + 0.12, wy + dy * 2.3, 1.12), suit)
    b2.box(STAGE, Wk + "/torso", (0.22, 0.42, 0.58), (wx, wy, 1.14), vest)
    b2.cyl(STAGE, Wk + "/head", 0.10, 0.22, (wx, wy, 1.61), skin)
    b2.cyl(STAGE, Wk + "/helmet", 0.115, 0.08, (wx, wy, 1.72), mat("worker_helmet", (0.95, 0.85, 0.10), 0.0, 0.5))
    # 새 타이어 더미, 헌 타이어 더미 자리 (바닥 표시)
    b2.box(STAGE, S + "/stock_mat", (0.8, 0.8, 0.004), (L.WK_STOCK[0], back * L.WK_STOCK[1], 0.002), mat("new_tire_band", (0.10, 0.45, 0.95), 0.0, 0.5))
    b2.box(STAGE, S + "/pile_mat", (0.8, 0.8, 0.004), (L.WK_PILE[0], back * L.WK_PILE[1], 0.002), dark)
    pose_links(S, RW, ck.ARM_JOINTS, mirror_q(meta["q_home"], side))
    pose_links(S, RN, njoints, mirror_q(meta["n_home"], side))
    # ---------- 공기 주입기 (외형): 컴프레서 탱크 + 게이지 스탠드. 탈착기 옆 작업자 구역 바깥쪽
    Inf = S + "/Inflator"
    ix, iy = L.WK_INF[0], back * L.WK_INF[1]                         # v14: U자 안쪽, 밸런서 옆
    tank = mat("inflator_blue", (0.08, 0.25, 0.60), 0.4, 0.4)
    b2.cyl(STAGE, Inf + "/tank", 0.17, 0.66, (ix, iy, 0.40), tank, axis="X")
    for i, dx in enumerate((-0.33, 0.33)):
        b2.cyl(STAGE, f"{Inf}/cap_{i}", 0.15, 0.05, (ix + dx, iy, 0.40), tank, axis="X")
        b2.box(STAGE, f"{Inf}/foot_{i}", (0.05, 0.30, 0.23), (ix + dx * 0.75, iy, 0.115), dark)
    b2.box(STAGE, Inf + "/motor", (0.26, 0.20, 0.18), (ix - 0.12, iy, 0.66), dark)
    b2.cyl(STAGE, Inf + "/pump", 0.07, 0.20, (ix + 0.16, iy, 0.67), steel)
    b2.box(STAGE, Inf + "/handle", (0.03, 0.34, 0.03), (ix - 0.36, iy, 0.80), steel)
    for i, dy in enumerate((-0.16, 0.16)):
        b2.box(STAGE, f"{Inf}/handle_leg_{i}", (0.03, 0.03, 0.40), (ix - 0.36, iy + dy, 0.60), steel)
    gx = ix + 0.75
    b2.box(STAGE, Inf + "/stand_foot", (0.34, 0.34, 0.03), (gx, iy, 0.015), dark)
    b2.box(STAGE, Inf + "/stand_post", (0.06, 0.06, 1.10), (gx, iy, 0.58), steel)
    b2.box(STAGE, Inf + "/gauge_box", (0.12, 0.24, 0.30), (gx, iy, 1.26), yel)
    b2.cyl(STAGE, Inf + "/gauge_dial", 0.085, 0.02, (gx + 0.065, iy, 1.30), mat("gauge_white", (0.95, 0.95, 0.93), 0.0, 0.4), axis="X")
    b2.box(STAGE, Inf + "/hose_hook", (0.10, 0.04, 0.04), (gx + 0.08, iy, 1.02), dark)
    b2.cyl(STAGE, Inf + "/hose_coil", 0.11, 0.05, (gx + 0.12, iy, 0.90), dark, axis="X")
    b2.box(STAGE, Inf + "/hose", (0.025, 0.025, 0.55), (gx - 0.10, iy, 0.33), dark, rot_y=28.0)
    if side not in L.ACTIVE_SIDES:                                     # 반대쪽: 로봇 2대와 작업 구역 장비를 똑같이 두되 물리·동작 없는 더미
        strip_physics(S)


# ----------------------------------------------------------------------------- 너트 20개 (키네마틱)
def build_nuts():
    nutm = mat("lug_nut", (0.72, 0.72, 0.74), 1.0, 0.22)
    thrm = mat("lug_thread", (0.16, 0.16, 0.18), 1.0, 0.45)
    for side in ("L", "R"):
        for c in L.corners(side):
            for k in range(5):
                pth = f"/World/Nuts/{c}_{k}"
                x = UsdGeom.Xform.Define(STAGE, pth)
                x.AddTransformOp().Set(Gf.Matrix4d(1.0))
                # 순정 호환 너트: M12x1.5, 21 mm 육각, 60도 테이퍼 시트, 길이 31.5 mm (막힌 끝)
                # (12/02) 시트 쪽(-z, 휠·스터드 쪽)에 나사 구멍을 뚫음: M12 구멍 깊이 22 mm. 몸통은 육각이라 구멍도 육각으로 파이므로 안에 둥근 나사 통(어두운 색)을 넣음
                b2.lathe(STAGE, pth + "/body", [(0.0072, 0.018), (0.0072, -0.004), (0.0088, -0.004), (0.0121, 0.003), (0.0121, 0.019), (0.0095, 0.0255), (0.006, 0.0275), (0.0, 0.0275), (0.0, 0.018)], nutm, n=6)
                b2.lathe(STAGE, pth + "/thread", [(0.0, 0.0185), (0.0, 0.018), (0.0052, 0.018), (0.0052, -0.0041), (0.0063, -0.0041), (0.0063, 0.0185)], thrm, n=24)
                cl = b2.cyl(STAGE, pth + "/collider", 0.0115, 0.030, (0, 0, 0.0115), None)
                UsdGeom.Imageable(cl).CreatePurposeAttr("guide")
                collide(cl.GetPrim())
                pr = x.GetPrim()
                UsdPhysics.RigidBodyAPI.Apply(pr).CreateKinematicEnabledAttr(True)
                UsdPhysics.MassAPI.Apply(pr).CreateMassAttr(PHYS["nut_mass"])
                side_root = "/World/Side" + side
                fp = UsdPhysics.FilteredPairsAPI.Apply(pr)
                fp.CreateFilteredPairsRel().SetTargets([Sdf.Path(f"/World/Car/Vehicle/Wheel_{c}"), Sdf.Path(f"/World/Car/Vehicle/Hub_{c}"),
                                                        Sdf.Path(side_root + "/RobotN/Tool"), Sdf.Path(side_root + "/RobotN/world")]
                                                       + [Sdf.Path(side_root + "/RobotN/%s_%d" % (n, j)) for n in ("Core", "Spindle") for j in range(5)])
                contact_report(pr)


# ----------------------------------------------------------------------------- 펜스 (컨트롤러가 움직임)
def build_fence():
    frame, wire = mat("fence_frame", (0.95, 0.78, 0.05), 0.3, 0.5), mat("fence_wire", (0.55, 0.57, 0.60), 0.9, 0.35)
    lc, beam = mat("light_curtain", (0.95, 0.55, 0.05), 0.2, 0.4), mat("curtain_beam", (0.9, 0.05, 0.05), 0.0, 0.3, 0.45)
    track = mat("fence_track", (0.30, 0.30, 0.32), 0.8, 0.4)
    F = "/World/Safety"
    x0, x1 = L.FENCE_X
    y0, y1 = L.FENCE_Y
    o_lo, o_hi = -L.OPEN_Y[1], -L.OPEN_Y[0]
    H, LAYER = 2.0, 0.05
    layout = {"panels": [], "beams": []}

    def panel(pth, w):
        UsdGeom.Xform.Define(STAGE, pth).AddTranslateOp().Set(Gf.Vec3d(0, 0, 0))
        bars = [((0, -w / 2 + 0.02, H / 2), (0.04, 0.04, H)), ((0, w / 2 - 0.02, H / 2), (0.04, 0.04, H)), ((0, 0, H - 0.02), (0.04, w, 0.04)), ((0, 0, 0.10), (0.04, w, 0.04))]
        P.b2.mesh(STAGE, pth + "/frame", *_boxes(bars), frame)
        wires = []
        nv = int((w - 0.08) / SAFE["mesh_pitch"])
        for k in range(1, nv):
            wires.append(((0, -w / 2 + 0.04 + (w - 0.08) * k / nv, H / 2 + 0.04), (0.005, 0.005, H - 0.16)))
        nh = int((H - 0.16) / SAFE["mesh_pitch"])
        for k in range(1, nh):
            wires.append(((0, 0, 0.12 + (H - 0.16) * k / nh), (0.005, w - 0.08, 0.005)))
        P.b2.mesh(STAGE, pth + "/wire", *_boxes(wires), wire)
        b2.box(STAGE, pth + "/roller", (0.04, 0.12, 0.08), (0, 0, 0.05), track)

    for si, x in enumerate((x0, x1)):
        sx = -1 if si == 0 else 1
        # 움직이는 구간: 앞(y1) ~ 개구부 앞(o_hi). 전부 뒤쪽(개구부 앞)으로 겹쳐 모임
        n = max(1, int(round((y1 - o_hi) / 1.2)))
        wseg = (y1 - o_hi) / n
        b2.box(STAGE, f"{F}/track_{si}", (LAYER * n + 0.04, y1 - o_hi, 0.012), (x + sx * LAYER * (n - 1) / 2, (y1 + o_hi) / 2, 0.006), track)
        for i in range(n):
            yc = o_hi + wseg * (i + 0.5)
            pth = f"{F}/fence_{si}/panel_{i:02d}"
            panel(pth, wseg)
            xl = x + sx * LAYER * i
            UsdGeom.Xformable(STAGE.GetPrimAtPath(pth)).GetOrderedXformOps()[0].Set(Gf.Vec3d(xl, o_hi + wseg / 2 + 0.01 * i, 0))
            layout["panels"].append({"path": pth, "x": xl, "y_open": yc, "y_stow": o_hi + wseg / 2 + 0.01 * i})
            if i == n - 1:                                               # 맨 앞 패널 앞 모서리에 라이트 커튼 송·수광기 (기둥 없이 펜스에 달림)
                b2.box(STAGE, pth + "/curtain_unit", (0.06, 0.05, 1.70), (0, wseg / 2 - 0.025, 1.05), lc)
        # 고정 구간: 개구부 뒤 ~ 벽
        m = max(1, int(round((o_lo - y0) / 1.2)))
        for i in range(m):
            w = (o_lo - y0) / m
            pth = f"{F}/fixed_{si}/panel_{i:02d}"
            panel(pth, w)
            UsdGeom.Xformable(STAGE.GetPrimAtPath(pth)).GetOrderedXformOps()[0].Set(Gf.Vec3d(x, y0 + w * (i + 0.5), 0))
        # (12/01) 터널 (ㄱ자): 개구부 앞쪽 끝(|y| OPEN_Y[0])에서 펜스를 바깥으로 BEAM_X 까지 꺾어 냄. 뒤쪽은 건물 벽이 막음.
        #        라이트 그리드(빔 4줄)는 펜스 면이 아니라 터널 바깥 입구(BEAM_X)에 둠: 빔 -> 그리퍼 조 끝 약 2.05 m (ISO 13855 S, T <= 0.75 s)
        xb = L.BEAM_X if si == 0 else 2 * L.CX - L.BEAM_X
        t_lo, t_hi = -L.TUNNEL_Y[1], -L.TUNNEL_Y[0]
        tl = abs(xb - x)
        nt = max(1, int(round(tl / 1.0)))
        for i in range(nt):
            w = tl / nt
            pth = f"{F}/tunnel_{si}/panel_{i:02d}"
            panel(pth, w)
            xf_ = UsdGeom.Xformable(STAGE.GetPrimAtPath(pth))
            xf_.GetOrderedXformOps()[0].Set(Gf.Vec3d(x + sx * w * (i + 0.5), t_hi, 0))
            xf_.AddRotateZOp().Set(90.0)
        # 라이트 그리드: 기둥 2개 (옆벽 끝, 벽 앞) + 빔 (펜스가 펴져 있을 때만 보임). 휠이 지나갈 때만 뮤팅 (로직은 미구현)
        Hn = f"{F}/handover_{si}"
        for e, yy in enumerate((t_lo + 0.03, t_hi - 0.03)):
            b2.box(STAGE, f"{Hn}/post_{e}", (0.06, 0.06, 1.9), (xb, yy, 0.95), lc)
        # (12/02) 컨베이어 옆 노란 뮤팅 센서 상자(외형)는 뺌 (사용자 요청)
        Bm = Hn + "/beams"
        UsdGeom.Xform.Define(STAGE, Bm)
        for k, zb in enumerate(SAFE["handover_beams"]):
            b2.box(STAGE, f"{Bm}/beam_{k}", (0.008, t_hi - t_lo - 0.12, 0.008), (xb, (t_lo + t_hi) / 2, zb), beam)
        UsdGeom.Imageable(STAGE.GetPrimAtPath(Bm)).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        layout["beams"].append(Bm)
    Bm = F + "/front_curtain/beams"
    UsdGeom.Xform.Define(STAGE, Bm)
    for k in range(6):
        b2.box(STAGE, f"{Bm}/beam_{k}", (x1 - x0 - 0.12, 0.008, 0.008), ((x0 + x1) / 2, y1, 0.25 + 0.3 * k), beam)
    UsdGeom.Imageable(STAGE.GetPrimAtPath(Bm)).CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    layout["beams"].append(Bm)
    return layout


# 로봇 팔 관절 게인 (USD 단위: N·m/°, N·m·s/°). 중력 켠 Gain Tuner 튜닝 결과 (2026-12-01, 프로젝트 문서 v14_중력게인_셀실행_충돌구검사).
# 씬을 다시 만들 때 사라지지 않게 여기서 USD drive 에 써 둠. cell_v14.py 는 이 값을 그대로 읽고 덮어쓰지 않음
ARM_DRIVE = {"RobotW": [(1e7, 508377.4), (1e7, 734572.5), (1e7, 535027.8), (1e7, 323167.5), (1e7, 38867.9), (1e7, 375000.0)],
             "RobotN": [(1e7, 541000.0), (1e7, 1122000.0), (1e7, 465000.0), (1e7, 428000.0), (1e7, 342000.0), (1e7, 1928.8)]}   # (12/02) v14 5축 헤드 재튜닝 (토크 포화 기준, Gain Tuner 전 관절 0%). 12/01 옛 공구: 458000/1000000/375000/500000/417000/2660.5


def set_arm_drives():
    for side in L.ACTIVE_SIDES:
        for rob, gains in ARM_DRIVE.items():
            root = STAGE.GetPrimAtPath(f"/World/Side{side}/{rob}")
            for j, (k, d) in enumerate(gains):
                hit = [p for p in Usd.PrimRange(root) if p.GetName() == "joint%d" % (j + 1) and p.HasAttribute("drive:angular:physics:damping")]
                if len(hit) != 1:
                    raise RuntimeError("drive joint%d of %s: %d found" % (j + 1, root.GetPath(), len(hit)))
                hit[0].GetAttribute("drive:angular:physics:stiffness").Set(float(k))
                hit[0].GetAttribute("drive:angular:physics:damping").Set(float(d))
    print("arm drives set (gravity-tuned)")


def _boxes(boxes):
    pts, counts, idx = [], [], []
    for (cx, cy, cz), (sx, sy, sz) in boxes:
        b = len(pts)
        for dx in (-0.5, 0.5):
            for dy in (-0.5, 0.5):
                for dz in (-0.5, 0.5):
                    pts.append((cx + dx * sx, cy + dy * sy, cz + dz * sz))
        for f in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
            idx += [b + i for i in f]
            counts.append(4)
    return pts, counts, idx


def main():
    global STAGE
    if os.path.exists(OUT):
        os.remove(OUT)
    b2.MATS.clear()
    STAGE = Usd.Stage.CreateNew(OUT)
    UsdGeom.SetStageUpAxis(STAGE, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(STAGE, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(STAGE, 1.0)
    world = UsdGeom.Xform.Define(STAGE, "/World")
    STAGE.SetDefaultPrim(world.GetPrim())
    sc = UsdPhysics.Scene.Define(STAGE, "/World/PhysicsScene")
    sc.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    sc.CreateGravityMagnitudeAttr(9.81)
    sp = sc.GetPrim()
    sp.AddAppliedSchema("PhysxSceneAPI")
    sp.CreateAttribute("physxScene:timeStepsPerSecond", Sdf.ValueTypeNames.UInt).Set(PHYS["hz"])
    sp.CreateAttribute("physxScene:enableGPUDynamics", Sdf.ValueTypeNames.Bool).Set(False)
    sp.CreateAttribute("physxScene:broadphaseType", Sdf.ValueTypeNames.Token).Set("MBP")
    sp.CreateAttribute("physxScene:solverType", Sdf.ValueTypeNames.Token).Set("TGS")
    rub = UsdShade.Material.Define(STAGE, "/World/PhysMats/rubber")          # 리프트 패드 고무: 차체가 쉽게 밀리지 않게
    pm = UsdPhysics.MaterialAPI.Apply(rub.GetPrim())
    pm.CreateStaticFrictionAttr(1.0)
    pm.CreateDynamicFrictionAttr(0.9)
    pm.CreateRestitutionAttr(0.0)
    build_env()
    build_station()
    infos = build_cars()
    metas = {}
    for side in ("L", "R"):
        d = np.load(os.path.join(HERE, "plans", "avante_cn7_2w.npz"))
        metas[side] = json.loads(str(d["%s_meta" % (side if side in L.ACTIVE_SIDES else L.ACTIVE_SIDES[0])]))
        build_side(side, metas[side])
    build_bay2()
    build_nuts()
    layout = build_fence()
    set_arm_drives()
    wp = world.GetPrim()
    wp.SetCustomDataByKey("v14:fence", json.dumps(layout))
    wp.SetCustomDataByKey("v14:phys", json.dumps(PHYS))
    wp.SetCustomDataByKey("v14:cars", json.dumps(L.CARS))
    wp.SetCustomDataByKey("v14:safety", json.dumps({
        "standards": ["ISO 10218-2:2025", "ISO 13855", "ISO 13857:2019", "산업안전보건기준에 관한 규칙 제223조"],
        "fence": {"height_m": 2.0, "mesh_pitch_m": SAFE["mesh_pitch"], "opening_m": SAFE["mesh_pitch"] - 0.005,
                  "reach_through_min_m": 0.12, "carry_to_fence_m": round(L.CARRY_X - L.FENCE_X[0], 3)},
        "handover_beams_m": list(SAFE["handover_beams"]),
        "handover_grid_x_m": [L.BEAM_X, 2 * L.CX - L.BEAM_X],
        "tunnel": "(12/01) 펜스를 컨베이어 둘레로 ㄱ자로 늘림 (펜스 -> 빔 %.2f m, 뒤쪽은 건물 벽). 빔 -> 그리퍼 조 끝 약 %.2f m: ISO 13855 S = 1600 T + 850 mm 를 T <= %.2f s 에서 충족" % (L.FENCE_X[0] - L.BEAM_X, L.FENCE_X[0] - L.BEAM_X + 0.15, (L.FENCE_X[0] - L.BEAM_X + 0.15 - 0.85) / 1.6),
        "conveyor_opening_y_m": [L.OPEN_Y[0], L.OPEN_Y[1]],
        "worker_zone": "v14: 로봇은 펜스 안 컨베이어 끝(펜스에서 0.70 m)에만 휠을 놓고 집음. 작업자 구역에는 로봇 팔이 들어오지 않음 (사람·로봇 공간 분리)",
        "interlock": ["컨베이어 통로 라이트 커튼: 휠이 지나갈 때만 뮤팅, 그 밖에 사람 감지 시 로봇 보호 정지",
                      "작업자는 펜스 밖 컨베이어 바깥 끝에서만 휠을 다룸",
                      "재시작: 펜스 밖 비상정지·리셋 스탠드의 리셋 버튼으로만"],
        "not_modelled": ["로봇 정지 시간(이격 거리 S = 1600 x T + C 계산에 필요)", "자동 펜스 인터록·끼임 방지 (ISO 14119)"],
    }, ensure_ascii=False))
    STAGE.SetStartTimeCode(0)
    STAGE.SetEndTimeCode(1200 * 60)
    STAGE.SetTimeCodesPerSecond(60)
    STAGE.GetRootLayer().Save()
    print("saved", OUT, os.path.getsize(OUT))


if __name__ == "__main__":
    main()
