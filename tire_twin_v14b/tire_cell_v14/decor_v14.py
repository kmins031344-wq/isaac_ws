# -*- coding: utf-8 -*-
"""동네 정비소 분위기 장식 (v14b, 2026-12-03 v2).
build_v14.py 의 build_env() 끝에서 부르고, 이미 만든 씬에는 `python decor_v14.py` 로 같은 내용을 덧입힘 (물리·좌표는 안 건드림, 충돌체 없음).
  조명: 하늘빛을 어둡게, 햇빛은 앞문 쪽에서 낮게 들어오게(따뜻한 색), 천장 형광등 12개
  벽: 크림색 + 아래 1.2 m 회청색 허리판 + 짙은 띠, 포스터 3장, 뒷벽 환기 덕트
  바닥: 콘크리트 회색, 진입 유도선(노랑), 베이 번호 01(파랑)
  기둥: 아래 1.3 m 스테인리스 보호판
그림 파일: make_decor_textures.py -> textures/decor_*.png"""
import math

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

LOOKS = "/World/Looks"
COLORS = {  # 이미 있는 재질: (색, metallic, roughness)
    "floor": ((0.34, 0.35, 0.34), 0.0, 0.55),
    "wall": ((0.80, 0.76, 0.66), 0.0, 0.90),
    "wall_dado": ((0.40, 0.45, 0.50), 0.0, 0.70),
    "column": ((0.80, 0.76, 0.66), 0.0, 0.90),
}
NEW = {"decor_stripe": ((0.20, 0.25, 0.31), 0.0, 0.6), "decor_steel": ((0.72, 0.73, 0.74), 1.0, 0.28), "decor_duct": ((0.62, 0.64, 0.65), 0.9, 0.45),
       "decor_fixture": ((0.85, 0.85, 0.83), 0.0, 0.6), "decor_yellow": ((0.90, 0.72, 0.05), 0.0, 0.6)}
# (12/03) 실제 카센터처럼 어둡게. 하늘빛 220 은 차량 스캔(OpenCV) 림 오측 -> 500. 이전 밝은 값: dome 800 / sun 1000 / tube 30000 (0.95, 1, 0.98)
LIGHT = {"dome": 500.0, "dome_color": (0.82, 0.88, 1.0), "sun": 300.0, "sun_color": (1.0, 0.92, 0.78), "sun_rot": (-62.0, 0.0, 14.0),
         "tube": 20000.0, "tube_color": (0.93, 1.0, 0.90), "tube_size": (1.25, 0.16), "tube_z": 3.85}
POSTER = {"decor_poster_safety": (0.9, 1.2), "decor_poster_torque": (0.9, 1.2), "decor_poster_tire": (1.2, 0.9)}
BAY = (2.6, 1.3)


def _mat(stage, name, rgb, metal, rough):
    key = LOOKS + "/" + name
    m = UsdShade.Material.Define(stage, key)
    s = UsdShade.Shader.Define(stage, key + "/shader")
    s.CreateIdAttr("UsdPreviewSurface")
    s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    s.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
    s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
    m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), "surface")
    return m, rgb


def _paint(prim, mat):
    UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*mat[1])])
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat[0])


def _box(stage, path, size, center, mat):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(c)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*center))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    _paint(c.GetPrim(), mat)
    return c


def _picture(stage, path, tex, origin, u_dir, v_dir, size, cutout=False):
    """그림 한 장 (네모 판). origin = 보는 사람 기준 왼쪽 아래, u_dir = 가로, v_dir = 세로"""
    w, h = size
    o, u, v = Gf.Vec3f(*origin), Gf.Vec3f(*u_dir), Gf.Vec3f(*v_dir)
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([o, o + u * w, o + u * w + v * h, o + v * h])
    m.CreateFaceVertexCountsAttr([4])
    m.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    m.CreateSubdivisionSchemeAttr("none")
    m.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
    mp = LOOKS + "/pic_" + tex
    mt = UsdShade.Material.Define(stage, mp)
    sh = UsdShade.Shader.Define(stage, mp + "/shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    rd = UsdShade.Shader.Define(stage, mp + "/st")
    rd.CreateIdAttr("UsdPrimvarReader_float2")
    rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tx = UsdShade.Shader.Define(stage, mp + "/tex")
    tx.CreateIdAttr("UsdUVTexture")
    tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./textures/%s.png" % tex))
    tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result")
    tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.7)
    if cutout:                                                       # 그림의 투명한 곳은 안 그림 (바닥 글씨)
        tx.CreateOutput("a", Sdf.ValueTypeNames.Float)
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(tx.ConnectableAPI(), "a")
        sh.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.5)
    mt.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mt)
    return m


def apply(stage, room, doors_mid_x, cx):
    """room = {"x": (x0, x1), "y": (y0, y1), "h": H}, doors_mid_x = 앞벽 가운데 기둥 x, cx = 작업 베이(차) 중심 x"""
    (x0, x1), (y0, y1), H = room["x"], room["y"], room["h"]
    for name, (rgb, me, ro) in COLORS.items():                       # 이미 있는 재질의 색만 바꿈
        _mat(stage, name, rgb, me, ro)
        for pr in stage.Traverse():
            if pr.GetTypeName() == "Cube" and UsdShade.MaterialBindingAPI(pr).GetDirectBinding().GetMaterialPath() == Sdf.Path(LOOKS + "/" + name):
                UsdGeom.Gprim(pr).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
    M = {k: _mat(stage, k, *v) for k, v in NEW.items()}
    D = "/World/Room/decor"
    if stage.GetPrimAtPath(D):
        stage.RemovePrim(D)
    UsdGeom.Xform.Define(stage, D)
    # ---- 벽: 허리판 위 짙은 띠
    z, h, t = 1.23, 0.06, 0.012
    _box(stage, D + "/band_rear", (x1 - x0, t, h), ((x0 + x1) / 2, y0 + t / 2, z), M["decor_stripe"])
    _box(stage, D + "/band_left", (t, y1 - y0, h), (x0 + t / 2, (y0 + y1) / 2, z), M["decor_stripe"])
    _box(stage, D + "/band_right", (t, y1 - y0, h), (x1 - t / 2, (y0 + y1) / 2, z), M["decor_stripe"])
    # ---- 기둥: 스테인리스 보호판
    cols = ((x0 + 0.15, y0 + 0.15), (x0 + 0.15, y1 - 0.15), (x1 - 0.15, y0 + 0.15), (x1 - 0.15, y1 - 0.15), (doors_mid_x, y1 - 0.15))
    for i, (px, py) in enumerate(cols):
        _box(stage, "%s/col%d_guard" % (D, i), (0.32, 0.32, 1.3), (px, py, 0.65), M["decor_steel"])
    # ---- 뒷벽: 포스터 (작업자 쪽), 환기 덕트
    yy = y0 + 0.02
    xs = x0 + 1.2
    for nm in ("decor_poster_safety", "decor_poster_torque", "decor_poster_tire"):
        w, hh = POSTER[nm]
        _picture(stage, "%s/%s" % (D, nm), nm, (xs + w, yy, 1.75), (-1, 0, 0), (0, 0, 1), (w, hh))     # 뒷벽을 보는 사람의 오른쪽 = -x
        xs += w + 0.5
    duct = UsdGeom.Cylinder.Define(stage, D + "/duct_rear")
    duct.CreateRadiusAttr(0.19)
    duct.CreateHeightAttr(x1 - x0 - 1.0)
    duct.CreateAxisAttr("X")
    UsdGeom.Xformable(duct).AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, y0 + 0.30, 3.75))
    _paint(duct.GetPrim(), M["decor_duct"])
    k = 0
    xx = x0 + 1.5
    while xx < x1 - 1.0:                                              # 덕트 걸이
        _box(stage, "%s/duct_hanger_%d" % (D, k), (0.04, 0.34, 0.04), (xx, y0 + 0.17, 3.96), M["decor_duct"])
        xx += 3.0
        k += 1
    # ---- 바닥: 진입 유도선, 베이 번호
    for i, sx in enumerate((-1.55, 1.55)):
        _box(stage, "%s/guide_%d" % (D, i), (0.10, y1 - 2.6, 0.003), (cx + sx, (y1 + 2.6) / 2, 0.002), M["decor_yellow"])
    _picture(stage, D + "/bay01", "decor_bay01a", (cx + BAY[0] / 2, 4.3, 0.004), (-1, 0, 0), (0, -1, 0), BAY, cutout=True)   # 앞문에서 들어오며 읽는 방향
    # ---- 조명
    dome = UsdLux.DomeLight.Get(stage, "/World/DomeLight")
    if dome:
        dome.CreateIntensityAttr(LIGHT["dome"])
        dome.CreateColorAttr(Gf.Vec3f(*LIGHT["dome_color"]))
    sun = UsdLux.DistantLight.Get(stage, "/World/SunLight")
    if sun:
        sun.CreateIntensityAttr(LIGHT["sun"])
        sun.CreateColorAttr(Gf.Vec3f(*LIGHT["sun_color"]))
        sun.CreateAngleAttr(1.2)
        op = [o for o in UsdGeom.Xformable(sun).GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ]
        (op[0] if op else UsdGeom.Xformable(sun).AddRotateXYZOp()).Set(Gf.Vec3f(*LIGHT["sun_rot"]))    # 앞문(+y) 쪽에서 낮게 들어오는 빛
    nx, rows = 4, (-4.6, 0.6, 5.8)
    for r, ly in enumerate(rows):
        for c in range(nx):
            lx = x0 + (x1 - x0) * (c + 0.5) / nx
            p = "%s/tube_%d_%d" % (D, r, c)
            # 등기구 몸체는 안 그림: 위에서 내려다보는 웹 탑뷰를 가림
            lt = UsdLux.RectLight.Define(stage, p)
            lt.CreateWidthAttr(LIGHT["tube_size"][0])
            lt.CreateHeightAttr(LIGHT["tube_size"][1])
            lt.CreateIntensityAttr(LIGHT["tube"])
            lt.CreateColorAttr(Gf.Vec3f(*LIGHT["tube_color"]))
            UsdGeom.Xformable(lt).AddTranslateOp().Set(Gf.Vec3d(lx, ly, LIGHT["tube_z"]))             # 회전 없음 = 아래(-z)로 비춤


if __name__ == "__main__":
    import os
    import shutil
    import sys
    from pxr import Usd
    HERE = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, HERE)
    import v14_layout as L
    import build_v14 as B                      # ROOM 값만 씀 (import 만으로는 씬을 만들지 않음)
    p = os.path.join(HERE, "tire_cell_v14.usdc")
    if not os.path.exists(p + ".before_decor"):
        shutil.copy2(p, p + ".before_decor")
    st = Usd.Stage.Open(p)
    doors = [(L.CX - 1.8, L.CX + 1.8), (L.CX2 - 1.8, L.CX2 + 1.8)]
    apply(st, B.ROOM, (doors[0][1] + doors[1][0]) / 2, L.CX)
    st.GetRootLayer().Save()
    print("decor applied:", p)
