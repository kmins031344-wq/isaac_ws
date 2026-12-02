# -*- coding: utf-8 -*-
"""v14 셀 씬(tire_cell_v14.usdc)에서 왼쪽 너트 로봇(5축 헤드)만 남긴 게인튜닝·충돌 구 작업용 씬을 만든다.
12/01 gaintune_nutrunner_only_grav.usd 와 같은 구성: PhysicsScene, PhysMats, Looks, Ground, 조명, SideL/RailN, SideL/RobotN.
로봇 링크 중력은 켬 (physxRigidBody:disableGravity = False). 셀 씬 파일은 바꾸지 않는다.
  pxr 가 있는 파이썬:  python make_gaintune_nut5.py  ->  gaintune_nutrunner_v14.usd
"""
import os

from pxr import Sdf, Usd

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "tire_cell_v14.usdc")
OUT = os.path.join(HERE, "gaintune_nutrunner_v14.usd")
KEEP_WORLD = {"PhysicsScene", "PhysMats", "Looks", "Ground", "DomeLight", "SunLight", "SideL"}
KEEP_SIDEL = {"RailN", "RobotN"}

st = Usd.Stage.Open(SRC)
lay = Sdf.Layer.CreateAnonymous(".usda")
lay.TransferContent(st.Flatten())
out = Usd.Stage.Open(lay)
removed = []
for c in list(out.GetPrimAtPath("/World").GetChildren()):
    if c.GetName() not in KEEP_WORLD:
        removed.append(c.GetPath().pathString)
        out.RemovePrim(c.GetPath())
for c in list(out.GetPrimAtPath("/World/SideL").GetChildren()):
    if c.GetName() not in KEEP_SIDEL:
        removed.append(c.GetPath().pathString)
        out.RemovePrim(c.GetPath())
n_on = 0
for pr in Usd.PrimRange(out.GetPrimAtPath("/World/SideL/RobotN")):
    a = pr.GetAttribute("physxRigidBody:disableGravity")
    if a and a.HasAuthoredValue():
        if a.Get():
            n_on += 1
        a.Set(False)
# (12/02) Flatten 하면 꺼 둔(inactive) RG2 그리퍼 부품이 빠지는데, 로봇 스키마 목록(isaac:physics:robotLinks/robotJoints)에는 남아 있어
#         Gain Tuner 가 없는 prim 을 읽다 멈춤 ("No robot selected/found"). 없는 대상은 목록에서 뺌
n_pruned = 0
for pr in Usd.PrimRange(out.GetPrimAtPath("/World/SideL/RobotN")):
    for rel in pr.GetRelationships():
        if rel.GetName().startswith("isaac:"):
            tg = rel.GetTargets()
            ok = [t for t in tg if out.GetPrimAtPath(t)]
            if len(ok) != len(tg):
                rel.SetTargets(ok)
                n_pruned += len(tg) - len(ok)
print("pruned missing robot-schema targets:", n_pruned)
# 12/01 v12 시험 씬처럼 레일·공구까지 목록에 넣음 (빠지면 GenerateRobotLinkTree 가 rail_anchor 에서 KeyError)
RNp = "/World/SideL/RobotN"
links = ["world", "base_link", "link1", "link2", "link3", "link4", "link5", "link6", "rail_anchor", "Tool", "CamRing"] \
    + ["Core_%d" % k for k in range(5)] + ["Spindle_%d" % k for k in range(5)]
joints = ["world/world2base", "root_joint", "base_link/joint1", "link1/joint2", "link2/joint3", "link3/joint4", "link4/joint5", "link5/joint6",
          "track_joint", "Tool/flange_joint", "CamRing/cam_joint"] + ["Core_%d/slide_joint_%d" % (k, k) for k in range(5)] \
    + ["Spindle_%d/spindle_joint_%d" % (k, k) for k in range(5)]
rn = out.GetPrimAtPath(RNp)
for lst, api in ((links, "IsaacLinkAPI"), (joints, "IsaacJointAPI")):   # 12/01 시험 씬처럼 레일·공구·헤드 부품에도 로봇 스키마 표시를 붙임
    for p in lst:
        pr = out.GetPrimAtPath(RNp + "/" + p)
        m = pr.GetMetadata("apiSchemas")
        have = list(m.GetAddedOrExplicitItems()) if m else []
        if api not in have:
            pr.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(have + [api]) if (m and m.isExplicit) else Sdf.TokenListOp.Create(prependedItems=list(m.prependedItems if m else []) + [api], appendedItems=list(m.appendedItems if m else []), deletedItems=list(m.deletedItems if m else [])))
for name, lst in (("isaac:physics:robotLinks", links), ("isaac:physics:robotJoints", joints)):
    tg = [Sdf.Path(RNp + "/" + p) for p in lst]
    miss = [str(t) for t in tg if not out.GetPrimAtPath(t)]
    assert not miss, miss
    rn.GetRelationship(name).SetTargets(tg)
print("robot schema lists:", len(links), "links,", len(joints), "joints")
lay.Export(OUT)
print("removed", len(removed), removed)
print("gravity switched on for", n_on, "bodies")
print("wrote", OUT, os.path.getsize(OUT))
