# -*- coding: utf-8 -*-
"""
셀 실행 기록(replay.npz, 0.1 s 간격 실제 링크 자세)에 충돌 구 파일을 대어 검사 (2026-12-01)

  python3 sphere_check_v14.py runs/<실행폴더>

  - 자기 충돌: XRDF self_collision.ignore 에 없는 링크 쌍의 구끼리 최소 거리
  - 휠 로봇 <-> 너트러너: 두 로봇 구끼리 최소 거리
  - 바닥: 구 아래쪽 높이 최소 (바닥 z = 0)
  - 휠을 들고 있는 동안(휠 중심이 그리퍼 TCP 3 cm 안)은 타이어 구(타이어 파일의 base 구 중 그리퍼 몸통 18개를 뺀 25개)를
    가상 링크 "tire" 로 붙여 팔 링크(link1~link5)와 검사. 그리퍼 몸통·조·link6 과는 붙어 있으니 제외
  - 너트러너 공구·소켓(Tool, Spindle) <-> 너트 트레이(Tray) 는 너트를 꽂고 빼는 작업 접촉이라 자기 충돌과 따로 "work_N" 으로 보고
  거리는 구 표면끼리 [m]. 음수 = 구가 겹침 (구는 실제보다 1 cm 이상 크게 잡혀 있어 겹침 = 실제 충돌은 아님)
"""
import json
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
RD = os.path.join(HERE, "robot_desc")


def load(desc):
    y = yaml.safe_load(open(os.path.join(RD, desc + ".yaml")))
    S = {}
    for e in y["collision_spheres"]:
        (link, ss), = e.items()
        S[link] = (np.array([s["center"] for s in ss], float), np.array([s["radius"] for s in ss], float))
    xr = yaml.safe_load(open(os.path.join(RD, desc + ".xrdf")))
    ign = set()
    for a, bs in xr["self_collision"]["ignore"].items():
        for b in bs:
            ign.add(frozenset((a, b)))
    return S, ign


def link_name(path):
    return path.rstrip("/").split("/")[-1]


def world_spheres(S, M, idx):
    out = {}
    for link, (c, r) in S.items():
        if link not in idx:
            continue
        T = M[idx[link]]
        out[link] = ((T[:3, :3] @ c.T).T + T[:3, 3], r)
    return out


def min_pair(A, B):
    (ca, ra), (cb, rb) = A, B
    d = np.linalg.norm(ca[:, None, :] - cb[None, :, :], axis=2) - ra[:, None] - rb[None, :]
    return float(d.min())


def main(run):
    d = np.load(os.path.join(run, "replay.npz"), allow_pickle=True)
    paths = [str(p) for p in d["paths"]]
    M_all = d["M"]
    if M_all.shape[-2:] == (4, 4) and abs(M_all[0, 0, 3, 3] - 1) < 1e-6 and abs(M_all[0, 0, 3, :3]).sum() > 1e-6:
        M_all = np.transpose(M_all, (0, 1, 3, 2))           # USD 행 벡터 -> 열 벡터
    t = d["t"]
    SW, IW = load("rs080n_wheelgripper")
    ST, _ = load("rs080n_wheelgripper_tire")
    nb = len(SW["base"][1])
    TIRE = (ST["base"][0][nb:], ST["base"][1][nb:])            # 타이어 구 25개 (그리퍼 base 좌표)
    SN, IN = load("rs013n_nut5head")                         # (12/02) v14 5축 헤드 + 너트 보관판 구
    WORK = {frozenset(("Tool", "Tray")), frozenset(("Spindle", "Tray"))}
    idxW = {link_name(p): i for i, p in enumerate(paths) if "/RobotW/" in p}
    idxN = {link_name(p): i for i, p in enumerate(paths) if "/RobotN/" in p}
    if "world" in idxN:
        idxN["NutPlate"] = idxN["world"]                     # 보관판은 캐리지(world 링크)에 고정
    wheels = [i for i, p in enumerate(paths) if "/Vehicle/Wheel_" in p]
    TCP = np.array([0, 0, -0.2905, 1.0])
    res = {"self_W": (9, 0, ""), "tire_arm": (9, 0, ""), "self_N": (9, 0, ""), "work_N": (9, 0, ""), "W_N": (9, 0, ""), "floor_W": (9, 0, ""), "floor_N": (9, 0, "")}
    carry_n = 0
    for k in range(len(t)):
        M = M_all[k]
        tcp = (M[idxW["base"]] @ TCP)[:3]
        carry = any(np.linalg.norm(M[i][:3, 3] - tcp) < 0.03 for i in wheels)
        carry_n += carry
        w, n = world_spheres(SW, M, idxW), world_spheres(SN, M, idxN)
        for key, sp, ign in (("self_W", w, IW), ("self_N", n, IN)):
            ls = list(sp)
            for a in range(len(ls)):
                for b in range(a + 1, len(ls)):
                    pair = frozenset((ls[a], ls[b]))
                    if pair in ign:
                        continue
                    kk = "work_N" if (key == "self_N" and pair in WORK) else key
                    m = min_pair(sp[ls[a]], sp[ls[b]])
                    if m < res[kk][0]:
                        res[kk] = (m, float(t[k]), "%s-%s" % (ls[a], ls[b]))
        if carry:
            Tb = M[idxW["base"]]
            tire = ((Tb[:3, :3] @ TIRE[0].T).T + Tb[:3, 3], TIRE[1])
            w["tire"] = tire
            for a in ("link1", "link2", "link3", "link4", "link5"):
                m = min_pair(tire, w[a])
                if m < res["tire_arm"][0]:
                    res["tire_arm"] = (m, float(t[k]), "tire-" + a)
        for a in w:
            for b in n:
                m = min_pair(w[a], n[b])
                if m < res["W_N"][0]:
                    res["W_N"] = (m, float(t[k]), "%s-%s" % (a, b))
        for key, sp in (("floor_W", w), ("floor_N", n)):
            for a, (c, r) in sp.items():
                if a in ("base_link", "Tray", "NutPlate"):
                    continue
                m = float((c[:, 2] - r).min())
                if m < res[key][0]:
                    res[key] = (m, float(t[k]), a)
    out = {k: {"min_m": round(v[0], 4), "t": v[1], "where": v[2]} for k, v in res.items()}
    out["samples"] = len(t)
    out["carry_samples"] = int(carry_n)
    print(json.dumps(out, ensure_ascii=False, indent=1))
    json.dump(out, open(os.path.join(run, "sphere_check.json"), "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main(sys.argv[1])
