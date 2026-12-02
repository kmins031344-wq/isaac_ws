# -*- coding: utf-8 -*-
"""Gain Tuner 계단 시험 기록(npz: cmd/obs/t, 관절 순서 = articulation dof 순서) -> 관절별 오버슈트.
12/01 기준과 같게: 30 도 계단만(|S| >= 25 도, 첫 반쪽 계단 제외), 관절별 최악값. 정지 오차 = 계단 끝 0.05 s 평균 |목표 - 실제|.
  python3 analyze_steps.py a.npz [b.npz ...]"""
import sys
import numpy as np

def analyze(f):
    d = np.load(f, allow_pickle=True)
    cmd, obs, t = np.degrees(d["cmd"]), np.degrees(d["obs"]), d["t"]
    names = list(d["names"]) if "names" in d.files else ["track_joint"] + ["joint%d" % i for i in range(1, 7)] + ["spindle_joint"]
    out = {}
    for j, nm in enumerate(names):
        if not str(nm).startswith("joint"):
            continue
        c = cmd[:, j]
        ch = np.where(np.abs(np.diff(c)) > 1.0)[0] + 1
        if len(ch) == 0:
            continue
        ends = list(ch[1:]) + [len(c)]
        osv, sse, n = [], [], 0
        for a, b in zip(ch, ends):
            S = c[a] - c[a - 1]
            if abs(S) < 25.0 or t[b - 1] - t[a] < 0.4:      # 30 도 계단만, 시험 구간 경계의 1 샘플짜리 계단은 뺌
                continue
            seg = obs[a:b, j]
            # 같은 관절 시험 구간 안에서만 (다음 관절 시험으로 넘어가면 멈춤)
            osv.append(max(0.0, float(np.max(np.sign(S) * (seg - c[a])))) / abs(S) * 100)
            tail = seg[t[a:b] >= t[b - 1] - 0.05]
            sse.append(float(np.mean(np.abs(c[a] - tail))))
            n += 1
        out[str(nm)] = (max(osv) if osv else float("nan"), max(sse) if sse else float("nan"), n, float(t[ch[0]]))
    return out

res = {f: analyze(f) for f in sys.argv[1:]}
for f, r in res.items():
    print(f.split("/")[-1])
    for nm, (o, e, n, t0) in r.items():
        print("  %-7s overshoot %6.1f %%   end error %6.2f deg   (%d steps of 30 deg, starts t=%.1f s)" % (nm, o, e, n, t0))
