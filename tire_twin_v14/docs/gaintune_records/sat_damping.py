# -*- coding: utf-8 -*-
"""토크 포화 기준 Damping (12/01 ③ 방식): Damping/Stiffness >= v/(2a)
v = 계단마다 최고 속도, a = 그 계단의 감속 구간 최대 감속 (가속 구간 최대 가속도 대신, 중력 방향마다 다른 감속을 반영)
관절별로 계단 중 가장 큰 v/(2a) 를 씀.   python3 sat_damping.py rec.npz [K=1e7] [margin=1.2]"""
import sys
import numpy as np
f = sys.argv[1]; K = float(sys.argv[2]) if len(sys.argv) > 2 else 1e7; mg = float(sys.argv[3]) if len(sys.argv) > 3 else 1.2
d = np.load(f, allow_pickle=True)
c, v, t = np.degrees(d["cmd"]), np.degrees(d["vel"]), d["t"]
names = list(d["names"])
dt = np.median(np.diff(t))
for j, nm in enumerate(names):
    if not nm.startswith("joint"):
        continue
    ch = np.where(np.abs(np.diff(c[:, j])) > 1.0)[0] + 1
    ends = list(ch[1:]) + [len(t)]
    rows = []
    for a0, b0 in zip(ch, ends):
        S = c[a0, j] - c[a0 - 1, j]
        if abs(S) < 25 or t[b0 - 1] - t[a0] < 0.4:
            continue
        vv = np.sign(S) * v[a0:b0, j]                 # 계단 방향 속도
        k = int(np.argmax(vv)); vmax = vv[k]
        acc = np.gradient(vv, dt)
        acc_up = float(np.max(acc[:k + 1])) if k > 0 else np.nan        # 가속
        dec = float(-np.min(acc[k:min(len(acc), k + int(0.15 / dt))]))   # 최고속 뒤 0.15 s 안 최대 감속
        rows.append((vmax, acc_up, dec, vmax / (2 * dec) if dec > 0 else np.nan, np.sign(S)))
    r = np.array(rows)
    worst = np.nanmax(r[:, 3])
    print("%-7s v_max %6.0f deg/s  a_up %7.0f  dec(min..max) %7.0f..%7.0f deg/s^2  v/(2a) worst %.4f s  ->  Damping = %.0f (x%.1f margin: %.0f)" % (
        nm, r[:, 0].max(), np.nanmax(r[:, 1]), r[:, 2].min(), r[:, 2].max(), worst, K * worst, mg, K * worst * mg))
