# -*- coding: utf-8 -*-
"""
RANSAC 적용 전/후 비교 (Isaac Sim 없이 실행).

  적용 전 = "ls"     : 후보 점 전부에 최소제곱 한 번 (이상치를 거르지 않음)
  적용 후 = "ransac" : 지금 방식 (가설 -> 검증 -> 최선 -> 인라이어 재맞춤)
같은 사진, 같은 깊이 잡음에 두 방식을 번갈아 돌려 아래를 뽑는다.

  정렬 과정 : 단계별(휠 면 평면, 림 원, 스터드 원) RANSAC 반복에 따른 인라이어 비율, 잔차 분포 (최소제곱과 비교)
  데이터    : 휠 중심 오차, 축 기울기, 너트 위치 오차, 성공률, 처리 시간
  움직임    : 로봇 목표점 오차의 x / y / z 분산 (너트 로봇 = 너트 5개, 휠 로봇 = 조 4개가 닿는 타이어 둘레 점)
              -> 비전 결과가 로봇 목표를 얼마나 흔드는지

사진
  실제 촬영본 : logs/vision/*.npz (PC1 에서 v12 을 돌리면 촬영마다 저장됨: run_<차>_<바퀴>_<촬영>.npz)
  합성 장면   : synth_scenes.py (이상치 0~3 단계). 촬영본이 없으면 자동으로 이것만 씀

실행
  python3 compare_fit.py                          # 촬영본(있으면) + 합성 장면, 깊이 잡음 0/1/2 배, 장면마다 8번
  python3 compare_fit.py --synthetic-only --trials 4
  python3 compare_fit.py --shots ~/isaac_ws2/tire_twin_all/tire_cell_v12/logs/vision --no-synthetic
결과: results/fit_compare_<시각>/ 에 trials.csv, targets.csv, summary.csv, summary.md, fig1~fig6 PNG
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time
from multiprocessing import Pool

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):       # 작업자마다 스레드 1개: 병렬로 돌려도 처리 시간이 단독 실행과 비슷하게 재짐
    os.environ.setdefault(_v, "1")
import cv2  # noqa: E402

cv2.setNumThreads(1)
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import vision_v12 as VZ  # noqa: E402

MODES = ("ls", "ransac")
LABEL = {"ls": "적용 전 (최소제곱)", "ransac": "적용 후 (RANSAC)"}
JAW_DEG = (45.0, 135.0, 225.0, 315.0)
TIRE_EXTRA = 0.115                      # 림 플랜지 반지름 + 115 mm = 조가 닿는 타이어 둘레 (225/45R18 근처)


# ----------------------------------------------------------------------------- 한 번 시험
def _cam_normal(T_wc, axis_world):
    n = T_wc[:3, :3].T @ np.asarray(axis_world, float)
    return n if n[2] < 0 else -n


def _jaw_points(c_cam, n_cam, r):
    e1, e2 = VZ.plane_basis(n_cam)
    return np.array([c_cam + r * (math.cos(math.radians(a)) * e1 + math.sin(math.radians(a)) * e2) for a in JAW_DEG])


def run_one(job):
    """job = (scene dict, noise, seed, record_trace). 두 방식 결과 rows, target rows, traces"""
    sc, noise, seed, rec = job
    if sc["src"] == "synthetic":
        import synth_scenes as SS
        rgb, dep, K, T, gt = getattr(SS, sc["kind"])(seed=sc["seed"], clutter=sc["clutter"])
    else:
        d = np.load(sc["path"])
        rgb, dep, K, T = d["rgb"], d["depth"], d["K"], d["T_wc"]
        gt = {k: (np.array(v) if isinstance(v, list) else v) for k, v in json.loads(str(d["gt"])).items()}
    dep = np.where(np.isfinite(dep), dep, 0.0).astype(np.float64)
    if noise > 0:
        dep = VZ.add_depth_noise(dep, np.random.default_rng(1000 + seed), noise)
        dep = np.where(dep > 0, dep, 0.0)
    rows, tgts, traces = [], [], []
    Tcw = np.linalg.inv(T)
    gt_c_cam = (Tcw @ np.r_[np.asarray(gt["center"], float), 1.0])[:3]
    gt_n_cam = _cam_normal(T, gt["axis_out"])
    studs_w = np.asarray(gt["studs"], float)
    for mode in MODES:
        VZ.set_fit(mode)
        VZ.TRACE = [] if rec else None
        t0 = time.time()
        try:
            det = VZ.detect_hub(rgb, dep, K) if sc["kind"] == "hub" else VZ.detect_wheel(rgb, dep, K)
        except Exception as ex:  # noqa: BLE001
            det = {"ok": False, "why": "exception: %r" % ex}
        ms = 1000 * (time.time() - t0)
        res = VZ.compare(det, T, gt)
        ok = bool(res.get("ok") and res.get("nut_max_mm") is not None)
        row = {"src": sc["src"], "kind": sc["kind"], "scene": sc["name"], "clutter": sc["clutter"], "noise": noise, "seed": seed, "mode": mode,
               "ok": ok, "why": "" if ok else str(res.get("why") or det.get("why")), "ms": round(ms, 1)}
        if det.get("ok"):
            c_w = VZ.to_world(T, det["center"])[0]
            e = 1000 * (c_w - np.asarray(gt["center"], float))
            row.update({"center_ex_mm": e[0], "center_ey_mm": e[1], "center_ez_mm": e[2], "center_err_mm": float(np.linalg.norm(e)),
                        "tilt_deg": res.get("tilt_deg"), "rim_r_err_mm": res.get("rim_r_err_mm")})
        if ok:
            nw = VZ.to_world(T, det["nuts"])
            errs = []
            for i, p in enumerate(nw):
                j = int(np.argmin(np.linalg.norm(studs_w - p, axis=1)))
                e = 1000 * (p - studs_w[j])
                errs.append(np.linalg.norm(e))
                tgts.append({**{k: row[k] for k in ("kind", "scene", "clutter", "noise", "seed", "mode")}, "robot": "nut", "point": "nut_%d" % i, "ex_mm": e[0], "ey_mm": e[1], "ez_mm": e[2]})
            row.update({"nut3d_max_mm": float(max(errs)), "nut3d_mean_mm": float(np.mean(errs))})
            if sc["kind"] != "hub" and gt.get("rim_r"):
                r = float(gt["rim_r"]) + TIRE_EXTRA
                Pe = VZ.to_world(T, _jaw_points(np.asarray(det["center"], float), np.asarray(det["normal"], float), r))
                Pg = VZ.to_world(T, _jaw_points(gt_c_cam, gt_n_cam, r))
                je = 1000 * (Pe - Pg)
                for i, e in enumerate(je):
                    tgts.append({**{k: row[k] for k in ("kind", "scene", "clutter", "noise", "seed", "mode")}, "robot": "wheel", "point": "jaw_%d" % i, "ex_mm": e[0], "ey_mm": e[1], "ez_mm": e[2]})
                row["jaw_max_mm"] = float(np.linalg.norm(je, axis=1).max())
        rows.append(row)
        if rec and VZ.TRACE:
            for tr in VZ.TRACE:
                traces.append({**tr, "scene": sc["name"], "kind": sc["kind"], "clutter": sc["clutter"], "noise": noise})
    VZ.TRACE = None
    return rows, tgts, traces


# ----------------------------------------------------------------------------- 요약
def summarize(rows, tgts):
    out = []
    keys = sorted({(r["kind"], str(r["clutter"]), r["noise"]) for r in rows}, key=lambda k: (k[0], k[1], k[2]))
    for kind, cl, nz in keys + [(k, "all", "all") for k in sorted({r["kind"] for r in rows})]:
        for mode in MODES:
            R = [r for r in rows if r["kind"] == kind and r["mode"] == mode and (cl == "all" or str(r["clutter"]) == cl) and (nz == "all" or r["noise"] == nz)]
            if not R:
                continue
            G = [r for r in R if r["ok"]]
            Tg = [t for t in tgts if t["kind"] == kind and t["mode"] == mode and (cl == "all" or str(t["clutter"]) == cl) and (nz == "all" or t["noise"] == nz)]
            s = {"kind": kind, "clutter": cl, "noise": nz, "mode": mode, "n": len(R), "success_pct": round(100.0 * len(G) / len(R), 1),
                 "time_ms_mean": round(float(np.mean([r["ms"] for r in R])), 1)}
            for k in ("center_err_mm", "tilt_deg", "nut3d_max_mm", "jaw_max_mm"):
                v = np.array([abs(r[k]) for r in G if r.get(k) is not None], float)
                if len(v):
                    s[k + "_mean"], s[k + "_p95"], s[k + "_max"] = round(float(v.mean()), 3), round(float(np.percentile(v, 95)), 3), round(float(v.max()), 3)
            for rob in ("nut", "wheel"):
                E = np.array([[t["ex_mm"], t["ey_mm"], t["ez_mm"]] for t in Tg if t["robot"] == rob], float)
                if len(E) >= 2:
                    sd = E.std(axis=0, ddof=1)
                    s.update({"%s_std_x_mm" % rob: round(float(sd[0]), 3), "%s_std_y_mm" % rob: round(float(sd[1]), 3), "%s_std_z_mm" % rob: round(float(sd[2]), 3),
                              "%s_rms_mm" % rob: round(float(np.sqrt((E ** 2).sum(axis=1).mean())), 3)})
            out.append(s)
    return out


def write_csv(path, rows):
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})


def write_md(path, summ, meta):
    L = ["# RANSAC 적용 전/후 비교", "", "만든 시각: %s · 사진: %s · 깊이 잡음 배수: %s · 장면마다 반복: %s" % (meta["when"], meta["sources"], meta["noise"], meta["trials"]), "",
         "적용 전 = 후보 점 전부에 최소제곱 한 번, 적용 후 = RANSAC (지금 방식). 오차는 정답(TF 또는 합성 장면 정의값) 대비.", "",
         "## 전체 (모든 이상치 단계·잡음 합침)", "",
         "| 대상 | 방식 | 성공률 % | 중심 오차 평균 mm | 기울기 평균 ° | 기울기 최대 ° | 너트 3D 오차 p95 mm | 너트 로봇 목표 x/y/z 표준편차 mm | 휠 로봇 조 4점 x/y/z 표준편차 mm | 처리 ms |",
         "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    f = lambda s, k: "-" if s.get(k) is None else "%.2f" % s[k]  # noqa: E731
    xyz = lambda s, r: "-" if s.get(r + "_std_x_mm") is None else "%.2f / %.2f / %.2f" % (s[r + "_std_x_mm"], s[r + "_std_y_mm"], s[r + "_std_z_mm"])  # noqa: E731
    for s in [s for s in summ if s["clutter"] == "all"]:
        L.append("| %s | %s | %.0f | %s | %s | %s | %s | %s | %s | %.0f |" % (s["kind"], LABEL[s["mode"]], s["success_pct"], f(s, "center_err_mm_mean"), f(s, "tilt_deg_mean"), f(s, "tilt_deg_max"),
                                                                    f(s, "nut3d_max_mm_p95"), xyz(s, "nut"), xyz(s, "wheel"), s["time_ms_mean"]))
    L += ["", "## 이상치 단계별 (잡음 합침)", "", "| 대상 | 이상치 | 방식 | 성공률 % | 기울기 평균 ° | 너트 3D 오차 p95 mm | 너트 로봇 RMS mm | 휠 로봇 RMS mm |", "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    groups = {}
    for s in summ:
        if s["clutter"] == "all":
            continue
        groups.setdefault((s["kind"], s["clutter"], s["mode"]), []).append(s)
    for (kind, cl, mode), ss in sorted(groups.items()):
        n = sum(s["n"] for s in ss)
        sp = sum(s["success_pct"] * s["n"] for s in ss) / n
        wavg = lambda k: (lambda v: "-" if not v else "%.2f" % (sum(a * b for a, b in v) / sum(b for _, b in v)))([(s[k], s["n"]) for s in ss if s.get(k) is not None])  # noqa: E731
        L.append("| %s | %s | %s | %.0f | %s | %s | %s | %s |" % (kind, cl, LABEL[mode], sp, wavg("tilt_deg_mean"), wavg("nut3d_max_mm_p95"), wavg("nut_rms_mm"), wavg("wheel_rms_mm")))
    L += ["", "이상치 단계: 0 = 없음, 1 = 깊이 경계의 날아다니는 화소, 2 = 1 + 반사광, 3 = 2 + 가짜 돌기 (합성 장면). real = PC1 촬영본.",
          "로봇 목표 x/y/z: 합성 장면은 카메라 좌표 (x 오른쪽, y 아래, z 카메라에서 멀어지는 쪽 = 휠 축 방향), 촬영본은 월드 좌표."]
    open(path, "w", encoding="utf-8").write("\n".join(L) + "\n")


# ----------------------------------------------------------------------------- 그래프
C_BEFORE, C_AFTER = "#eb6834", "#2a78d6"          # 범주 슬롯 2 (주황) = 적용 전, 슬롯 1 (파랑) = 적용 후
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e6e5e0", "#fcfcfb"
COL = {"ls": C_BEFORE, "ransac": C_AFTER}


def _style(plt):
    from matplotlib import font_manager
    for p in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"):
        if os.path.exists(p):
            font_manager.fontManager.addfont(p)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=p).get_name()
            break
    plt.rcParams.update({"axes.unicode_minus": False, "figure.facecolor": SURF, "axes.facecolor": SURF, "axes.edgecolor": GRID, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
                         "axes.spines.right": False, "font.size": 10, "axes.titlesize": 11, "axes.titleweight": "bold", "axes.titlecolor": INK, "legend.frameon": False})


def _ellipse(ax, P, color):
    from matplotlib.patches import Ellipse
    if len(P) < 3:
        return
    cov = np.cov(P.T)
    w, v = np.linalg.eigh(cov)
    w = np.maximum(w, 1e-12)
    k = math.sqrt(5.991)                                           # 95 % (자유도 2)
    ang = math.degrees(math.atan2(v[1, 1], v[0, 1]))
    ax.add_patch(Ellipse(P.mean(axis=0), 2 * k * math.sqrt(w[1]), 2 * k * math.sqrt(w[0]), angle=ang, fill=False, ec=color, lw=2))


def plots(out, rows, tgts, traces, summ):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _style(plt)
    figs = []

    # 단계마다 '이상치가 가장 많은 장면'(최소제곱의 허용 오차 안 비율이 가장 낮은 경우) 하나를 골라 두 방식을 나란히 보여 줌
    stages = [("wheel_plane", "① 휠 면 평면"), ("rim_circle", "② 림 원"), ("stud_circle", "③ 스터드 원")]

    def pick(st):
        L_ = [t for t in traces if t["stage"] == st and t["mode"] == "ls"]
        for t in sorted(L_, key=lambda t: t["inlier_ratio"]):
            r = next((x for x in traces if x["stage"] == st and x["mode"] == "ransac" and x["scene"] == t["scene"] and x["noise"] == t["noise"]), None)
            if r is not None:
                return t, r
        return None, None

    def case(t):
        return "" if t is None else "%s, 잡음 %g배" % ("촬영본 " + t["scene"] if t["clutter"] == "real" else "이상치 %s단계" % t["clutter"], t["noise"])

    # fig1 정렬 과정: RANSAC 반복에 따른 '지금까지 최선 가설의 인라이어 비율' vs 최소제곱의 인라이어 비율
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.0))
    for ax, (st, title) in zip(axs, stages):
        tr_l, tr_r = pick(st)
        if tr_r is not None:
            ax.plot(np.arange(1, len(tr_r["curve"]) + 1), 100 * tr_r["curve"], color=C_AFTER, lw=2, label=LABEL["ransac"])
            ax.annotate("%.0f %%" % (100 * tr_r["inlier_ratio"]), (len(tr_r["curve"]), 100 * tr_r["curve"][-1]), textcoords="offset points", xytext=(-4, 6), ha="right", color=INK, fontsize=9)
        if tr_l is not None:
            ax.axhline(100 * tr_l["inlier_ratio"], color=C_BEFORE, lw=2, ls="--", label=LABEL["ls"] + " (한 번)")
        ax.set_title("%s\n%s" % (title, case(tr_l)), fontsize=10.5)
        ax.set_xlabel("가설 시험 횟수" if st == "stud_circle" else "반복 횟수")
        ax.set_ylabel("허용 오차 안 점 비율 [%]")
        ax.set_ylim(0, 112)
    axs[0].legend(loc="upper left", fontsize=8.5)
    fig.suptitle("정렬 과정: RANSAC 은 반복하며 이상치를 뺀 가설로 수렴, 최소제곱은 이상치까지 한 번에 맞춤 (단계마다 이상치가 가장 많은 장면)", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    figs.append(("fig1_정렬과정_수렴.png", fig))

    # fig2 잔차 분포: 최소제곱(전체 점) vs RANSAC(인라이어 / 이상치)
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.0))
    for ax, (st, title) in zip(axs, stages):
        tr_l, tr_r = pick(st)
        hi = max([1.0] + [float(np.percentile(1000 * t["resid"], 99.5)) for t in (tr_r, tr_l) if t is not None and len(t["resid"])])
        bins = np.linspace(0, hi, 40)
        if tr_l is not None:
            ax.hist(1000 * tr_l["resid"], bins=bins, color=C_BEFORE, alpha=0.55, label=LABEL["ls"] + ": 모든 점")
        if tr_r is not None:
            ax.hist(1000 * tr_r["resid"][tr_r["inl"]], bins=bins, color=C_AFTER, alpha=0.75, label=LABEL["ransac"] + ": 인라이어")
            ax.hist(1000 * tr_r["resid"][~tr_r["inl"]], bins=bins, color=INK2, alpha=0.45, label="RANSAC 이 버린 이상치")
            ax.axvline(1000 * (tr_r["tol"] or 0.004), color=INK, lw=1, ls=":")
            ax.annotate("허용 오차", (1000 * (tr_r["tol"] or 0.004), 1), xycoords=("data", "axes fraction"), xytext=(4, -12), textcoords="offset points", fontsize=8, color=INK2)
        ax.set_yscale("log")
        ax.set_title("%s\n%s" % (title, case(tr_l)), fontsize=10.5)
        ax.set_xlabel("맞춘 모형까지 거리 |잔차| [mm]")
        ax.set_ylabel("점 수 (로그)")
    axs[0].legend(loc="upper right", fontsize=8)
    fig.suptitle("잔차 분포: 최소제곱은 이상치까지 끌어안아 꼬리가 길고, RANSAC 은 허용 오차 밖을 이상치로 분리", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    figs.append(("fig2_정렬과정_잔차분포.png", fig))

    # 비교 단위: 휠 사진은 이상치 단계별, 허브 사진은 깊이 잡음 단계별 (허브 오차를 키우는 것은 잡음이 만든 가짜 스터드 후보)
    GROUPS = [("wheel", "nut", "너트 로봇 목표 · 휠 사진 (너트 5개)"), ("hub", "nut", "너트 로봇 목표 · 허브 사진 (스터드 5개)"), ("wheel", "wheel", "휠 로봇 목표 · 휠 사진 (조 4점)")]
    kinds_present = {r["kind"] for r in rows}
    GROUPS = [g for g in GROUPS if g[0] in kinds_present]

    def facet(kind):
        if kind == "hub":
            return "noise", sorted({r["noise"] for r in rows if r["kind"] == kind}), "잡음 %g배"
        return "clutter", sorted({str(r["clutter"]) for r in rows if r["kind"] == kind}), "이상치 %s"

    def E_of(kind, rob, mode, key=None, val=None):
        return np.array([[t["ex_mm"], t["ey_mm"], t["ez_mm"]] for t in tgts if t["kind"] == kind and t["robot"] == rob and t["mode"] == mode
                         and (key is None or str(t[key]) == str(val))], float)

    # fig3 로봇 목표점 오차 산점도 (x-y, x-z, y-z) + 95 % 타원
    fig, axs = plt.subplots(len(GROUPS), 3, figsize=(13, 4.1 * len(GROUPS)), squeeze=False)
    for r_i, (kind, rob, rname) in enumerate(GROUPS):
        for c_i, (a, b, an, bn) in enumerate(((0, 1, "x", "y"), (0, 2, "x", "z"), (1, 2, "y", "z"))):
            ax = axs[r_i, c_i]
            for mode in MODES:
                E = E_of(kind, rob, mode)
                if not len(E):
                    continue
                P = E[:, [a, b]]
                rms = float(np.sqrt((E ** 2).sum(axis=1).mean()))
                ax.scatter(P[:, 0], P[:, 1], s=9, color=COL[mode], alpha=0.35, lw=0, label="%s  n=%d, RMS %.1f mm" % (LABEL[mode], len(P), rms))
                _ellipse(ax, P, COL[mode])
            ax.axhline(0, color=INK2, lw=0.8)
            ax.axvline(0, color=INK2, lw=0.8)
            ax.set_xlabel("%s 오차 [mm]" % an)
            ax.set_ylabel("%s 오차 [mm]" % bn)
            ax.set_title("%s%s–%s" % (rname + " · " if c_i == 0 else "", an, bn), loc="left" if c_i == 0 else "center")
            ax.set_aspect("equal", adjustable="datalim")
        h_, l_ = axs[r_i, 0].get_legend_handles_labels()
        axs[r_i, 1].legend(h_, l_, loc="lower right", fontsize=8, markerscale=2, framealpha=0.9, frameon=True, edgecolor=GRID)
    fig.suptitle("로봇 목표점 오차의 퍼짐 (모든 조건 합침, 타원 = 95 % 범위, 검출에 성공한 경우만)", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    figs.append(("fig3_로봇목표_xyz_산점도.png", fig))

    # fig4 x / y / z 표준편차 (휠 사진 = 이상치 단계별, 허브 사진 = 잡음 단계별)
    ncol = max(len(facet(k)[1]) for k, _, _ in GROUPS)
    fig, axs = plt.subplots(len(GROUPS), ncol, figsize=(3.3 * ncol, 3.4 * len(GROUPS)), squeeze=False)
    for r_i, (kind, rob, rname) in enumerate(GROUPS):
        key, levels, fmt = facet(kind)
        top_ = 0.0
        for c_i in range(ncol):
            ax = axs[r_i, c_i]
            if c_i >= len(levels):
                ax.axis("off")
                continue
            for m_i, mode in enumerate(MODES):
                E = E_of(kind, rob, mode, key, levels[c_i])
                sd = E.std(axis=0, ddof=1) if len(E) >= 2 else np.full(3, np.nan)
                top_ = max(top_, float(np.nanmax(sd)) if np.isfinite(sd).any() else 0.0)
                x = np.arange(3) + (m_i - 0.5) * 0.38
                ax.bar(x, sd, width=0.36, color=COL[mode], label=LABEL[mode])
                for xi, v in zip(x, sd):
                    if np.isfinite(v):
                        ax.annotate("%.1f" % v, (xi, v), xytext=(0, 2), textcoords="offset points", ha="center", fontsize=8, color=INK)
            ax.set_xticks(range(3))
            ax.set_xticklabels(["x", "y", "z"])
            ax.set_title(fmt % levels[c_i], fontsize=10)
            if c_i == 0:
                ax.set_ylabel("오차 표준편차 [mm]")
                ax.annotate(rname, (0, 1.16), xycoords="axes fraction", fontsize=10.5, fontweight="bold", color=INK)
        for c_i in range(len(levels)):
            axs[r_i, c_i].set_ylim(0, top_ * 1.18 + 0.1)
    axs[0, 0].legend(loc="upper left", fontsize=8)
    fig.suptitle("움직임 x / y / z 분산: 이상치(휠)·잡음(허브)이 늘면 목표점이 흔들리고, 최소제곱이 RANSAC 보다 더 크게 흔들림", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout(h_pad=2.2)
    figs.append(("fig4_로봇목표_xyz_표준편차.png", fig))

    # fig5 성공률 + 기울기 오차
    kinds = sorted(kinds_present, key=lambda k: 0 if k == "wheel" else 1)
    fig, axs = plt.subplots(2, len(kinds), figsize=(6.2 * len(kinds), 7.2), squeeze=False)
    for k_i, kind in enumerate(kinds):
        key, levels, fmt = facet(kind)
        nm = "휠 사진" if kind == "wheel" else "허브 사진"
        ax = axs[0, k_i]
        ys_all = {}
        for m_i, mode in enumerate(MODES):
            ys = []
            for lv in levels:
                R = [r for r in rows if r["kind"] == kind and r["mode"] == mode and str(r[key]) == str(lv)]
                ys.append(100.0 * sum(r["ok"] for r in R) / len(R) if R else np.nan)
            ys_all[mode] = ys
            ax.plot(np.arange(len(levels)) + (m_i - 0.5) * 0.06, ys, marker="o", ms=8, lw=2, color=COL[mode], label=LABEL[mode])
        if np.allclose(ys_all["ls"], ys_all["ransac"], equal_nan=True):
            ax.annotate("두 방식 모두 %.0f %% (선이 겹침)" % ys_all["ls"][0], (0.02, 0.06), xycoords="axes fraction", fontsize=9, color=INK2)
        ax.set_xticks(range(len(levels)))
        ax.set_xticklabels([fmt % lv for lv in levels])
        ax.set_ylim(0, 105)
        ax.set_ylabel("검출 성공률 [%]")
        ax.set_title("%s · 성공률" % nm)
        ax = axs[1, k_i]
        data, pos, cols = [], [], []
        for c_i, lv in enumerate(levels):
            for m_i, mode in enumerate(MODES):
                v = [abs(r["tilt_deg"]) for r in rows if r["kind"] == kind and r["mode"] == mode and str(r[key]) == str(lv) and r.get("tilt_deg") is not None]
                data.append(v if v else [np.nan])
                pos.append(c_i + (m_i - 0.5) * 0.36)
                cols.append(COL[mode])
        bp = ax.boxplot(data, positions=pos, widths=0.3, patch_artist=True, showfliers=True, medianprops={"color": INK}, flierprops={"markersize": 4})
        for patch, c in zip(bp["boxes"], cols):
            patch.set_facecolor(c)
            patch.set_alpha(0.6)
            patch.set_edgecolor(c)
        ax.set_xticks(range(len(levels)))
        ax.set_xticklabels([fmt % lv for lv in levels])
        ax.set_ylabel("%s 축 기울기 오차 [°]" % ("휠" if kind == "wheel" else "허브"))
        ax.set_title("%s · 축 기울기 오차 (검출 성공한 경우)" % nm)
    axs[0, 0].legend(loc="lower left", fontsize=8)
    fig.suptitle("검출 성공률과 축 기울기 오차 (휠 사진 = 이상치 단계별, 허브 사진 = 잡음 단계별)", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    figs.append(("fig5_성공률_기울기오차.png", fig))

    # fig6 처리 시간
    fig, ax = plt.subplots(figsize=(6.5, 3.6))
    data = [[r["ms"] for r in rows if r["mode"] == m and r["kind"] == k and (k != "hub" or r["noise"] <= 1.0)] for k in kinds for m in MODES]
    labels = ["%s\n%s" % ("휠" if k == "wheel" else "허브" if k == "hub" else k, LABEL[m]) for k in kinds for m in MODES]
    bp = ax.boxplot(data, patch_artist=True, medianprops={"color": INK})
    for patch, m in zip(bp["boxes"], [m for _ in kinds for m in MODES]):
        patch.set_facecolor(COL[m])
        patch.set_alpha(0.6)
        patch.set_edgecolor(COL[m])
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylabel("검출 한 번 [ms]")
    ax.set_title("처리 시간 (1280×800 한 장 · 7개 병렬 실행 중 측정이라 단독보다 큼\n두 방식의 차이를 보는 용도 · 허브는 잡음 1배 이하)", fontsize=10)
    fig.tight_layout()
    figs.append(("fig6_처리시간.png", fig))

    for name, f in figs:
        f.savefig(os.path.join(out, name), dpi=150)
        plt.close(f)
    return [n for n, _ in figs]


# ----------------------------------------------------------------------------- 저장된 결과 다시 읽기 (--replot)
def _num(v):
    if v in ("", None):
        return None
    if v in ("True", "False"):
        return v == "True"
    try:
        return float(v)
    except ValueError:
        return v


def load_results(d):
    rd = lambda f: [{k: _num(v) for k, v in r.items()} for r in csv.DictReader(open(os.path.join(d, f), encoding="utf-8-sig"))]  # noqa: E731
    rows, tgts = rd("trials.csv"), rd("targets.csv")
    for r in rows + tgts:                                          # 이상치 단계는 문자열로 비교 (real 섞임)
        if isinstance(r.get("clutter"), float):
            r["clutter"] = int(r["clutter"])
    traces = json.loads(str(np.load(os.path.join(d, "traces.npz"))["traces"]))
    for t in traces:
        for k in ("resid", "curve"):
            t[k] = None if t[k] is None else np.array(t[k], float)
        t["inl"] = np.array(t["inl"], bool)
    return rows, tgts, traces


# ----------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shots", default=os.path.join(HERE, "logs", "vision"))
    ap.add_argument("--no-synthetic", action="store_true")
    ap.add_argument("--synthetic-only", action="store_true")
    ap.add_argument("--trials", type=int, default=8, help="장면 x 잡음 조합마다 반복 (잡음 난수만 바뀜; 합성 장면은 자세도 바뀜)")
    ap.add_argument("--noise", default="0,1,2", help="깊이 잡음 배수 (1 = D455 모형: 1 m 에서 2 mm)")
    ap.add_argument("--clutter", default="0,1,2,3", help="합성 장면 이상치 단계")
    ap.add_argument("--out", default=None)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--replot", default=None, help="이미 만든 결과 폴더: 검출은 다시 하지 않고 표·그래프만 다시 만듦")
    a = ap.parse_args()
    if a.replot:
        rows, tgts, traces = load_results(a.replot)
        summ = summarize(rows, tgts)
        write_csv(os.path.join(a.replot, "summary.csv"), summ)
        print("그래프:", ", ".join(plots(a.replot, rows, tgts, traces, summ)))
        return
    noises = [float(x) for x in a.noise.split(",")]
    scenes = []
    if not a.synthetic_only:
        for p in sorted(glob.glob(os.path.join(a.shots, "*.npz"))):
            nm = os.path.basename(p)[:-4]
            if "gt" not in np.load(p).files:
                continue
            scenes.append({"src": "real", "kind": "hub" if nm.endswith("look_hub") else "wheel", "name": nm, "clutter": "real", "path": p})
    if not a.no_synthetic:
        for kind in ("wheel", "hub"):
            for cl in [int(x) for x in a.clutter.split(",")]:
                scenes.append({"src": "synthetic", "kind": kind, "name": "synth_%s_c%d" % (kind, cl), "clutter": cl, "seed": 0})
    if not scenes:
        sys.exit("사진이 없습니다 (--shots 폴더가 비었고 --no-synthetic)")
    jobs = []
    for sc in scenes:
        for nz in noises:
            for s in range(a.trials):
                scx = dict(sc, seed=s) if sc["src"] == "synthetic" else sc        # 합성 장면은 반복마다 휠 자세·회전각도 새로
                jobs.append((scx, nz, s, s == 0))                       # 정렬 과정은 반복 0번만 기록
    t0 = time.time()
    print("장면 %d개 x 잡음 %d단계 x %d회 x 2방식 = 검출 %d번 (작업자 %d)" % (len(scenes), len(noises), a.trials, 2 * len(jobs), a.workers))
    with Pool(a.workers) as pool:
        res = pool.map(run_one, jobs, chunksize=1)
    rows = [r for rr, _, _ in res for r in rr]
    tgts = [t for _, tt, _ in res for t in tt]
    traces = [t for _, _, trs in res for t in trs]
    out = a.out or os.path.join(HERE, "results", "fit_compare_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    write_csv(os.path.join(out, "trials.csv"), rows)
    write_csv(os.path.join(out, "targets.csv"), tgts)
    summ = summarize(rows, tgts)
    write_csv(os.path.join(out, "summary.csv"), summ)
    srcs = sorted({sc["src"] for sc in scenes})
    write_md(os.path.join(out, "summary.md"), summ, {"when": time.strftime("%Y-%m-%d %H:%M"), "sources": " + ".join("촬영본 %d장" % sum(s["src"] == "real" for s in scenes) if x == "real" else "합성 장면" for x in srcs),
                                                    "noise": a.noise, "trials": a.trials})
    np.savez_compressed(os.path.join(out, "traces.npz"), traces=np.array(json.dumps([{k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in t.items()} for t in traces], default=float)))
    names = plots(out, rows, tgts, traces, summ)
    print("끝 (%.0f s) -> %s" % (time.time() - t0, out))
    print(open(os.path.join(out, "summary.md"), encoding="utf-8").read())
    print("그래프:", ", ".join(names))


if __name__ == "__main__":
    main()
