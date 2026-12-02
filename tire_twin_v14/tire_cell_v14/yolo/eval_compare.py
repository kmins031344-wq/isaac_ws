#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[3] OpenCV(현재 V14) vs YOLO(A안) vs 하이브리드(B안) 를 같은 촬영·같은 정답으로 비교.

  python3 eval_compare.py --weights runs/detect/train/weights/best.pt                 # dataset/split.json 의 test 그림
  python3 eval_compare.py --oracle                                                    # YOLO 대신 정답 박스 (YOLO 가 완벽할 때 상한선 / 파이프라인 점검)
  python3 eval_compare.py --weights best.pt --split all --conditions clean,noise1,noise3,dark,bright,occlude
  python3 eval_compare.py --weights best.pt --npz "../logs/vision/*.npz"                # split.json 없이 직접

조건 (--conditions, 같은 촬영에 같은 잡음):
  clean   원본                    noise1 / noise3   D455 깊이 잡음 1배·3배 (1 m 에서 2 mm·6 mm)
  dark    컬러 x0.45 (어두운 곳)    bright            컬러 x1.6 (반사·과노출)
  occlude 너트 하나 앞에 공구 같은 물체 (회색 네모, 깊이 8 cm 앞)

나오는 것 (yolo/results/<이름>/):
  per_shot.csv     촬영 x 조건 x 방식 마다 오차
  summary.csv      방식 x 조건: 성공률, 정확 성공률(너트 최대 오차 < --tol-mm), 오차 중앙값·95%, 시간
  summary.md       발표용 표
  success_rate.png, nut_error.png, center_error.png, tilt_error.png, latency.png
  examples/*.jpg   같은 장면을 세 방식으로 나란히 (초록 = 검출, 빨간 점 = 정답)
"""
import argparse
import csv
import json
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vision_yolo as VY  # noqa: E402
import yolo_common as YC  # noqa: E402
from yolo_common import VZ  # noqa: E402

METHOD_LABEL = {"opencv": "OpenCV (V14)", "yolo": "YOLO (A안)", "hybrid": "YOLO+기하 (B안)"}
METHOD_TAG = {"opencv": "OpenCV (V14)", "yolo": "YOLO only (A)", "hybrid": "YOLO + geometry (B)"}   # 그림 안 글씨용 (영어)
METHOD_COLOR ={"opencv": "#257de0", "yolo": "#f47230", "hybrid": "#00b894"}     # 범주 색 고정 순서 (방식마다 항상 같은 색)
ALL_CONDS = ["clean", "noise1", "noise3", "dark", "bright", "occlude"]
FIELDS = ["name", "car", "corner", "kind", "cond", "method", "ok", "nuts_found", "accurate", "center_radial_mm", "center_axial_mm", "tilt_deg",
          "rim_r_err_mm", "nut_mean_mm", "nut_max_mm", "n_blobs", "ms_detect", "ms_yolo", "ms_total", "why"]


def perturb(shot, cond, seed):
    rgb, dep = shot["rgb"], shot["depth"]
    rng = np.random.default_rng(seed)
    d = np.where(np.isfinite(dep), dep, 0.0)
    if cond == "clean":
        return rgb, dep
    if cond.startswith("noise"):
        s = float(cond[5:] or 1)
        d = VZ.add_depth_noise(d, rng, s)
        return rgb, np.where(d > 0, d, 0.0)
    if cond == "dark":
        return np.clip(rgb.astype(np.float32) * 0.45, 0, 255).astype(np.uint8), dep
    if cond == "bright":
        return np.clip(rgb.astype(np.float32) * 1.6, 0, 255).astype(np.uint8), dep
    if cond == "occlude":
        c, n, S = YC.gt_in_camera(shot)
        s = S[rng.integers(len(S))]
        uv = VZ.project(s, shot["K"])[0]
        half = 1.4 * YC.LUG_BOX_R * shot["K"][0, 0] / s[2]
        x0, y0 = int(uv[0] - half + rng.normal(0, 0.3 * half)), int(uv[1] - half + rng.normal(0, 0.3 * half))
        x1, y1 = x0 + int(2 * half), y0 + int(2.6 * half)              # 아래로 긴 막대 (공구 손잡이 느낌)
        h, w = d.shape
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, w), min(y1, h)
        r2, d2 = rgb.copy(), d.copy()
        r2[y0:y1, x0:x1] = (70, 72, 75)
        d2[y0:y1, x0:x1] = max(s[2] - 0.08, 0.3)
        return r2, d2
    raise ValueError(cond)


def gt_nut_points_cam(shot):
    return YC.gt_in_camera(shot)[2]


def write_example(ims, shot, cond, fn, hh=420):
    """같은 장면 그림들을 정답 휠/허브 둘레로 잘라 나란히 (글씨는 영어: OpenCV putText 는 한글을 못 씀)"""
    c, n, _ = YC.gt_in_camera(shot)
    r = (float(shot["gt"].get("rim_r") or 0.0) + 0.12) if not shot["is_hub"] else 0.16
    x1, y1, x2, y2 = YC.circle_box(c, n, r, shot["K"])
    h, w = shot["depth"].shape
    s = max(x2 - x1, y2 - y1) / 2
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    x0, y0, x1, y1 = max(int(cx - s), 0), max(int(cy - s), 0), min(int(cx + s), w), min(int(cy + s), h)
    out = []
    for im, t in ims:
        p = cv2.resize(im[y0:y1, x0:x1], (int((x1 - x0) * hh / max(y1 - y0, 1)), hh))
        p = np.vstack([np.zeros((30, p.shape[1], 3), np.uint8), p])
        cv2.putText(p, t, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        out.append(np.hstack([p, np.full((p.shape[0], 4, 3), 255, np.uint8)]))
    im = np.hstack(out)
    im = np.vstack([np.full((28, im.shape[1], 3), 40, np.uint8), im])
    cv2.putText(im, "%s  [%s]   green = detected (accurate), orange = detected (not accurate), red dots = ground truth" % (shot["name"], cond),
                (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.imwrite(fn, cv2.cvtColor(im, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])


def run(a):
    # ---------- 촬영 목록
    if a.npz:
        files = YC.find_npz(a.npz)
    else:
        sp = json.load(open(a.split_json))
        files = [v["npz"] for v in sp.values() if a.split == "all" or v["split"] == a.split]
    if a.limit:
        files = files[: a.limit]
    if not files:
        sys.exit("평가할 npz 가 없습니다 (--split-json %s, --split %s)" % (a.split_json, a.split))
    conds = [c for c in a.conditions.split(",") if c]
    det_yolo = VY.OracleDetector(a.oracle_jitter) if a.oracle else VY.YoloDetector(a.weights, conf=a.conf, imgsz=a.imgsz, device=a.device)
    out_dir = os.path.join(a.out, a.name or ("oracle" if a.oracle else os.path.splitext(os.path.basename(a.weights))[0]))
    os.makedirs(os.path.join(out_dir, "examples"), exist_ok=True)
    print("[eval] %d shots x %d conditions -> %s" % (len(files), len(conds), out_dir))

    rows = []
    ex_set = set()                                                     # 예시 그림: 휠·허브 촬영에서 고르게 a.examples 장씩
    for hub in (False, True):
        idx = [i for i, f in enumerate(files) if (YC.parse_name(f)[2] == "look_hub") == hub]
        if idx and a.examples > 0:
            ex_set |= {idx[int(k)] for k in np.linspace(0, len(idx) - 1, min(a.examples, len(idx)))}
    for i, f in enumerate(files):
        shot = YC.load_shot(f)
        K = shot["K"]
        gt_cam = gt_nut_points_cam(shot)
        for ci, cond in enumerate(conds):
            rgb, dep = perturb(shot, cond, seed=1000 * i + ci)
            if a.oracle:
                dets, ms_y = det_yolo.detect_shot(shot)                     # 정답 박스는 원본 기준 (가림 조건에서도 박스는 그대로 = 상한선)
            else:
                dets, ms_y = det_yolo.detect(rgb)
            ims = []
            for m in VY.METHODS:
                VZ.set_fit("ransac")
                t0 = time.perf_counter()
                try:
                    det = VY.detect(m, rgb, dep, K, dets, hub=shot["is_hub"])
                except Exception as ex:  # noqa: BLE001
                    det = {"ok": False, "why": "exception: %r" % ex}
                ms_d = 1000 * (time.perf_counter() - t0)
                ms_tot = ms_d + (ms_y if m != "opencv" else 0.0)
                cmp_ = VZ.compare(det, shot["T_wc"], shot["gt"]) if det.get("ok") else {"ok": False}
                nuts_found = bool(det.get("ok") and det.get("nuts") is not None)
                nm = cmp_.get("nut_max_mm")
                row = {"name": shot["name"], "car": shot["meta"]["car"], "corner": shot["meta"]["corner"], "kind": shot["meta"]["kind"], "cond": cond, "method": m,
                       "ok": int(bool(det.get("ok"))), "nuts_found": int(nuts_found), "accurate": int(nuts_found and nm is not None and nm < a.tol_mm and abs(cmp_.get("tilt_deg", 99)) < a.tol_deg),
                       "n_blobs": det.get("n_blobs"), "ms_detect": round(ms_d, 2), "ms_yolo": round(ms_y, 2) if m != "opencv" else 0.0, "ms_total": round(ms_tot, 2), "why": det.get("why")}
                for k in ("center_radial_mm", "center_axial_mm", "tilt_deg", "rim_r_err_mm", "nut_mean_mm", "nut_max_mm"):
                    v = cmp_.get(k)
                    row[k] = None if v is None else round(float(v), 3)
                rows.append(row)
                if i in ex_set:
                    t = "%s  %s" % (METHOD_TAG[m], ("nut max %.1f mm" % nm) if nm is not None else ("FAIL" if not det.get("ok") else "no nuts"))
                    ims.append((VY.draw_det(rgb, K, det, gt_cam, "", (0, 255, 0) if row["accurate"] else (255, 170, 0)), t))
            if ims:
                if not a.oracle:                                       # YOLO 박스도 한 장
                    ims.insert(1, (YC.draw_boxes(rgb, dets, (255, 0, 255)), "YOLO boxes (%d)" % len(dets)))
                write_example(ims, shot, cond, os.path.join(out_dir, "examples", "%s_%s.jpg" % (cond, shot["name"])))
        if (i + 1) % 10 == 0 or i + 1 == len(files):
            print("  %d / %d" % (i + 1, len(files)))

    with open(os.path.join(out_dir, "per_shot.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, FIELDS)
        w.writeheader()
        w.writerows(rows)
    summ = summarize(rows, conds)
    with open(os.path.join(out_dir, "summary.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, list(summ[0].keys()))
        w.writeheader()
        w.writerows(summ)
    write_md(summ, out_dir, a, len(files))
    plots(rows, summ, conds, out_dir)
    print("[eval] done: %s" % out_dir)
    for s in summ:
        if s["group"] == "all":
            print("  %-16s %-8s success %5.1f%%  accurate %5.1f%%  nut max median %s mm  %s ms" % (
                METHOD_LABEL[s["method"]], s["cond"], s["nuts_found_pct"], s["accurate_pct"], s["nut_max_med"], s["ms_total_mean"]))


def _stat(v, q):
    v = [x for x in v if x is not None]
    return round(float(np.percentile(v, q)), 2) if v else None


def summarize(rows, conds):
    out = []
    for kind_grp in ("all", "wheel", "hub"):
        for c in conds:
            for m in VY.METHODS:
                R = [r for r in rows if r["cond"] == c and r["method"] == m and (kind_grp == "all" or (r["kind"] == "look_hub") == (kind_grp == "hub"))]
                if not R:
                    continue
                okR = [r for r in R if r["nuts_found"]]
                out.append({"group": kind_grp, "cond": c, "method": m, "n": len(R),
                            "ok_pct": round(100.0 * np.mean([r["ok"] for r in R]), 1),
                            "nuts_found_pct": round(100.0 * np.mean([r["nuts_found"] for r in R]), 1),
                            "accurate_pct": round(100.0 * np.mean([r["accurate"] for r in R]), 1),
                            "center_radial_med": _stat([r["center_radial_mm"] for r in okR], 50), "center_radial_p95": _stat([r["center_radial_mm"] for r in okR], 95),
                            "tilt_med": _stat([r["tilt_deg"] for r in okR], 50), "tilt_p95": _stat([r["tilt_deg"] for r in okR], 95),
                            "nut_mean_med": _stat([r["nut_mean_mm"] for r in okR], 50), "nut_max_med": _stat([r["nut_max_mm"] for r in okR], 50),
                            "nut_max_p95": _stat([r["nut_max_mm"] for r in okR], 95),
                            "ms_total_mean": round(float(np.mean([r["ms_total"] for r in R])), 1), "ms_yolo_mean": round(float(np.mean([r["ms_yolo"] for r in R])), 1)})
    return out


def write_md(summ, out_dir, a, n):
    L = ["# OpenCV vs YOLO 비교 결과", "", "- 촬영 %d 장, 검출기: %s, 정확 기준: 너트 최대 오차 < %.1f mm, 기울기 < %.1f°" % (
        n, "정답 박스(oracle, 상한선)" if a.oracle else a.weights, a.tol_mm, a.tol_deg), ""]
    for g in ("all", "wheel", "hub"):
        S = [s for s in summ if s["group"] == g]
        if not S:
            continue
        L += ["## %s" % {"all": "전체", "wheel": "휠 (너트 포켓)", "hub": "허브 (스터드)"}[g], "",
              "| 조건 | 방식 | 너트 찾음 % | 정확 % | 중심 오차 중앙값 / 95% (mm) | 기울기 중앙값 (°) | 너트 최대 오차 중앙값 / 95% (mm) | 시간 (ms) |",
              "|---|---|---|---|---|---|---|---|"]
        for s in S:
            L.append("| %s | %s | %s | %s | %s / %s | %s | %s / %s | %s |" % (s["cond"], METHOD_LABEL[s["method"]], s["nuts_found_pct"], s["accurate_pct"],
                                                                         s["center_radial_med"], s["center_radial_p95"], s["tilt_med"], s["nut_max_med"], s["nut_max_p95"], s["ms_total_mean"]))
        L.append("")
    open(os.path.join(out_dir, "summary.md"), "w").write("\n".join(L))


def plots(rows, summ, conds, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    names = {x.name for x in font_manager.fontManager.ttflist}
    for f in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans KR", "Noto Sans CJK JP", "Noto Sans CJK SC", "UnDotum"):   # 한글 글꼴 (CJK 글꼴은 한글 포함)
        if f in names:
            plt.rcParams["font.family"] = f
            break
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#666666", "axes.labelcolor": "#191919",
                         "xtick.color": "#666666", "ytick.color": "#666666", "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
                         "axes.axisbelow": True, "axes.unicode_minus": False})
    M = VY.METHODS
    S = {(s["cond"], s["method"]): s for s in summ if s["group"] == "all"}
    x = np.arange(len(conds))
    bw = 0.26

    # 1) 성공률 (정확 성공: 너트 최대 오차 < 기준)
    fig, ax = plt.subplots(figsize=(1.6 * len(conds) + 3, 4.2))
    for j, m in enumerate(M):
        v = [S[(c, m)]["accurate_pct"] if (c, m) in S else 0 for c in conds]
        bars = ax.bar(x + (j - 1) * bw, v, bw - 0.02, color=METHOD_COLOR[m], label=METHOD_LABEL[m])
        for b, val in zip(bars, v):
            ax.text(b.get_x() + b.get_width() / 2, val + 1, "%.0f" % val, ha="center", va="bottom", fontsize=8, color="#191919")
    ax.set_xticks(x, conds)
    ax.set_ylim(0, 110)
    ax.set_ylabel("정확 성공률 (%)")
    ax.set_title("조건별 정확 성공률 (너트 위치 오차 기준)", loc="left", fontsize=12)
    ax.legend(frameon=False, ncol=3, loc="upper left", bbox_to_anchor=(0, -0.12))
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "success_rate.png"), dpi=150)
    plt.close(fig)

    # 2~4) 오차 분포 (성공한 것만, 조건별 상자그림)
    for key, fn, lab in (("nut_max_mm", "nut_error.png", "너트 최대 오차 (mm)"), ("center_radial_mm", "center_error.png", "중심 오차, 축에 수직 (mm)"),
                         ("tilt_deg", "tilt_error.png", "축 기울기 오차 (°)")):
        fig, ax = plt.subplots(figsize=(1.6 * len(conds) + 3, 4.2))
        allv = [abs(r[key]) for r in rows if r["nuts_found"] and r[key] is not None]
        top = 1.15 * float(np.percentile(allv, 98)) if allv else 1.0  # 극단값 몇 개 때문에 상자가 납작해지지 않게 (넘는 값은 위쪽 끝에 표시)
        n_clip = sum(1 for v in allv if v > top)
        for j, m in enumerate(M):
            data = [[min(abs(r[key]), top) for r in rows if r["cond"] == c and r["method"] == m and r["nuts_found"] and r[key] is not None] or [np.nan] for c in conds]
            bp = ax.boxplot(data, positions=x + (j - 1) * bw, widths=bw - 0.04, patch_artist=True, showfliers=True,
                            medianprops={"color": "#191919", "linewidth": 1.5}, whiskerprops={"color": METHOD_COLOR[m]}, capprops={"color": METHOD_COLOR[m]},
                            flierprops={"marker": "o", "markersize": 3, "markerfacecolor": METHOD_COLOR[m], "markeredgecolor": "none", "alpha": 0.6})
            for p in bp["boxes"]:
                p.set_facecolor(METHOD_COLOR[m])
                p.set_edgecolor("white")
                p.set_alpha(0.9)
            ax.plot([], [], "s", color=METHOD_COLOR[m], label=METHOD_LABEL[m])
        ax.set_xticks(x, conds)
        ax.set_ylabel(lab)
        ax.set_ylim(0, top * 1.03)
        ax.set_title(lab + " 분포 (검출 성공한 촬영만%s)" % (", 위쪽 끝 = %.1f 넘는 값 %d개" % (top, n_clip) if n_clip else ""), loc="left", fontsize=12)
        ax.legend(frameon=False, ncol=3, loc="upper left", bbox_to_anchor=(0, -0.12))
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, fn), dpi=150)
        plt.close(fig)

    # 5) 처리 시간 (clean 기준, YOLO 추론 + 기하 계산 쌓기)
    c0 = conds[0]
    fig, ax = plt.subplots(figsize=(6, 3.4))
    for j, m in enumerate(M):
        s = S.get((c0, m))
        if not s:
            continue
        y, geo = s["ms_yolo_mean"], s["ms_total_mean"] - s["ms_yolo_mean"]
        ax.barh(j, geo, color=METHOD_COLOR[m], height=0.55)
        if y > 0:
            ax.barh(j, y, left=geo + 0.01 * max(1, s["ms_total_mean"]), color=METHOD_COLOR[m], alpha=0.45, height=0.55, hatch="//", edgecolor="white")
        ax.text(s["ms_total_mean"] * 1.02 + 1, j, "%.0f ms" % s["ms_total_mean"], va="center", fontsize=9, color="#191919")
    ax.set_yticks(range(len(M)), [METHOD_LABEL[m] for m in M])
    ax.invert_yaxis()
    ax.set_xlabel("한 장 처리 시간 (ms), 빗금 = YOLO 추론")
    ax.set_title("처리 시간 (%s)" % c0, loc="left", fontsize=12)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "latency.png"), dpi=150)
    plt.close(fig)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", help="YOLO 가중치 (best.pt)")
    ap.add_argument("--oracle", action="store_true", help="YOLO 대신 정답 박스 (상한선)")
    ap.add_argument("--oracle-jitter", type=float, default=0.0, help="정답 박스에 줄 화소 잡음 (YOLO 박스 오차 흉내)")
    ap.add_argument("--split-json", default=os.path.join(here, "dataset", "split.json"))
    ap.add_argument("--split", default="test", choices=["test", "val", "train", "all"])
    ap.add_argument("--npz", action="append", help="split.json 대신 npz glob")
    ap.add_argument("--conditions", default="clean,noise1,dark,occlude")
    ap.add_argument("--tol-mm", type=float, default=3.0, help="정확 성공 기준: 너트 최대 오차 [mm]")
    ap.add_argument("--tol-deg", type=float, default=2.0, help="정확 성공 기준: 축 기울기 오차 [deg]")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=1280)
    ap.add_argument("--device", default=None, help="0 = GPU, cpu = CPU")
    ap.add_argument("--examples", type=int, default=6, help="조건마다 나란히 그림 장수")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(here, "results"))
    ap.add_argument("--name", default=None)
    a = ap.parse_args()
    if not a.oracle and not a.weights:
        ap.error("--weights 또는 --oracle 이 필요합니다")
    run(a)


if __name__ == "__main__":
    main()
