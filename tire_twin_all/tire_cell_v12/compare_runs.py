# -*- coding: utf-8 -*-
"""
Isaac Sim 실행 기록 2개 이상 비교 (RANSAC 적용 전 / 후, 또는 비전 끔 등). Isaac 없이 실행.

  python3 compare_runs.py runs/<적용 전 실행> runs/<적용 후 실행>
  python3 compare_runs.py --latest 2                  # 가장 최근 실행 2개

각 실행 폴더에서 읽는 것: summary.json (vision_fit, vision_control, depth_noise, car_offset, fails, seat_checks ...),
vision.csv (촬영별 오차), events.csv (정렬 결과·비전 보정량·정지·재개), v12_log.csv (시간별 휠 위치·추종 오차. 예전 기록은 v10_log.csv / log.csv)

정지 구분: 장착 확인 실패·집게 여유 부족처럼 셀이 '작업자 확인' 으로 멈춘 시각을 찾는다. 그 뒤에 작업자가 재생해서 진행된 값은
'정지 후 재개분' 으로 따로 표시한다 (실제 셀이라면 일어나지 않는 동작이므로 비교의 결론에는 쓰지 않음).

결과: results/run_compare_<시각>/ 에 summary.md, align.csv, figA~figE PNG
  figA 촬영별 비전 오차 (정답 TF 대비)
  figB 정렬 결과: 물리 시뮬레이션이 잰 실제 어긋남 (작업 순서대로)
  figC 비전 보정량: 촬영마다 로봇 목표를 얼마나 옮겼나
  figD 휠 움직임 x / y / z (시간) + 실행 간 차이, 정지 시각 표시
  figE 로봇 추종 오차 분포 (정지 전 구간)
"""
import argparse
import csv
import glob
import json
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e6e5e0", "#fcfcfb"
SLOTS = ["#2a78d6", "#eb6834", "#1baf7a"]           # 범주 순서 고정: 파랑, 주황, 청록
SHOTS = ["look_nuts", "look_wheel", "look_hub", "look_in", "look_changer", "look_bal", "look_seat", "look_tighten"]   # look_in: v12 반입 컨베이어 / look_changer·look_bal: v10 기록
SHOT_KO = {"look_nuts": "너트 풀기 전", "look_wheel": "휠 잡기 전", "look_hub": "허브 (휠 뺀 뒤)", "look_in": "반입 컨베이어 위", "look_changer": "탈착기 위",
           "look_bal": "밸런서 위", "look_seat": "장착 확인", "look_tighten": "조이기 직전"}
VISION_HDR = ["t", "car", "corner", "shot", "ok", "center_radial_mm", "center_axial_mm", "tilt_deg", "rim_r_err_mm", "nut_mean_mm", "nut_max_mm", "n_blobs", "why"]
AFTER = "정지 후 재개분"


# ----------------------------------------------------------------------------- 읽기
def label_of(s):
    if not s.get("vision_control", True):
        return "비전 보정 끔 (TF만)"
    fit = s.get("vision_fit") or "ransac"
    return "적용 전 (최소제곱)" if fit == "ls" else "적용 후 (RANSAC)"


def color_of(lbl, i):
    return {"적용 후 (RANSAC)": SLOTS[0], "적용 전 (최소제곱)": SLOTS[1], "비전 보정 끔 (TF만)": SLOTS[2]}.get(lbl.split(" · ")[0], SLOTS[i % 3])


def read_csv(p):
    if not os.path.exists(p):
        return []
    return list(csv.DictReader(open(p, encoding="utf-8-sig")))


def read_vision(p):
    """vision.csv: 열 이름 줄이 없거나(ROS 노드 답만 있던 기록) 중간에 끼어 있어도 읽음"""
    if not os.path.exists(p):
        return []
    rows = [r for r in csv.reader(open(p, encoding="utf-8-sig")) if r]
    if not rows:
        return []
    hdr = rows[0] if rows[0][0] == "t" else VISION_HDR
    return [dict(zip(hdr, r)) for r in rows if r[0] != "t"]


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def find_stop(s, ev):
    """셀이 작업자 확인으로 멈춘 첫 시각과 (있으면) 작업자가 다시 재생한 시각"""
    t_stop, why = None, ""
    for e in ev:
        if e.get("event") in ("seat_check", "clearance") and "stopped for the operator" in e.get("note", ""):
            t_stop, why = fnum(e["t"]), e["note"]
            break
    if t_stop is None:
        for f in s.get("fails") or []:
            if len(f) >= 3 and ("FAIL vision seat check" in str(f[2]) or "stopped for the operator" in str(f[2])):
                t_stop, why = float(f[0]), str(f[2])
                break
    t_res = None
    if t_stop is not None:
        t_res = next((fnum(e["t"]) for e in ev if e.get("event") == "resume" and (fnum(e["t"]) or 0) >= t_stop), None)
        if t_res is None and any((fnum(e["t"]) or 0) > t_stop + 1.0 for e in ev):
            t_res = "기록 없음 (그 뒤 이벤트 있음)"
    kind = "장착 확인 실패" if "seat" in why else "집게 여유 부족" if "clearance" in why else "작업자 확인 정지" if why else ""
    return t_stop, t_res, kind


def load_run(d):
    s = json.load(open(os.path.join(d, "summary.json"), encoding="utf-8"))
    vis = [r for r in read_vision(os.path.join(d, "vision.csv")) if r.get("car") == s.get("car")]
    seg, prev = [], None                                       # 예전 기록은 여러 실행이 이어 붙어 있음 -> 마지막 실행 구간만
    for r in vis:
        t = fnum(r["t"])
        if prev is not None and t is not None and t < prev - 30.0:     # 새 실행은 0 초 근처부터 다시 시작 (ROS 답 줄은 촬영 줄보다 몇 초 늦게 적힐 수 있어 작은 역전은 무시)
            seg = []
        seg.append(r)
        prev = t if t is not None else prev
    shots = {}
    for r in seg:                                              # ROS 노드 답(_ros)이 있으면 그것 = 실제로 보정에 쓴 값
        base = r["shot"].replace("_ros", "")                   # 단, 장착 확인(look_seat)은 언제나 PC1 안 계산값으로 판정함 -> 그 줄을 씀
        ros = r["shot"].endswith("_ros")
        if base not in shots or (ros != (base == "look_seat")):
            shots[base] = r
    ev = read_csv(os.path.join(d, "events.csv"))
    log = read_csv(os.path.join(d, "v12_log.csv")) or read_csv(os.path.join(d, "v10_log.csv")) or read_csv(os.path.join(d, "log.csv"))
    if "vision_control" not in s:                              # 예전 기록: 비전 보정(vision_ik) 기록이 하나도 없으면 보정을 끈 실행
        s["vision_control"] = any(e.get("event") == "vision_ik" for e in ev)
    t_stop, t_res, stop_kind = find_stop(s, ev)
    return {"dir": d, "name": os.path.basename(os.path.normpath(d)), "s": s, "shots": shots, "events": ev, "log": log, "label": label_of(s),
            "t_stop": t_stop, "t_resume": t_res, "stop_kind": stop_kind}


def after_stop(run, t):
    return run["t_stop"] is not None and t is not None and t > run["t_stop"] + 1e-6


NUM = r"(-?[\d.]+)"
PAT = {
    "nut_engage": (r"nut is %s mm off the socket axis" % NUM, ["소켓 축 어긋남"]),
    "grip": (r"wheel centre %s mm from gripper axis" % NUM, ["그리퍼 축 어긋남"]),
    "studs_off": (r"%s mm out, %s mm off axis" % (NUM, NUM), [None, "스터드 축 어긋남"]),
    "bal_on": (r"%s mm off axis, tilt %s deg" % (NUM, NUM), ["밸런서 축 어긋남", "밸런서 기울기"]),
    "studs_on": (r"%s mm off hub axis, tilt %s deg" % (NUM, NUM), ["허브 축 어긋남", "허브 기울기"]),
    "seated": (r"%s mm off axis, tilt %s deg, %s mm from hub face" % (NUM, NUM, NUM), ["허브 축 어긋남", "허브 기울기", "허브 면까지"]),
    "nut_seat": (r"%s mm from seat" % NUM, ["너트 자리까지"]),
    "clamp_on": (r"pulled it %s mm" % NUM, ["조인 뒤 허브 면 쪽 이동"]),
}
STEP_KO = {"nut_engage": "너트 풀기", "grip": "휠 잡기", "studs_off": "휠 빼기", "bal_on": "밸런서 끼우기", "studs_on": "휠 끼우기 시작",
           "seated": "휠 장착 완료", "nut_seat": "너트 조이기", "clamp_on": "체결 완료"}
GRIP_KO = ["휠 잡기 (차)", "휠 잡기 (탈착기)", "휠 잡기 (밸런서)"]          # v10 공정: 차 -> 탈착기 -> 밸런서
GRIP_KO_V12 = ["휠 잡기 (차)", "휠 잡기 (반입 컨베이어)"]                 # v12 공정: 차 -> 반입 컨베이어
ORDER = [("너트 풀기", "소켓 축 어긋남"), ("휠 잡기 (차)", "그리퍼 축 어긋남"), ("휠 빼기", "스터드 축 어긋남"), ("휠 잡기 (반입 컨베이어)", "그리퍼 축 어긋남"), ("휠 잡기 (탈착기)", "그리퍼 축 어긋남"),
         ("밸런서 끼우기", "밸런서 축 어긋남"), ("밸런서 끼우기", "밸런서 기울기"), ("휠 잡기 (밸런서)", "그리퍼 축 어긋남"),
         ("휠 끼우기 시작", "허브 축 어긋남"), ("휠 끼우기 시작", "허브 기울기"), ("휠 장착 완료", "허브 축 어긋남"), ("휠 장착 완료", "허브 기울기"),
         ("휠 장착 완료", "허브 면까지"), ("너트 조이기", "너트 자리까지"), ("체결 완료", "조인 뒤 허브 면 쪽 이동")]


def order_key(k):
    return ORDER.index(k[:2]) if k[:2] in ORDER else len(ORDER)


def align_rows(run):
    out, ng = [], 0
    grips = GRIP_KO_V12 if any(e.get("event") in ("look_in", "cv_out") for e in run["events"]) else GRIP_KO
    for e in run["events"]:
        k = e.get("event")
        if k not in PAT or e.get("side") not in ("L", None, ""):
            continue
        m = re.search(PAT[k][0], e.get("note", ""))
        if not m:
            continue
        step = STEP_KO[k]
        if k == "grip":
            step = grips[min(ng, len(grips) - 1)]
            ng += 1
        t = fnum(e["t"])
        for name, v in zip(PAT[k][1], m.groups()):
            if name is None:
                continue
            unit = "deg" if "기울기" in name else "mm"
            out.append({"run": run["label"], "t": t, "step": step, "metric": name, "value": abs(float(v)) if unit == "deg" or "어긋남" in name else float(v),
                        "unit": unit, "after_stop": after_stop(run, t)})
    return out


def vision_ik(run):
    out = []
    for e in run["events"]:
        if e.get("event") != "vision_ik":
            continue
        note = e.get("note", "")
        kind = re.search(r"\((look_\w+),", note)
        m = re.search(r"is %s mm from the planned position, axis tilted %s deg, hub turned %s deg" % (NUM, NUM, NUM), note)
        out.append({"t": fnum(e["t"]), "shot": kind.group(1) if kind else "?", "ok": m is not None,
                    "shift_mm": float(m.group(1)) if m else None, "tilt_deg": float(m.group(2)) if m else None, "spin_deg": float(m.group(3)) if m else None})
    return out


def shot_list(runs):
    """촬영 목록: vision.csv · 비전 보정(vision_ik) · 촬영 이벤트(look_*) 어디서든 나온 것, 작업 순서대로"""
    seen = set()
    for r in runs:
        seen |= set(r["shots"])
        seen |= {v["shot"] for v in vision_ik(r)}
        seen |= {e.get("event") for e in r["events"] if str(e.get("event", "")).startswith("look_")}
    return [s for s in SHOTS if s in seen] + sorted(x for x in seen if x not in SHOTS and x != "?")


# ----------------------------------------------------------------------------- 그래프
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


def _wide(vals):
    """값의 범위가 넓으면(가장 큰 값이 중간값의 20 배 넘음) 대칭 로그 눈금이 필요"""
    v = np.abs(np.array([x for x in vals if x is not None and np.isfinite(x)], float))
    v = v[v > 0]
    return len(v) > 1 and v.max() > 20 * max(np.median(v), 1e-3)


def _symlog(ax, axis="y", lin=1.0):
    (ax.set_yscale if axis == "y" else ax.set_xscale)("symlog", linthresh=lin, linscale=0.6)


def plots(out, runs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    _style(plt)
    cols = [color_of(r["label"], i) for i, r in enumerate(runs)]
    n = len(runs)
    w = 0.8 / n
    names = []
    shots = shot_list(runs)
    any_stop = any(r["t_stop"] is not None for r in runs)

    def save(fig, name):
        fig.savefig(os.path.join(out, name), dpi=150)
        plt.close(fig)
        names.append(name)

    def bars(ax, x, ys, col, aft, label):
        for xi, y, a in zip(x, ys, aft):
            if np.isfinite(y):
                ax.bar(xi, y, width=w * 0.92, color=col if not a else "none", edgecolor=col, hatch="///" if a else None, lw=1.2 if a else 0)
        ax.bar([np.nan], [np.nan], color=col, label=label)

    def stop_legend(ax):
        if any_stop:
            h, l_ = ax.get_legend_handles_labels()
            h.append(Patch(facecolor="none", edgecolor=INK2, hatch="///"))
            l_.append(AFTER + " (빗금)")
            ax.legend(h, l_, loc="upper left", fontsize=8.5)
        else:
            ax.legend(loc="upper left", fontsize=8.5)

    # figA 촬영별 비전 오차
    mets = [("center_radial_mm", "휠 중심 (축에 수직) [mm]"), ("center_axial_mm", "휠 중심 (축 방향) [mm]"), ("tilt_deg", "축 기울기 [°]"), ("nut_max_mm", "너트 위치 최대 [mm]")]
    fig, axs = plt.subplots(2, 2, figsize=(13, 7.6))
    for ax, (k, title) in zip(axs.ravel(), mets):
        allv = []
        for i, r in enumerate(runs):
            ys, aft, fails = [], [], []
            for j, sh in enumerate(shots):
                row = r["shots"].get(sh)
                v = fnum(row.get(k)) if row else None
                ok = row is not None and row.get("ok") == "True"
                ys.append(abs(v) if v is not None else np.nan)
                aft.append(row is not None and after_stop(r, fnum(row.get("t"))))
                if row is not None and (not ok or v is None):
                    fails.append(j)
                if v is not None:
                    allv.append(abs(v))
            x = np.arange(len(shots)) + (i - (n - 1) / 2) * w
            bars(ax, x, ys, cols[i], aft, r["label"])
            for j in fails:
                ax.annotate("실패", (x[j], 0), xytext=(0, 3), textcoords="offset points", ha="center", fontsize=8, color=cols[i], rotation=90)
            for j, sh in enumerate(shots):
                if sh not in r["shots"]:
                    ax.annotate("기록 없음", (x[j], 0), xytext=(0, 3), textcoords="offset points", ha="center", fontsize=7, color=INK2, rotation=90)
        if _wide(allv):
            _symlog(ax, "y", 0.1)
            title += "  (대칭 로그 눈금)"
        ax.set_xticks(range(len(shots)))
        ax.set_xticklabels([SHOT_KO.get(s, s) for s in shots], fontsize=8.5)
        ax.set_title(title)
    stop_legend(axs[0, 0])
    fig.suptitle("촬영별 비전 오차 (정답 TF 대비, 막대 = 절댓값)", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    save(fig, "figA_촬영별_비전오차.png")

    # figB 정렬 결과 (물리가 잰 실제 맞춤 정도), 작업 순서대로
    A = [a for r in runs for a in align_rows(r)]
    for unit, fname, ttl in (("mm", "figB_정렬결과_mm.png", "정렬 결과 (물리 시뮬레이션이 잰 실제 어긋남) [mm]"), ("deg", "figB2_정렬결과_기울기.png", "정렬 결과: 기울기 [°]")):
        keys = sorted({(a["step"], a["metric"]) for a in A if a["unit"] == unit}, key=lambda k: (order_key(k), k))
        if not keys:
            continue
        fig, ax = plt.subplots(figsize=(11.5, 0.6 * len(keys) + 1.9))
        vals = [a["value"] for a in A if a["unit"] == unit]
        for i, r in enumerate(runs):
            for y, (st, mt) in enumerate(keys):
                pts = [a for a in A if a["run"] == r["label"] and a["step"] == st and a["metric"] == mt]
                yy = y + (i - (n - 1) / 2) * 0.24
                if not pts:
                    ax.annotate("미수행", (0, yy), xytext=(4, 0), textcoords="offset points", va="center", fontsize=8, color=cols[i])
                    continue
                v = [a["value"] for a in pts]
                for a in pts:
                    ax.scatter([a["value"]], [yy], s=40, zorder=3, color=cols[i] if not a["after_stop"] else SURF, edgecolor=cols[i], lw=1.6)
                if len(v) > 1:
                    ax.plot([min(v), max(v)], [yy, yy], color=cols[i], lw=1, alpha=0.5)
        ax.set_yticks(range(len(keys)))
        ax.set_yticklabels(["%s · %s" % k for k in keys])
        ax.invert_yaxis()
        ax.axvline(0, color=INK2, lw=0.8)
        xl = "[%s]  (점 하나 = 한 번, 너트처럼 여러 번이면 선으로 범위)" % ("mm" if unit == "mm" else "°")
        if _wide(vals):
            _symlog(ax, "x", 1.0 if unit == "mm" else 0.1)
            xl += "  · 대칭 로그 눈금 (작은 값은 0 근처에서 고르게)"
        ax.set_xlabel(xl)
        h = [Line2D([], [], marker="o", ls="", color=c, markersize=7, label=r["label"]) for c, r in zip(cols, runs)]
        if any_stop:
            h.append(Line2D([], [], marker="o", ls="", markerfacecolor=SURF, markeredgecolor=INK2, markersize=7, label=AFTER + " (속 빈 점)"))
        ax.legend(handles=h, loc="lower right", fontsize=8.5)
        ax.set_title(ttl + "  · 작업 순서대로", loc="left")
        fig.tight_layout()
        save(fig, fname)

    # figC 비전 보정량 (촬영 목록 = 이벤트 기록 기준)
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.2))
    for ax, (k, title) in zip(axs, (("shift_mm", "계획 대비 휠 위치 차이 [mm]"), ("tilt_deg", "축 기울기 차이 [°]"), ("spin_deg", "허브 회전 차이 [°]"))):
        allv = []
        for i, r in enumerate(runs):
            V = {}
            for v in vision_ik(r):
                V.setdefault(v["shot"], v)
            ys = [abs(V[s][k]) if s in V and V[s]["ok"] else np.nan for s in shots]
            aft = [s in V and after_stop(r, V[s]["t"]) for s in shots]
            allv += [y for y in ys if np.isfinite(y)]
            x = np.arange(len(shots)) + (i - (n - 1) / 2) * w
            bars(ax, x, ys, cols[i], aft, r["label"])
            for j, s in enumerate(shots):
                if s in V and not V[s]["ok"]:
                    ax.annotate("실패", (x[j], 0), xytext=(0, 3), textcoords="offset points", ha="center", fontsize=8, color=cols[i], rotation=90)
        if _wide(allv):
            _symlog(ax, "y", 1.0)
            title += "\n(대칭 로그 눈금)"
        ax.set_xticks(range(len(shots)))
        ax.set_xticklabels([SHOT_KO.get(s, s) for s in shots], fontsize=8, rotation=30, ha="right")
        ax.set_title(title, fontsize=10.5)
    stop_legend(axs[0])
    fig.suptitle("비전 보정량: 촬영마다 로봇 목표를 계획에서 얼마나 옮겼나 (비전 보정 끔이면 0)", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
    fig.tight_layout()
    save(fig, "figC_비전보정량.png")

    # figD 휠 움직임 x / y / z
    logs = [(i, r) for i, r in enumerate(runs) if r["log"]]
    if logs:
        fig, axs = plt.subplots(4, 1, figsize=(13, 10.8), sharex=True)
        ref = None
        for i, r in logs:
            t = np.array([fnum(x["t"]) for x in r["log"]], float)
            P = np.array([[fnum(x["FL_x"]), fnum(x["FL_y"]), fnum(x["FL_z"])] for x in r["log"]], float)
            for a in range(3):
                axs[a].plot(t, 1000 * (P[:, a] - P[0, a]), color=cols[i], lw=2, label=r["label"])
            if r["t_stop"] is not None:
                for ax in axs:
                    ax.axvline(r["t_stop"], color=cols[i], lw=1.2, ls="--")
                axs[0].annotate("%s 셀 정지 t=%.0f s (%s)\n점선 오른쪽 = %s" % (r["label"].split(" (")[0], r["t_stop"], r["stop_kind"], AFTER), (r["t_stop"], 1.0),
                                xycoords=("data", "axes fraction"), xytext=(-6, -8), textcoords="offset points", ha="right", va="top", fontsize=8.5, color=cols[i])
            if ref is None:
                ref = (t, P, r["label"])
            else:
                for a, nm in enumerate("xyz"):
                    d = 1000 * (P[:, a] - np.interp(t, ref[0], ref[1][:, a]))
                    axs[3].plot(t, d, lw=1.5, color=["#6250d6", "#e87ba4", "#008300"][a], label="Δ%s" % nm)
        for a, nm in enumerate("xyz"):
            axs[a].set_ylabel("휠 %s 이동 [mm]" % nm)
        axs[3].set_ylabel("실행 간 차이 [mm]")
        axs[3].set_xlabel("시뮬레이션 시간 [s]")
        axs[0].legend(loc="upper left", fontsize=8.5)
        if len(logs) > 1:
            axs[3].legend(loc="upper left", fontsize=8.5, ncol=3)
            axs[3].set_title("%s − %s (같은 시각 기준)" % (logs[1][1]["label"], ref[2]), loc="left", fontsize=10)
            vv = []
            for ln in axs[3].get_lines():
                vv += list(np.abs(ln.get_ydata()))
            if _wide(vv):
                _symlog(axs[3], "y", 1.0)
        else:
            axs[3].set_title("실행 간 차이: 비교할 다른 실행에 휠 위치 기록(v12_log.csv)이 없음", loc="left", fontsize=10)
        fig.suptitle("휠(왼쪽 앞) 움직임: 처음 위치 기준 x / y / z (월드), 0.5 s 간격 · 점선 = 셀 정지 시각", color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
        fig.tight_layout()
        save(fig, "figD_휠움직임_xyz.png")

        # figE 추종 오차 분포 (정지 전 구간만)
        cols_e = [("W_L_rail_err_mm", "휠 로봇 레일 [mm]"), ("W_L_joint_err_deg", "휠 로봇 관절 [°]"), ("N_L_rail_err_mm", "너트 로봇 레일 [mm]"), ("N_L_joint_err_deg", "너트 로봇 관절 [°]")]
        fig, axs = plt.subplots(1, 4, figsize=(13, 4.1))
        for ax, (k, title) in zip(axs, cols_e):
            data = []
            for _, r in logs:
                v = [abs(fnum(x.get(k))) for x in r["log"] if fnum(x.get(k)) is not None and not after_stop(r, fnum(x["t"]))]
                data.append(v or [np.nan])
            bp = ax.boxplot(data, patch_artist=True, medianprops={"color": INK}, flierprops={"markersize": 3})
            for patch, (i, _) in zip(bp["boxes"], logs):
                patch.set_facecolor(cols[i])
                patch.set_alpha(0.6)
                patch.set_edgecolor(cols[i])
            ax.set_xticks(range(1, len(logs) + 1))
            ax.set_xticklabels([r["label"].split(" (")[0] for _, r in logs], fontsize=8.5)
            ax.set_title(title)
        fig.suptitle("로봇 추종 오차 분포 (목표 대비 실제, 0.5 s 간격%s)" % (", 셀 정지 전 구간만 · " + AFTER + " 제외" if any_stop else ""),
                     color=INK, fontsize=12, fontweight="bold", x=0.01, ha="left")
        fig.tight_layout()
        save(fig, "figE_추종오차.png")
    return names


# ----------------------------------------------------------------------------- 표
def write_md(path, runs, names):
    hdr = "| 항목 | " + " | ".join(r["label"] for r in runs) + " |"
    sep = "| --- |" + " --- |" * len(runs)
    L = ["# Isaac 실행 비교", "", "만든 시각: %s" % time.strftime("%Y-%m-%d %H:%M"), "", hdr, sep]

    def stop_txt(r):
        return "-" if r["t_stop"] is None else "%.1f s (%s)" % (r["t_stop"], r["stop_kind"])

    def res_txt(r):
        if r["t_stop"] is None:
            return "-"
        return "재개 안 함" if r["t_resume"] is None else ("%.1f s" % r["t_resume"] if isinstance(r["t_resume"], float) else r["t_resume"])

    def split(r, items, ti):
        if not items:
            return "0"
        if r["t_stop"] is None:
            return str(len(items))
        a = sum(1 for x in items if after_stop(r, fnum(x[ti])))
        return "%d (정지 전 %d / 정지 후 %d)" % (len(items), len(items) - a, a)

    def pstop_txt(r):
        n_ = r["s"].get("n_pstops") or 0
        ps = r["s"].get("protective_stops") or []
        if not n_:
            return "0"
        first = min((fnum(p[0]) for p in ps if fnum(p[0]) is not None), default=None)
        t = "%d%s" % (n_, " (기록 상한)" if n_ >= 200 else "")
        if first is not None:
            t += ", 처음 %.1f s%s" % (first, " = 정지 후" if after_stop(r, first) else "")
        return t

    rows = [("실행 폴더", lambda r: r["name"]), ("차종", lambda r: r["s"].get("car")), ("맞춤 방식", lambda r: r["s"].get("vision_fit", "ransac (기록 없음)")),
            ("비전 보정", lambda r: "켬" if r["s"].get("vision_control", True) else "끔"), ("깊이 잡음 배수", lambda r: r["s"].get("depth_noise", 0)),
            ("차 위치 오프셋 [m, m, deg]", lambda r: r["s"].get("car_offset")),
            ("**셀 정지 (작업자 확인)**", stop_txt), ("작업자 재개", res_txt),
            ("실패 수", lambda r: split(r, r["s"].get("fails") or [], 0)),
            ("장착 확인", lambda r: ", ".join("통과" if c.get("ok") else "실패" for c in (r["s"].get("seat_checks") or [])) or "-"),
            ("보호 정지 (예정 밖 접촉 300 N 초과)", pstop_txt), ("예정 밖 접촉 쌍", lambda r: split(r, r["s"].get("unexpected") or [], 3)),
            ("시뮬레이션 시간 [s]", lambda r: r["s"].get("t_sim")), ("실제 걸린 시간 [s]", lambda r: r["s"].get("wall_s"))]
    for name, f in rows:
        L.append("| %s | %s |" % (name, " | ".join(str(f(r)) for r in runs)))
    if any(r["t_stop"] is not None for r in runs):
        L += ["", "> 셀 정지 = 장착 확인 실패처럼 셀이 스스로 멈춘 시각. 그 뒤 작업자가 재생해서 진행된 값은 **%s** 으로 따로 표시함 (실제 셀이라면 일어나지 않는 동작이라 결론에 쓰지 않음)." % AFTER]
    L += ["", "## 촬영별 비전 오차 (중심 수직 / 축 방향 / 기울기 / 너트 최대)", "", hdr.replace("항목", "촬영"), sep]
    for sh in shot_list(runs):
        cells = []
        for r in runs:
            x = r["shots"].get(sh)
            if x is None:
                cells.append("촬영 기록 없음")
                continue
            tag = " · " + AFTER if after_stop(r, fnum(x.get("t"))) else ""
            if x.get("ok") != "True" or not x.get("nut_max_mm"):
                cells.append("실패 (%s)%s" % ((x.get("why") or "")[:30], tag))
            else:
                cells.append("%.2f / %.2f mm / %.2f° / %.2f mm%s" % (tuple(abs(fnum(x[k]) or 0) for k in ("center_radial_mm", "center_axial_mm", "tilt_deg", "nut_max_mm")) + (tag,)))
        L.append("| %s | %s |" % (SHOT_KO.get(sh, sh), " | ".join(cells)))
    L += ["", "## 정렬 결과 (물리가 잰 값, 작업 순서대로)", "", hdr.replace("항목", "단계 · 항목"), sep]
    A = {r["label"]: align_rows(r) for r in runs}
    keys = sorted({(a["step"], a["metric"], a["unit"]) for r in runs for a in A[r["label"]]}, key=lambda k: (order_key(k), k))
    for st, mt, u in keys:
        cells = []
        for r in runs:
            pts = [a for a in A[r["label"]] if a["step"] == st and a["metric"] == mt]
            if not pts:
                cells.append("미수행" + (" (셀 정지)" if r["t_stop"] is not None else ""))
                continue
            v = [a["value"] for a in pts]
            txt = "%.2f" % v[0] if len(v) == 1 else "평균 %.2f, 최대 %.2f" % (np.mean(v), np.max(np.abs(v)))
            if any(a["after_stop"] for a in pts):
                txt += " · " + AFTER
            cells.append(txt)
        L.append("| %s · %s [%s] | %s |" % (st, mt, "°" if u == "deg" else "mm", " | ".join(cells)))
    L += ["", "그래프: " + ", ".join(names)]
    open(path, "w", encoding="utf-8").write("\n".join(L) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="*", help="runs/<실행> 폴더 (2개 이상)")
    ap.add_argument("--latest", type=int, default=0, help="runs/ 에서 가장 최근 N 개")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    dirs = list(a.runs)
    if a.latest:
        dirs += sorted(glob.glob(os.path.join(HERE, "runs", "*/")))[-a.latest:]
    dirs = [d for d in dirs if os.path.exists(os.path.join(d, "summary.json"))]
    if len(dirs) < 1:
        sys.exit("비교할 실행 폴더가 없습니다 (summary.json 이 있는 runs/<실행> 폴더를 주세요)")
    runs = [load_run(d) for d in dirs]
    seen = {}
    for r in runs:                                             # 같은 이름이면 폴더 이름을 붙여 구분
        seen[r["label"]] = seen.get(r["label"], 0) + 1
    for r in runs:
        if seen[r["label"]] > 1:
            r["label"] = "%s · %s" % (r["label"], r["name"][9:15])
    cars = {r["s"].get("car") for r in runs}
    if len(cars) > 1:
        print("주의: 차종이 다릅니다 %s -> 같은 차로 비교해야 공정합니다" % cars)
    out = a.out or os.path.join(HERE, "results", "run_compare_" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    rows = [x for r in runs for x in align_rows(r)]
    if rows:
        with open(os.path.join(out, "align.csv"), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
            wr.writeheader()
            wr.writerows(rows)
    names = plots(out, runs)
    write_md(os.path.join(out, "summary.md"), runs, names)
    print(open(os.path.join(out, "summary.md"), encoding="utf-8").read())
    print("->", out)


if __name__ == "__main__":
    main()
