# -*- coding: utf-8 -*-
"""
실행 기록: Play 할 때마다 runs/<날짜_시각>_<차종>/ 폴더를 만들어
  summary.json, events.csv, vision.csv, contacts.csv   (실행 결과)
  critical_path.csv, critical_path.txt                 (전체 시간을 정하는 단계들)
  photos/NNN_t0123_<이벤트>.png                         (주요 순간의 화면)
  photos/vision_<촬영>_<바퀴>.jpg                       (카메라 그림 + 검출 결과: 초록 = 비전, 빨강 점 = 정답)
을 남긴다.
"""
import csv
import glob
import json
import os
import sys
import shutil
import time

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
PHOTO_EVENTS = ("scan_start", "nut_engage", "head_set", "change_start", "bal_push", "bal_off", "ungrip", "look_nuts", "look_tighten", "look_wheel", "look_hub", "look_changer", "look_bal", "look_in", "look_seat", "scan_end", "grip", "studs_off", "rest", "bal_on", "bal_spin_start", "studs_on", "seated", "nut_seat", "clamp_on")


def critical_path(steps_csv):
    """계획의 단계 기록(누가, 무엇을, 시작, 끝)에서 끝에서부터 거슬러 올라가며 '바로 앞에서 끝난 단계'를 이어 붙임 -> 전체 시간을 정하는 사슬"""
    S = []
    for r in csv.DictReader(open(steps_csv, encoding="utf-8-sig")):
        t0, t1 = float(r["t_start"]), float(r["t_end"])
        if t1 - t0 > 0.01:
            S.append((r["actor"], r["step"], t0, t1))
    if not S:
        return []
    cur = max(S, key=lambda s: s[3])
    path = []
    while True:
        path.append(cur)
        t = cur[2]
        if t < 0.6:
            break
        c = [s for s in S if abs(s[3] - t) < 0.06 and s is not cur]
        if not c:
            c = [s for s in S if s[3] <= t + 0.06 and s is not cur]
            if not c:
                break
            c = [max(c, key=lambda s: s[3])]
        same = [s for s in c if s[0] == cur[0]]
        cur = (same or c)[0]
    return path[::-1]


def start(ctl):
    d = os.path.join(HERE, "runs", "%s_%s" % (time.strftime("%Y%m%d_%H%M%S"), ctl.car_key))
    os.makedirs(os.path.join(d, "photos"), exist_ok=True)
    ctl.run_dir, ctl.photo_n = d, 0
    p = os.path.join(HERE, "v14_vision.csv")                      # 비전 오차표는 실행마다 새로 (예전 실행 줄이 섞이지 않게)
    if os.path.exists(p) and getattr(ctl, "t", 0.0) < 5.0:
        os.remove(p)
    return d


def photo(ctl, name):
    """주요 순간 사진. ctl.photos: "viewport"(기본, 뷰포트만) | "all"(뷰포트 + PC 전체 화면 + 로봇 카메라 2대) | False(안 찍음)"""
    d = getattr(ctl, "run_dir", None)
    mode = getattr(ctl, "photos", "viewport")
    if not d or not mode:
        return
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    ctl.photo_n += 1
    capture_viewport_to_file(get_active_viewport(), os.path.join(d, "photos", "%03d_t%04d_%s.png" % (ctl.photo_n, int(ctl.t), name)))
    if mode != "all":
        return
    if name.split("_FL")[0].split("_FR")[0].split("_RL")[0].split("_RR")[0].rstrip("_") in SCREEN_EVENTS:
        try:
            screen(ctl, name)
        except Exception as e:  # noqa: BLE001
            print("[run_record] screen capture skipped:", e)
    try:
        robot_cams(ctl, name)
    except Exception as e:  # noqa: BLE001
        print("[run_record] robot camera photo skipped:", e)


def console(ctl, line):
    """터미널에 찍히는 이벤트 줄을 그대로 console.txt 에 남김 (명령어창 화면 대신)"""
    d = getattr(ctl, "run_dir", None)
    if d:
        with open(os.path.join(d, "console.txt"), "a", encoding="utf-8") as fh:
            fh.write("[cell_v14] " + line + "\n")


def robot_cams(ctl, name):
    """두 로봇 카메라(D455)의 지금 그림도 같이 저장. 실시간 송출로 이미 열려 있는 카메라만 찍는다
    (여기서 새로 열면 렌더 제품이 남아 매 프레임 렌더링되므로 열지 않음)"""
    d = getattr(ctl, "run_dir", None)
    if not d:
        return
    import cv2
    import vision_capture as VC
    for camn, (path, res) in list((ctl.__dict__.get("_s_open") or {}).items()):
        rgb = VC.grab_rgb(path, res)
        if rgb is not None:
            cv2.imwrite(os.path.join(d, "photos", "%03d_t%04d_%s_cam_%s.jpg" % (ctl.photo_n, int(ctl.t), name, camn)), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 85])


SCREEN_EVENTS = ("scan_end", "look_nuts", "look_tighten", "look_wheel", "look_hub", "look_changer", "look_bal", "look_in", "look_seat", "grip", "seated", "clamp_on")


def screen(ctl, name):
    """PC 전체 화면(명령어창·rqt·Isaac 창 포함)을 그대로 캡처"""
    d = getattr(ctl, "run_dir", None)
    if not d:
        return
    from PIL import ImageGrab
    os.makedirs(os.path.join(d, "screens"), exist_ok=True)
    ImageGrab.grab().convert("RGB").save(os.path.join(d, "screens", "%03d_t%04d_%s.jpg" % (ctl.photo_n, int(ctl.t), name)), quality=82)


def vision_photo(ctl, kind, c, rgb, K, T_wc, det, gt):
    d = getattr(ctl, "run_dir", None)
    if not d:
        return
    import cv2
    import vision_v14 as VZ
    im = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
    G = (0, 255, 0)
    if det.get("ok"):
        e1, e2 = VZ.plane_basis(det["normal"])
        a = np.linspace(0, 2 * np.pi, 200)
        C = det["center_rim"][None] + (det.get("rim_r") or VZ.PCD_R) * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
        cv2.polylines(im, [VZ.project(C, K).astype(np.int32)], True, G, 2)
        if det.get("nuts") is not None:
            for u, v in VZ.project(det["nuts"], K):
                cv2.circle(im, (int(u), int(v)), 10, G, 2)
            u, v = VZ.project(det["center"], K)[0]
            cv2.drawMarker(im, (int(u), int(v)), G, cv2.MARKER_CROSS, 26, 2)
    Tcw = np.linalg.inv(T_wc)
    S = np.array(gt["studs"]) @ Tcw[:3, :3].T + Tcw[:3, 3]
    for u, v in VZ.project(S, K):
        cv2.circle(im, (int(u), int(v)), 3, (0, 0, 255), -1)
    cv2.imwrite(os.path.join(d, "photos", "vision_%s_%s_t%04d.jpg" % (kind, c, int(ctl.t))), im, [cv2.IMWRITE_JPEG_QUALITY, 88])


def finish(ctl, partial):
    d = getattr(ctl, "run_dir", None)
    if not d:
        return
    if getattr(ctl, "photos", "viewport") == "all":
        try:
            screen(ctl, "end")
        except Exception as e:  # noqa: BLE001
            print("[run_record] screen capture skipped:", e)
    for f in ("v14_summary.json", "v14_events.csv", "v14_vision.csv", "v14_contacts.csv", "v14_log.csv"):     # v14_log.csv = 휠 위치·관절 추종 오차 (시간별)
        p = os.path.join(HERE, f)
        if os.path.exists(p):
            shutil.copy(p, os.path.join(d, f if f == "v14_log.csv" else f.replace("v14_", "")))     # 휠 위치·추종 오차 기록은 이름 그대로 (README·compare_runs 와 같게)
    rows = []
    for side in ctl.sides:
        g = glob.glob(os.path.join(HERE, "plans", "%s_%dw_steps_%s.csv" % (ctl.car_key, ctl.n_wheels, side)))
        if g:
            rows += [(side,) + r for r in critical_path(g[0])]
    if rows:
        with open(os.path.join(d, "critical_path.csv"), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.writer(fh)
            wr.writerow(["side", "actor", "step", "t_start", "t_end", "duration"])
            for s, a, st, t0, t1 in rows:
                wr.writerow([s, a, st, round(t0, 2), round(t1, 2), round(t1 - t0, 2)])
        tot, grp = {}, []
        for s, a, st, t0, t1 in rows:
            tot[a] = tot.get(a, 0.0) + (t1 - t0)
            if grp and grp[-1][0] == a:
                grp[-1][2] = t1
            else:
                grp.append([a, t0, t1, st])
        with open(os.path.join(d, "critical_path.txt"), "w", encoding="utf-8") as fh:
            fh.write("%s, %d wheels, plan end %.1f s%s\n\n" % (ctl.car_key, ctl.n_wheels, rows[-1][4], " (run stopped early)" if partial else ""))
            for a, t0, t1, st in grp:
                fh.write("%-12s %6.1f -> %6.1f  %6.1f s   %s ...\n" % (a, t0, t1, t1 - t0, st))
            fh.write("\ntime on the critical path by actor [s]: %s\n" % json.dumps({k: round(v, 1) for k, v in tot.items()}, ensure_ascii=False))
