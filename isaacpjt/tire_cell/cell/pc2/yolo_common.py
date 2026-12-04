# -*- coding: utf-8 -*-
"""
YOLO 비교용 공통 함수: 촬영 npz 읽기, 정답(gt)을 카메라 그림 위로 투영, 박스 만들기.

npz 형식 (cell_v14.save_shot_async 와 collect_yolo_data.py 가 같은 형식으로 저장):
  rgb (H,W,3 uint8), depth (H,W float32, m), K (3x3), T_wc (카메라 OpenCV축 -> 월드 4x4),
  gt (JSON 문자열: center, axis_out, studs[5x3], rim_r), meta (JSON, 선택: car, corner, kind, ...)
"""
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
CELL = HERE
if CELL not in sys.path:
    sys.path.insert(0, CELL)
import vision_v14 as VZ  # noqa: E402

CARS = ["avante_cn7", "k5_dl3", "grandeur_gn7", "k9_rj"]
CLASSES = ["wheel", "lug", "hub", "stud"]          # wheel = 림 플랜지 원, lug = 너트 포켓(너트 자리), hub = 휠 뺀 허브의 PCD 영역, stud = 스터드 끝
CLS = {n: i for i, n in enumerate(CLASSES)}
RIM_FLANGE = 0.0062                                # 림 플랜지 반지름 = 호칭 반지름 + 6.2 mm (vision_v14.rim_inch 와 같은 값)
LUG_BOX_R = VZ.POCKET_R                            # 너트 포켓 입구 반지름 17 mm
STUD_BOX_R = 0.010                                 # 스터드(지름 12 mm) 끝 + 여유
HUB_BOX_R = VZ.PCD_R + 0.035                       # PCD 원 + 스터드 바깥 여유

DEFAULT_GLOBS = [os.path.join(CELL, "logs", "vision", "*.npz"), os.path.join(CELL, "logs", "yolo_collect", "*.npz")]


def find_npz(globs=None):
    out = []
    for g in (globs or DEFAULT_GLOBS):
        out += sorted(glob.glob(g))
    return out


def parse_name(path):
    """파일 이름에서 (차종, 바퀴, 촬영종류). run_<car>_<corner>_<kind>.npz | <car>_<corner>_<wheel|hub>_<n>.npz"""
    b = os.path.basename(path)
    car = next((c for c in CARS if c in b), "unknown")
    m = re.search(r"_(FL|FR|RL|RR)_", b)
    corner = m.group(1) if m else "-"
    kind = "look_hub" if ("look_hub" in b or "_hub_" in b) else "look_wheel"
    km = re.search(r"_(look_[a-z]+)", b)
    if km:
        kind = km.group(1)
    return car, corner, kind


def load_shot(path):
    z = np.load(path, allow_pickle=False)
    gt = json.loads(str(z["gt"]))
    meta = json.loads(str(z["meta"])) if "meta" in z.files else {}
    car, corner, kind = parse_name(path)
    meta.setdefault("car", car)
    meta.setdefault("corner", corner)
    meta.setdefault("kind", kind)
    for k in ("center", "axis_out", "studs"):
        gt[k] = np.array(gt[k], float)
    return {"path": path, "name": os.path.splitext(os.path.basename(path))[0], "rgb": np.ascontiguousarray(z["rgb"][..., :3]).astype(np.uint8),
            "depth": np.array(z["depth"], np.float64), "K": np.array(z["K"], float), "T_wc": np.array(z["T_wc"], float), "gt": gt, "meta": meta,
            "is_hub": meta["kind"] == "look_hub"}


def gt_in_camera(shot):
    """정답을 카메라 좌표로: (중심, 카메라 쪽을 보는 축 n, 면 위로 옮긴 너트/스터드 5점)"""
    T_cw = np.linalg.inv(shot["T_wc"])
    gt = shot["gt"]
    c = T_cw[:3, :3] @ gt["center"] + T_cw[:3, 3]
    n = T_cw[:3, :3] @ gt["axis_out"]
    n = n / np.linalg.norm(n)
    if n[2] > 0:
        n = -n
    S = gt["studs"] @ T_cw[:3, :3].T + T_cw[:3, 3]
    S = S - np.outer((S - c) @ n, n)                 # 중앙 면(허브면 = 스터드 끝 평면) 위로
    return c, n, S


def circle_pts(c, n, r, k=48):
    e1, e2 = VZ.plane_basis(n)
    a = np.linspace(0, 2 * np.pi, k, endpoint=False)
    return c[None] + r * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)


def circle_box(c, n, r, K):
    """3D 원을 투영한 외접 박스 (x1, y1, x2, y2) 화소"""
    uv = VZ.project(circle_pts(c, n, r), K)
    return np.array([uv[:, 0].min(), uv[:, 1].min(), uv[:, 0].max(), uv[:, 1].max()])


def occluded_frac(c, n, r, K, depth, tol=0.02):
    """원 둘레·중심 점 중 깊이 그림에서 앞에 다른 물체가 있는(가려진) 비율. 그림 밖 점도 가려진 것으로 셈"""
    P = np.vstack([c[None], circle_pts(c, n, 0.6 * r, 12)])
    uv = VZ.project(P, K)
    h, w = depth.shape
    bad = 0
    for (u, v), p in zip(uv, P):
        iu, iv = int(u), int(v)
        if not (0 <= iu < w and 0 <= iv < h):
            bad += 1
            continue
        d = depth[iv, iu]
        if np.isfinite(d) and 0 < d < p[2] - tol:
            bad += 1
    return bad / float(len(P))


def gt_boxes(shot, min_vis=0.5):
    """정답 박스 목록 [(cls, x1, y1, x2, y2)] (화소, 그림 안으로 자름). 반쯤 넘게 가려지거나 그림 밖이면 뺌"""
    K, dep = shot["K"], shot["depth"]
    h, w = dep.shape
    c, n, S = gt_in_camera(shot)
    out = []

    def add(cls, b, need_inside=0.6):
        x1, y1, x2, y2 = b
        area = max((x2 - x1) * (y2 - y1), 1e-6)
        cb = np.array([max(x1, 0), max(y1, 0), min(x2, w - 1), min(y2, h - 1)])
        if cb[2] <= cb[0] or cb[3] <= cb[1]:
            return
        if (cb[2] - cb[0]) * (cb[3] - cb[1]) / area < need_inside:
            return
        out.append((CLS[cls], *cb.tolist()))

    if c[2] <= 0.05:
        return out
    if shot["is_hub"]:
        add("hub", circle_box(c, n, HUB_BOX_R, K))
        for s in S:
            if occluded_frac(s, n, STUD_BOX_R, K, dep, tol=0.015) <= 1 - min_vis:
                add("stud", circle_box(s, n, STUD_BOX_R, K), 0.8)
    else:
        rim_r = float(shot["gt"].get("rim_r") or 0.22) + RIM_FLANGE
        add("wheel", circle_box(c, n, rim_r, K))
        for s in S:
            if occluded_frac(s, n, LUG_BOX_R, K, dep) <= 1 - min_vis:
                add("lug", circle_box(s, n, LUG_BOX_R, K), 0.8)
    return out


def to_yolo_lines(boxes, w, h):
    return ["%d %.6f %.6f %.6f %.6f" % (c, (x1 + x2) / 2 / w, (y1 + y2) / 2 / h, (x2 - x1) / w, (y2 - y1) / h) for c, x1, y1, x2, y2 in boxes]


def draw_boxes(im_rgb, boxes, color=(0, 255, 0), thick=2, names=True):
    import cv2
    im = im_rgb.copy()
    for b in boxes:
        c, x1, y1, x2, y2 = b[:5]
        cv2.rectangle(im, (int(x1), int(y1)), (int(x2), int(y2)), color, thick)
        if names:
            t = CLASSES[int(c)] + ("" if len(b) < 6 else " %.2f" % b[5])
            cv2.putText(im, t, (int(x1), max(int(y1) - 4, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return im
