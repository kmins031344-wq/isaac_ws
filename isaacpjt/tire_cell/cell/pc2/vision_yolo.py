# -*- coding: utf-8 -*-
"""
[2] YOLO 버전 휠·너트·허브 검출. 출력 dict 는 vision_v14.detect_wheel / detect_hub 와 같은 형식 (카메라 좌표)
    -> vision_v14.compare(), vision_node.py 를 그대로 쓸 수 있음.

  A안 "yolo"   : YOLO 박스 + 최소 기하. 너트(lug/stud) 박스 중심 광선을 깊이로 맞춘 면과 교차 -> PCD 맞춤.
                 휠 반지름은 wheel 박스 크기로. RANSAC·허프·밝기 임계값을 쓰지 않음.
  B안 "hybrid" : YOLO 가 찾은 wheel/hub 박스 주변만 잘라서 기존 OpenCV 기하(detect_wheel/detect_hub)를 돌림.
                 강건성은 YOLO, mm 정밀도는 기존 RANSAC+PCD 맞춤.

  dets = [(cls, x1, y1, x2, y2, conf), ...]  화소. YoloDetector(weights).detect(rgb) 또는 OracleDetector(정답 박스: 상한선 확인용)

사용:
  import vision_yolo as VY
  yd = VY.YoloDetector("runs/detect/train/weights/best.pt")
  dets, ms = yd.detect(rgb)
  det = VY.detect("hybrid", rgb, depth, K, dets, hub=False)
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
sys.path.insert(0, HERE)
import yolo_common as YC  # noqa: E402
from yolo_common import VZ  # noqa: E402

METHODS = ("opencv", "yolo", "hybrid")


# ---------------------------------------------------------------- 검출기
class YoloDetector:
    def __init__(self, weights, conf=0.25, imgsz=1280, device=None):
        from ultralytics import YOLO
        self.model = YOLO(weights)
        self.conf, self.imgsz, self.device = conf, imgsz, device
        self.warm = False

    def detect(self, rgb):
        """-> (dets, ms). 첫 호출 전에 한 번 데움 (GPU 초기화 시간은 비교에서 뺌)"""
        if not self.warm:
            self.model.predict(rgb[..., ::-1].copy(), imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)
            self.warm = True
        t0 = time.perf_counter()
        r = self.model.predict(rgb[..., ::-1].copy(), imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)[0]   # ultralytics 는 BGR numpy 를 받음
        ms = 1000 * (time.perf_counter() - t0)
        b = r.boxes
        if b is None or len(b) == 0:
            return [], ms
        xyxy, cls, cf = b.xyxy.cpu().numpy(), b.cls.cpu().numpy().astype(int), b.conf.cpu().numpy()
        return [(int(c), *map(float, x), float(p)) for c, x, p in zip(cls, xyxy, cf)], ms


class OracleDetector:
    """정답 박스를 그대로 돌려줌 (YOLO 가 완벽할 때의 상한선 / YOLO 없이 파이프라인 시험용). 박스에 잡음을 줄 수 있음"""

    def __init__(self, jitter_px=0.0, seed=0):
        self.jitter, self.rng = float(jitter_px), np.random.default_rng(seed)

    def detect_shot(self, shot):
        t0 = time.perf_counter()
        out = []
        for c, x1, y1, x2, y2 in YC.gt_boxes(shot):
            j = self.rng.normal(0, self.jitter, 4) if self.jitter > 0 else np.zeros(4)
            out.append((c, x1 + j[0], y1 + j[1], x2 + j[2], y2 + j[3], 1.0))
        return out, 1000 * (time.perf_counter() - t0)


# ---------------------------------------------------------------- 기하 도우미
def _rays(u, v, K):
    u, v = np.atleast_1d(u).astype(float), np.atleast_1d(v).astype(float)
    return np.c_[(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))]


def _pts_in(depth, K, mask):
    vs, us = np.nonzero(mask)
    z = depth[vs, us]
    return _rays(us + 0.5, vs + 0.5, K) * z[:, None]


def _valid(depth, z_range=(0.25, 1.8)):
    return np.isfinite(depth) & (depth > z_range[0]) & (depth < z_range[1])


def _plane_ls(P, trim=True):
    """최소제곱 평면 (SVD) + 반복 잘라내기(잔차 > 3 MAD, 최대 6번: 가림 물체 점이 섞여도 면으로 수렴). n 은 카메라 쪽(-z).
    시작은 깊이 중앙값 근처 점만 (가림 물체처럼 크게 앞에 있는 점을 처음부터 덜 믿음). RANSAC 은 쓰지 않음"""
    if trim and len(P) > 30:
        z = P[:, 2]
        mz = np.median(z)
        Q = P[np.abs(z - mz) < max(3.0 * 1.4826 * np.median(np.abs(z - mz)), 0.01)]
        P = Q if len(Q) > 10 else P
    c = P.mean(axis=0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[2]
    for _ in range(6 if (trim and len(P) > 30) else 0):
        r = np.abs((P - c) @ n)
        keep = r < max(3.0 * 1.4826 * np.median(r), 0.0015)
        if keep.sum() <= 10 or keep.all():
            break
        P = P[keep]
        c = P.mean(axis=0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        n = vt[2]
    if n[2] > 0:
        n = -n
    return n, c


def _best(dets, cls):
    d = [x for x in dets if x[0] == YC.CLS[cls]]
    return max(d, key=lambda x: x[5]) if d else None


def _inside(d, box, grow=1.0):
    cx, cy = (d[1] + d[3]) / 2, (d[2] + d[4]) / 2
    bx, by, hw, hh = (box[1] + box[3]) / 2, (box[2] + box[4]) / 2, grow * (box[3] - box[1]) / 2, grow * (box[4] - box[2]) / 2
    return abs(cx - bx) <= hw and abs(cy - by) <= hh


def _ring_mask(shape, cx, cy, r_in, r_out):
    h, w = shape
    y0, y1, x0, x1 = max(int(cy - r_out), 0), min(int(cy + r_out) + 1, h), max(int(cx - r_out), 0), min(int(cx + r_out) + 1, w)
    m = np.zeros(shape, bool)
    vv, uu = np.mgrid[y0:y1, x0:x1]
    rr = np.hypot(uu + 0.5 - cx, vv + 0.5 - cy)
    m[y0:y1, x0:x1] = (rr >= r_in) & (rr <= r_out)
    return m


def _pcd_from_points(Pc, n, out):
    """면 위 3D 점(3~5개) -> PCD 모형 맞춤 결과를 out 에 넣음"""
    e1, e2 = VZ.plane_basis(n)
    c0 = Pc.mean(axis=0)
    q = np.c_[(Pc - c0) @ e1, (Pc - c0) @ e2]
    c2, a0, res, model = VZ.fit_pcd(q)
    center = c0 + c2[0] * e1 + c2[1] * e2
    out.update({"center": center, "nuts": np.array([c0 + m[0] * e1 + m[1] * e2 for m in model]), "angle": a0, "pcd_res": res, "n_used": len(Pc),
                "pcd_r": float(np.hypot(q[:, 0] - c2[0], q[:, 1] - c2[1]).mean()), "e1": e1, "e2": e2})
    return out


def _pcd_filter(Pc, n):
    """PCD 원에 안 맞는 점(오검출) 빼기: 5개 이상이면 3개 조합 RANSAC 대신 '중앙값 중심에서 반지름이 PCD ±12 mm' 만 남김"""
    if len(Pc) <= 3:
        return Pc
    e1, e2 = VZ.plane_basis(n)
    q = np.c_[Pc @ e1, Pc @ e2]
    cx, cy, _ = VZ.fit_circle_2d(q)
    keep = np.abs(np.hypot(q[:, 0] - cx, q[:, 1] - cy) - VZ.PCD_R) < 0.012
    return Pc[keep] if keep.sum() >= 3 else Pc


# ---------------------------------------------------------------- A안: YOLO + 최소 기하
def detect_wheel_yolo(rgb, depth, K, dets):
    valid = _valid(depth)
    wb = _best(dets, "wheel")
    lugs = [d for d in dets if d[0] == YC.CLS["lug"] and (wb is None or _inside(d, wb, 1.05))]
    lugs = sorted(lugs, key=lambda d: -d[5])[:6]
    if wb is None and len(lugs) < 3:
        return {"ok": False, "why": "yolo: no wheel box and %d lug boxes" % len(lugs), "n_blobs": len(lugs)}
    # 1) 면 (휠 중앙 면): 너트 박스 둘레 고리(박스 반지름의 1.25~2.0배)의 깊이 점 -> 최소제곱 평면
    ring = np.zeros(depth.shape, bool)
    for d in lugs:
        cx, cy, r = (d[1] + d[3]) / 2, (d[2] + d[4]) / 2, max(d[3] - d[1], d[4] - d[2]) / 2
        ring |= _ring_mask(depth.shape, cx, cy, 1.25 * r, 2.0 * r)
    ring &= valid
    src = "lug rings"
    if len(lugs) < 3 or ring.sum() < 150:                         # 너트가 부족하면 wheel 박스 안쪽 고리(림 부근)로 기울기만
        if wb is None:
            return {"ok": False, "why": "yolo: too few lugs and no wheel box", "n_blobs": len(lugs)}
        cx, cy, r = (wb[1] + wb[3]) / 2, (wb[2] + wb[4]) / 2, max(wb[3] - wb[1], wb[4] - wb[2]) / 2
        ring = _ring_mask(depth.shape, cx, cy, 0.80 * r, 0.95 * r) & valid
        src = "wheel ring"
    if ring.sum() < 100:
        return {"ok": False, "why": "yolo: no depth around boxes", "n_blobs": len(lugs)}
    P = _pts_in(depth, K, ring)
    if len(P) > 8000:
        P = P[np.random.default_rng(0).choice(len(P), 8000, replace=False)]
    n, c = _plane_ls(P)
    out = {"ok": True, "normal": n, "n_blobs": len(lugs), "plane_from": src, "rim_r": None, "nuts": None, "angle": None}
    # 2) 휠 반지름: wheel 박스 긴 변 / 2 -> m (원은 기울어도 긴 변이 지름)
    if wb is not None:
        cx, cy, r_px = (wb[1] + wb[3]) / 2, (wb[2] + wb[4]) / 2, max(wb[3] - wb[1], wb[4] - wb[2]) / 2
        ray = _rays(cx, cy, K)[0]
        pc = ray * ((c @ n) / (ray @ n))
        out["rim_r"] = float(r_px * pc[2] / K[0, 0])
        out["center"] = out["center_rim"] = pc
    # 3) 너트: 박스 중심 광선 ∩ 면 -> PCD 맞춤 (포켓 입구 원 중심 = 박스 중심, 비스듬해도 거의 같음)
    if len(lugs) >= 3 and src == "lug rings":
        cu = np.array([(d[1] + d[3]) / 2 for d in lugs])
        cv_ = np.array([(d[2] + d[4]) / 2 for d in lugs])
        R = _rays(cu, cv_, K)
        Pc = R * ((c @ n) / (R @ n))[:, None]
        Pc = _pcd_filter(Pc, n)
        _pcd_from_points(Pc, n, out)
        out.setdefault("center_rim", out["center"])
    elif "center" not in out:
        return {"ok": False, "why": "yolo: no center", "n_blobs": len(lugs)}
    else:
        out["why"] = "yolo: lugs %d" % len(lugs)
    return out


def detect_hub_yolo(rgb, depth, K, dets):
    valid = _valid(depth, (0.35, 1.6))
    hb = _best(dets, "hub")
    studs = [d for d in dets if d[0] == YC.CLS["stud"] and (hb is None or _inside(d, hb, 1.05))]
    studs = sorted(studs, key=lambda d: -d[5])[:6]
    if len(studs) < 3:
        return {"ok": False, "why": "yolo: stud boxes %d" % len(studs), "n_blobs": len(studs)}
    tips = []
    for d in studs:                                              # 박스 안에서 가장 가까운 30 % 점 = 스터드 끝면
        m = np.zeros(depth.shape, bool)
        x1, y1, x2, y2 = [int(round(v)) for v in d[1:5]]
        m[max(y1, 0):y2 + 1, max(x1, 0):x2 + 1] = True
        m &= valid
        if m.sum() < 4:
            continue
        P = _pts_in(depth, K, m)
        z = P[:, 2]
        tips.append(P[z <= np.percentile(z, 30)].mean(axis=0))
    if len(tips) < 3:
        return {"ok": False, "why": "yolo: no depth in stud boxes", "n_blobs": len(studs)}
    T = np.array(tips)
    n = None
    if hb is not None:                                           # 축: hub 박스 안 허브·디스크 면(스터드 박스 빼고)의 깊이 점 -> 최소제곱 평면
        hx, hy, hr = (hb[1] + hb[3]) / 2, (hb[2] + hb[4]) / 2, min(hb[3] - hb[1], hb[4] - hb[2]) / 2
        m = _ring_mask(depth.shape, hx, hy, 0.25 * hr, 0.85 * hr)     # 박스 안 원(허브 면)만: 모서리는 더 깊은 디스크라 섞으면 기울어짐
        for d in studs:
            cx, cy, r = (d[1] + d[3]) / 2, (d[2] + d[4]) / 2, 0.75 * max(d[3] - d[1], d[4] - d[2])
            m &= ~_ring_mask(depth.shape, cx, cy, 0.0, r)
        m &= valid
        if m.sum() > 300:
            P = _pts_in(depth, K, m)
            if len(P) > 8000:
                P = P[np.random.default_rng(0).choice(len(P), 8000, replace=False)]
            n, _ = _plane_ls(P)
    if n is None:
        if len(T) >= 4:
            n, _ = _plane_ls(T, trim=False)
        else:
            n = np.cross(T[1] - T[0], T[2] - T[0])
            n /= np.linalg.norm(n)
            n = -n if n[2] > 0 else n
    h = T @ n                                                    # 스터드 끝 높이가 다른 것(가림 물체를 끝으로 잘못 잡음)은 뺌
    keep = np.abs(h - np.median(h)) < 0.005
    if keep.sum() >= 3:
        T = T[keep]
    T = _pcd_filter(T, n)
    T = T - np.outer((T - T.mean(axis=0)) @ n, n)              # 끝점들을 한 평면으로
    out = {"ok": True, "normal": n, "rim_r": None, "n_blobs": len(studs)}
    _pcd_from_points(T, n, out)
    out["center_rim"] = out["center"]
    return out


# ---------------------------------------------------------------- B안: YOLO 영역 + 기존 OpenCV 기하
def _crop(rgb, depth, K, box, grow, with_origin=False):
    h, w = depth.shape
    cx, cy = (box[1] + box[3]) / 2, (box[2] + box[4]) / 2
    r = grow * max(box[3] - box[1], box[4] - box[2]) / 2
    x0, y0, x1, y1 = max(int(cx - r), 0), max(int(cy - r), 0), min(int(cx + r) + 1, w), min(int(cy + r) + 1, h)
    K2 = K.copy()
    K2[0, 2] -= x0
    K2[1, 2] -= y0
    out = (np.ascontiguousarray(rgb[y0:y1, x0:x1]), np.ascontiguousarray(depth[y0:y1, x0:x1]), K2)
    return out + ((x0, y0),) if with_origin else out


def detect_wheel_hybrid(rgb, depth, K, dets):
    wb = _best(dets, "wheel")
    if wb is None:
        return {"ok": False, "why": "hybrid: no wheel box"}
    r2, d2, K2 = _crop(rgb, depth, K, wb, 1.7)                  # 타이어(림 반지름 1.5배)까지 들어가게
    det = VZ.detect_wheel(r2, d2, K2)                            # 잘라도 K 의 주점만 옮기면 3D 좌표(카메라)는 그대로
    det["why"] = "hybrid: " + str(det.get("why"))
    return det


def detect_hub_hybrid(rgb, depth, K, dets):
    hb = _best(dets, "hub")
    if hb is None:
        studs = [d for d in dets if d[0] == YC.CLS["stud"]]
        if len(studs) < 3:
            return {"ok": False, "why": "hybrid: no hub box"}
        xs = np.array([[d[1], d[2], d[3], d[4]] for d in studs])
        hb = (YC.CLS["hub"], xs[:, 0].min(), xs[:, 1].min(), xs[:, 2].max(), xs[:, 3].max(), 1.0)
    r2, d2, K2, (x0, y0) = _crop(rgb, depth, K, hb, 2.2, with_origin=True)   # detect_hub 는 디스크 면(중심에서 70~140 mm)도 씀
    keep = _stud_keep(dets, d2.shape, x0, y0) if STUD_KEEP else None
    det = VZ.detect_hub(r2, d2, K2, keep=keep)
    det["why"] = "hybrid: " + str(det.get("why"))
    det["stud_keep"] = keep is not None
    return det


STUD_KEEP = True        # True: 스터드 후보를 YOLO 스터드 박스에 닿는 것만 (잡음 속 가짜 돌출 제거) | False: 예전 방식 (잘라낸 영역 전체)
STUD_PAD = 4            # 스터드 박스 여유 [화소]


def _stud_keep(dets, shape, x0, y0, pad=None):
    """YOLO 스터드 박스 -> 잘라낸 그림 좌표의 bool 마스크. 박스가 3개 미만이면 None (거르지 않음: PCD 맞춤에 3점 이상 필요)"""
    pad = STUD_PAD if pad is None else pad
    studs = [d for d in dets if d[0] == YC.CLS["stud"]]
    if len(studs) < 3:
        return None
    h, w = shape
    m = np.zeros((h, w), bool)
    for _, bx1, by1, bx2, by2, _c in studs:
        a, b = max(int(bx1 - x0 - pad), 0), max(int(by1 - y0 - pad), 0)
        c, d = min(int(bx2 - x0 + pad) + 1, w), min(int(by2 - y0 + pad) + 1, h)
        if c > a and d > b:
            m[b:d, a:c] = True
    return m if m.any() else None


# ---------------------------------------------------------------- 한 곳에서 부르기
def detect(method, rgb, depth, K, dets=None, hub=False):
    if method == "opencv":
        return VZ.detect_hub(rgb, depth, K) if hub else VZ.detect_wheel(rgb, depth, K)
    if method == "yolo":
        return detect_hub_yolo(rgb, depth, K, dets) if hub else detect_wheel_yolo(rgb, depth, K, dets)
    if method == "hybrid":
        return detect_hub_hybrid(rgb, depth, K, dets) if hub else detect_wheel_hybrid(rgb, depth, K, dets)
    raise ValueError(method)


def draw_det(rgb, K, det, gt_pts=None, title="", color=(0, 255, 0)):
    """검출 결과 그림: 초록 = 검출(림/PCD 원, 너트, 중심), 빨간 점 = 정답 너트"""
    import cv2
    im = rgb.copy()
    if det.get("ok"):
        n = det["normal"]
        r = det.get("rim_r") or VZ.PCD_R
        C = YC.circle_pts(np.asarray(det.get("center_rim", det["center"]), float), n, r, 120)
        cv2.polylines(im, [VZ.project(C, K).astype(np.int32)], True, color, 2)
        if det.get("nuts") is not None:
            for u, v in VZ.project(det["nuts"], K):
                cv2.circle(im, (int(u), int(v)), 9, color, 2)
        u, v = VZ.project(det["center"], K)[0]
        cv2.drawMarker(im, (int(u), int(v)), color, cv2.MARKER_CROSS, 22, 2)
    if gt_pts is not None:
        for u, v in VZ.project(gt_pts, K):
            cv2.circle(im, (int(u), int(v)), 3, (255, 0, 0), -1)
    if title:
        cv2.rectangle(im, (0, 0), (im.shape[1], 34), (0, 0, 0), -1)
        cv2.putText(im, title, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2, cv2.LINE_AA)
    return im
