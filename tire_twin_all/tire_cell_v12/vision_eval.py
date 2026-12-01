# -*- coding: utf-8 -*-
"""
저장된 촬영(logs/vision/*.npz)을 다시 돌려 비전 추정값과 TF 정답의 오차 표를 만든다. Isaac Sim 없이 실행:
  cd ~/isaacsim && ./python.sh ~/isaac_ws/tire_twin_all/tire_cell_v12/vision_eval.py            # 깊이 잡음 없이
  ... vision_eval.py --noise 1.0                                                                 # D455 깊이 잡음 모형(1 m 에서 2 mm) 넣고
  ... vision_eval.py --img                                                                       # 검출 결과를 그린 그림도 저장 (logs/vision/fig_*.jpg)
결과: logs/vision/vision_eval.csv
"""
import csv
import glob
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import vision_v12 as VZ  # noqa: E402

D = os.path.join(HERE, "logs", "vision")


def main(folder=D):
    noise = float(sys.argv[sys.argv.index("--noise") + 1]) if "--noise" in sys.argv else 0.0
    img = "--img" in sys.argv
    rows = []
    for f in sorted(glob.glob(os.path.join(folder, "*.npz"))):
        d = np.load(f)
        rgb, dep, K, T = d["rgb"], d["depth"].astype(np.float64), d["K"], d["T_wc"]
        gt = json.loads(str(d["gt"]))
        if noise:
            dep = VZ.add_depth_noise(np.where(np.isfinite(dep), dep, 0.0), np.random.default_rng(5), noise)
        nm = os.path.basename(f)[:-4]
        det = VZ.detect_wheel(rgb, dep, K)
        res = VZ.compare(det, T, gt)
        row = {"shot": nm, "ok": bool(res.get("ok") and res.get("nut_max_mm") is not None)}
        for k in ("center_radial_mm", "center_axial_mm", "tilt_deg", "nut_mean_mm", "nut_max_mm", "n_blobs"):
            row[k] = res.get(k)
        row["rim_inch"] = round(VZ.rim_inch(det["rim_r"]), 2) if det.get("ok") else None
        if det.get("ok") and "nominal_center" in gt:                        # 변수 시험: 계획(원래 TF) 위치에서 실제로 얼마나 벗어났는지와 그걸 비전이 맞힌 정도
            c_w = VZ.to_world(T, det["center"])[0]
            row["true_shift_mm"] = 1000 * float(np.linalg.norm(np.array(gt["center"]) - np.array(gt["nominal_center"])))
            row["est_shift_mm"] = 1000 * float(np.linalg.norm(c_w - np.array(gt["nominal_center"])))
            row.update({k: round(v, 2) for k, v in gt["pert"].items()})
            # 허브 회전각: 너트 한 개의 방향각(72도 주기) 오차
            if det.get("nuts") is not None:
                ax = np.array(gt["axis_out"])
                cg = np.array(gt["center"])

                def ang(P):
                    v = np.atleast_2d(P) - cg
                    v = v - np.outer(v @ ax, ax)
                    up = np.array([0, 0, 1.0]) - ax[2] * ax
                    up /= np.linalg.norm(up)
                    rt = np.cross(ax, up)
                    return np.degrees(np.arctan2(v @ up, v @ rt))
                a_gt = ang(np.array(gt["studs"]))
                a_dt = ang(VZ.to_world(T, det["nuts"]))
                dif = (a_dt[:, None] - a_gt[None, :] + 36.0) % 72.0 - 36.0
                row["spin_err_deg"] = float(np.abs(dif).min(axis=1).max())
        rows.append(row)
        print(nm, {k: (round(v, 2) if isinstance(v, float) else v) for k, v in row.items() if k != "shot"})
        if img and det.get("ok"):
            im = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
            e1, e2 = VZ.plane_basis(det["normal"])
            a = np.linspace(0, 2 * np.pi, 200)
            C = det["center_rim"][None] + det["rim_r"] * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
            cv2.polylines(im, [VZ.project(C, K).astype(np.int32)], True, (0, 255, 255), 2)
            if det.get("nuts") is not None:
                for u, v in VZ.project(det["nuts"], K):
                    cv2.circle(im, (int(u), int(v)), 9, (0, 0, 255), 2)
            u, v = VZ.project(det["center"], K)[0]
            cv2.drawMarker(im, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 26, 2)
            Tcw = np.linalg.inv(T)
            S = np.array(gt["studs"]) @ Tcw[:3, :3].T + Tcw[:3, 3]
            for u, v in VZ.project(S, K):
                cv2.circle(im, (int(u), int(v)), 3, (0, 255, 0), -1)
            cv2.imwrite(os.path.join(folder, "fig_%s.jpg" % nm), im, [cv2.IMWRITE_JPEG_QUALITY, 88])
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(folder, "vision_eval.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        wr = csv.DictWriter(fh, fieldnames=keys)
        wr.writeheader()
        wr.writerows(rows)
    good = [r for r in rows if r["ok"]]
    print("\n%d / %d shots detected (noise x%.1f)" % (len(good), len(rows), noise))
    for k in ("center_radial_mm", "center_axial_mm", "tilt_deg", "nut_max_mm", "spin_err_deg"):
        v = np.array([abs(r[k]) for r in good if r.get(k) is not None])
        if len(v):
            print("  %-18s mean %.2f  max %.2f  (n=%d)" % (k, v.mean(), v.max(), len(v)))
    return rows


if __name__ == "__main__":
    main()
