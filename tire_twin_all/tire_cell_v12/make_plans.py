# -*- coding: utf-8 -*-
"""
모든 차량 x 시나리오(앞바퀴 2개, 휠 4개)의 계획을 만들어 plans/ 에 저장한다 (병렬).
  python3 make_plans.py            -> plans/<차>_<2|4>w.npz, plans/<차>_<2|4>w_steps.csv, plans/summary.json
"""
import csv
import json
import os
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, os.environ.get("PLANS_DIR", "plans"))


def job(args):
    car, nw = args
    import numpy as np
    sys.path.insert(0, HERE)
    import plan_v12 as P
    import v12_layout as L
    arm, nar = P.load_wheel_arm(), P.load_nut_arm()
    info = L.car_info(car)
    data, summ = {}, {}
    for side in L.ACTIVE_SIDES:
        pl = P.plan_side(info, side, nw, arm, nar, verbose=True)
        for k, v in pl["arrays"].items():
            data["%s_%s" % (side, k)] = v
        meta = {k: pl[k] for k in ("side", "back", "car", "n_wheels", "marks", "park_r", "park_n", "jaw_app", "jaw_close", "half_w", "margin_w", "margin_n", "rest_z", "bal")}
        meta["pegs"] = [[list(map(float, p)) for p in row] for row in pl["pegs"]]
        meta["seat_local"] = {k: list(map(float, v)) for k, v in pl["seat_local"].items()}
        meta["n_tuck"] = list(map(float, pl["n_tuck"]))
        meta["q_trav"] = list(map(float, pl["q_trav"]))
        meta["q_home"] = list(map(float, pl["q_home"]))
        meta["n_home"] = list(map(float, pl["n_home"]))
        meta["events"] = pl["events"]
        meta["checks"] = {k: (float(v) if isinstance(v, (int, float, np.floating)) else str(v)) for k, v in pl["checks"].items()}
        data["%s_meta" % side] = np.array(json.dumps(meta, default=float))
        with open(os.path.join(OUT, "%s_%dw_steps_%s.csv" % (car, nw, side)), "w", newline="", encoding="utf-8-sig") as fh:
            wr = csv.DictWriter(fh, fieldnames=["actor", "step", "wheel", "t_start", "t_end", "duration"])
            wr.writeheader()
            for s in pl["steps"]:
                wr.writerow(s)
        summ[side] = {"end_s": float(pl["marks"]["end"]), "checks": meta["checks"], "margin_w_deg": float(pl["margin_w"]), "margin_n_deg": float(pl["margin_n"])}
    np.savez_compressed(os.path.join(OUT, "%s_%dw.npz" % (car, nw)), hz=P.HZ, **data)
    return car, nw, summ


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    sys.path.insert(0, HERE)
    import v12_layout as L
    jobs = [(c, n) for c in L.CARS for n in (2, 4)]
    with Pool(min(len(jobs), os.cpu_count() or 4)) as pool:
        res = pool.map(job, jobs)
    summary = {"%s_%dw" % (c, n): s for c, n, s in res}
    json.dump(summary, open(os.path.join(OUT, "summary.json"), "w"), indent=1, ensure_ascii=False)
    for k, v in summary.items():
        print(k, {s: (round(v[s]["end_s"], 1), round(float(v[s]["checks"]["robot_gap"]), 3), round(float(v[s]["checks"]["car_gap_w"]), 3), round(float(v[s]["checks"]["car_gap_n"]), 3), int(float(v[s]["checks"]["fence_n"])), round(float(v[s]["checks"]["tray_gap"]), 3), round(float(v[s]["checks"]["wall_gap"]), 3), round(float(v[s]["checks"]["board_car"]), 3),
                    "self", round(float(v[s]["checks"]["w_self"]), 3), "conveyor", round(float(v[s]["checks"]["cv_gap"]), 3)) for s in v})
