#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
[1] 촬영 npz -> YOLO 학습 데이터셋 (라벨 자동 생성: 정답 3D 좌표를 카메라 그림 위로 투영).

  python3 make_yolo_dataset.py                                  # logs/vision/*.npz + logs/yolo_collect/*.npz -> yolo/dataset/
  python3 make_yolo_dataset.py --test-cars k9_rj --val 0.15     # K9 은 시험용으로만 (처음 보는 차종 일반화 확인)
  python3 make_yolo_dataset.py --npz "/어딘가/*.npz" --preview 20

나오는 것 (yolo/dataset/):
  images/{train,val,test}/*.jpg, labels/{train,val,test}/*.txt   (YOLO 형식: cls cx cy w h, 0~1)
  data.yaml        학습 설정 (yolo detect train data=.../data.yaml)
  split.json       그림 이름 -> 원본 npz, 분할, 차종, 촬영종류 (eval_compare.py 가 test 목록으로 씀)
  preview/*.jpg    라벨을 그린 확인용 그림 (--preview 장수). 학습 전에 꼭 눈으로 확인할 것

클래스: 0 wheel (림 플랜지 원), 1 lug (너트 포켓), 2 hub (휠 뺀 허브), 3 stud (스터드 끝)
  너트 5개는 돌려도 모양이 같아서(회전 대칭) 키포인트 순서를 정할 수 없음 -> 각각 박스(lug/stud)로 검출하고 순서는 PCD 맞춤이 정함
"""
import argparse
import json
import os
import shutil
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import yolo_common as YC  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", action="append", help="npz glob (여러 번 가능). 기본: logs/vision, logs/yolo_collect")
    ap.add_argument("--out", default=os.path.join(YC.HERE, "dataset"))
    ap.add_argument("--test-cars", default="k9_rj", help="시험용으로만 쓸 차종 (쉼표). 빈 문자열이면 무작위 분할")
    ap.add_argument("--test", type=float, default=0.15, help="--test-cars 가 비었거나 그 차종이 없을 때 무작위 시험 비율")
    ap.add_argument("--val", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--preview", type=int, default=12, help="라벨 확인 그림 장수")
    ap.add_argument("--clean", action="store_true", help="기존 dataset 폴더를 지우고 새로")
    a = ap.parse_args()

    files = YC.find_npz(a.npz)
    if not files:
        sys.exit("npz 가 없습니다. 셀을 실행하거나 collect_yolo_data.py 로 먼저 모으세요: %s" % (a.npz or YC.DEFAULT_GLOBS))
    if a.clean and os.path.isdir(a.out):
        shutil.rmtree(a.out)
    for s in ("train", "val", "test"):
        os.makedirs(os.path.join(a.out, "images", s), exist_ok=True)
        os.makedirs(os.path.join(a.out, "labels", s), exist_ok=True)
    os.makedirs(os.path.join(a.out, "preview"), exist_ok=True)

    rng = np.random.default_rng(a.seed)
    test_cars = [c for c in a.test_cars.split(",") if c]
    metas = [(f,) + YC.parse_name(f) for f in files]
    cars_present = {m[1] for m in metas}
    use_car_split = bool(test_cars) and any(c in cars_present for c in test_cars) and len(cars_present - set(test_cars)) > 0
    if test_cars and not use_car_split:
        print("[dataset] 시험 차종 %s 로 나눌 수 없음 (있는 차종: %s) -> 무작위 %.0f%% 시험" % (test_cars, sorted(cars_present), 100 * a.test))

    split, stats = {}, {}
    n_prev = 0
    for f, car, corner, kind in metas:
        try:
            shot = YC.load_shot(f)
        except Exception as ex:  # noqa: BLE001
            print("[dataset] 건너뜀 (읽기 실패) %s: %s" % (os.path.basename(f), ex))
            continue
        boxes = YC.gt_boxes(shot)
        main_cls = YC.CLS["hub"] if shot["is_hub"] else YC.CLS["wheel"]
        if not any(b[0] == main_cls for b in boxes):
            print("[dataset] 건너뜀 (휠/허브가 그림 안에 없음) %s" % shot["name"])
            continue
        if use_car_split:
            s = "test" if shot["meta"]["car"] in test_cars else ("val" if rng.random() < a.val else "train")
        else:
            r = rng.random()
            s = "test" if r < a.test else ("val" if r < a.test + a.val else "train")
        name = shot["name"]
        h, w = shot["depth"].shape
        cv2.imwrite(os.path.join(a.out, "images", s, name + ".jpg"), cv2.cvtColor(shot["rgb"], cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(a.out, "labels", s, name + ".txt"), "w") as fh:
            fh.write("\n".join(YC.to_yolo_lines(boxes, w, h)) + "\n")
        split[name] = {"npz": os.path.abspath(f), "split": s, "car": shot["meta"]["car"], "corner": shot["meta"]["corner"], "kind": shot["meta"]["kind"],
                       "n_boxes": {YC.CLASSES[c]: sum(1 for b in boxes if b[0] == c) for c in range(len(YC.CLASSES))}}
        st = stats.setdefault(s, {"images": 0, **{c: 0 for c in YC.CLASSES}})
        st["images"] += 1
        for b in boxes:
            st[YC.CLASSES[b[0]]] += 1
        if n_prev < a.preview:
            im = YC.draw_boxes(shot["rgb"], boxes)
            cv2.imwrite(os.path.join(a.out, "preview", "%s_%s.jpg" % (s, name)), cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
            n_prev += 1

    with open(os.path.join(a.out, "split.json"), "w") as fh:
        json.dump(split, fh, indent=1, ensure_ascii=False)
    with open(os.path.join(a.out, "data.yaml"), "w") as fh:
        fh.write("path: %s\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n%s\n" % (
            os.path.abspath(a.out), "\n".join("  %d: %s" % (i, n) for i, n in enumerate(YC.CLASSES))))
    print("[dataset] %s" % os.path.abspath(a.out))
    for s in ("train", "val", "test"):
        print("  %-5s %s" % (s, stats.get(s, {"images": 0})))
    if not stats.get("val"):
        print("  ! val 이 비어 있음: 데이터를 더 모으거나 --val 을 키우세요 (YOLO 학습에 val 필요)")


if __name__ == "__main__":
    main()
