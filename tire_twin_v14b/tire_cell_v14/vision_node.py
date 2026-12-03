#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
v14 비전 ROS 2 노드: 아이작심이 보낸 D455 컬러·깊이·camera_info·카메라 자세를 받아 OpenCV 로 휠과 너트를 찾고 결과를 돌려준다.

실행 (아이작심과 다른 터미널, ROS 2 가 source 된 상태):
  python3 ~/isaac_ws/tire_twin_v14/tire_cell_v14/vision_node.py          # 창 없이
  python3 ~/isaac_ws/tire_twin_v14/tire_cell_v14/vision_node.py --show   # 창 하나(2x2)에 검출 결과 표시
     위: 실시간 스트림 (집게 D455 | 너트러너 D455), 아래: 마지막 촬영 결과 (집게 | 너트러너)
     창 크기 바꾸기: --scale 0.6 (기본 0.75)
  기본 = YOLO 인식:  bash run_pc2_v14.sh [--show]   (= ~/yolo_env/bin/python vision_node.py --detector yolo)
  예전 OpenCV 인식:  bash run_pc2_v14.sh --opencv
     휠 촬영 = YOLO 박스 + 최소 기하 (A안), 허브 촬영 = YOLO 영역 + 기존 OpenCV 기하 (B안). 인식은 YOLO, 3D 계산은 기존 그대로.
     못 찾으면 실패로 보고 (PC1 은 계획 위치로 계속). --fallback 을 주면 그 촬영만 OpenCV 로 다시.
     차량 스캔은 OpenCV 그대로. 결과 JSON 의 "detector" = 실제로 쓴 방식 (yolo | hybrid | opencv | opencv-fallback)

받는 토픽 (<cam> = gripper | nutrunner):
  /<cam>/color/image_raw, /<cam>/depth/image_rect_raw, /<cam>/color/camera_info, /<cam>/camera_pose, /vision/request
내는 토픽:
  /vision/result (std_msgs/String, JSON)     /<cam>/wheel_pose (PoseStamped, world: 위치 = 휠 중앙 면 중심, z축 = 휠 바깥 방향)
  /<cam>/nuts (PoseArray, world)             /<cam>/debug_image (rgb8: 노란 원 = 림, 빨간 원 = 너트)  -> rqt_image_view 로도 볼 수 있음
"""
import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import vision_v14 as VZ  # noqa: E402

# YOLO 검출 (--detector yolo): 휠 촬영 = YOLO 박스 + 최소 기하 (A안), 허브 촬영 = YOLO 영역 + 기존 OpenCV 기하 (B안).
# --fallback 이면 YOLO 로 못 찾은 촬영만 OpenCV 로 다시 계산 (opencv-fallback, 기본 끔). 차량 스캔(kind=scan, 640x400 옆모습)은 학습에 없던 시점이라 OpenCV 그대로.
YOLO_WEIGHTS = os.path.join(HERE, "yolo", "runs", "wheel_v2", "weights", "best.pt")
if not os.path.isfile(YOLO_WEIGHTS):   # (v14b) 가중치가 이 폴더에 없으면 git 의 tire_twin_v14 자리에 있는 것을 씀 (*.pt 는 git 에 안 올라감)
    _alt = os.path.normpath(os.path.join(HERE, "..", "..", "tire_twin_v14", "tire_cell_v14", "yolo", "runs", "wheel_v2", "weights", "best.pt"))
    if os.path.isfile(_alt):
        YOLO_WEIGHTS = _alt
YOLO_KINDS = ("look_wheel", "look_nuts", "look_hub", "look_tighten", "look_seat", "look_changer", "look_bal", "look_in")

CAMS = ("gripper", "nutrunner")
PANEL_W, PANEL_H = 640, 400   # --show 창: 칸 하나 크기 (2x2)
PANEL_TITLE = {("live", "gripper"): "LIVE  gripper D455", ("live", "nutrunner"): "LIVE  nutrunner D455",
               ("shot", "gripper"): "LAST SHOT  gripper", ("shot", "nutrunner"): "LAST SHOT  nutrunner"}
PCD_R_DRAW = 0.05715          # 허브만 보일 때는 림 대신 PCD 원을 그림


def _js(v):
    """numpy 값이 섞인 결과를 JSON 으로 보낼 수 있게 바꿈"""
    if isinstance(v, dict):
        return {str(k): _js(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_js(x) for x in v]
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, (np.floating, np.integer, np.bool_)):
        return v.item()
    return v


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-6:
        return ((R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w)
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    return (x, y, z, 0.0)


class VisionNode(Node):
    def __init__(self, show=False, detector="opencv", weights=YOLO_WEIGHTS, yolo_kinds=YOLO_KINDS, conf=0.25, fallback=False):
        super().__init__("v14_vision")
        self.show = show
        self.fallback = bool(fallback)      # True = YOLO 가 못 찾으면 그 촬영만 OpenCV 로 다시 (기본 끔: 시험 106장 x 6조건에서 살린 경우 0번)
        self.detector, self.yolo_kinds, self.yd, self.VY = "opencv", tuple(yolo_kinds), None, None
        if detector == "yolo":
            self.load_yolo(weights, conf)
        self.scale = 0.75
        self.panels = {}                    # --show: (live|shot, cam) -> BGR 그림
        self._win = False
        self.buf = {}                       # (cam, sec, nanosec) -> dict(rgb, depth, K, T)
        self._vz_mtime = os.path.getmtime(VZ.__file__)
        self.reqs = {}                      # (cam, sec, nanosec) -> request dict
        self.pub_res = self.create_publisher(String, "/vision/result", 10)
        # v14: 살아 있음 신호 (0.5 초마다). PC1 은 이 신호가 끊기면 셀 전체를 멈춤 (PC2 없이는 동작 안 함)
        self.pub_hb = self.create_publisher(String, "/vision/heartbeat", 5)
        self._hb_n = 0
        self.create_timer(0.5, self.heartbeat)
        self.pub = {}
        for cam in CAMS:
            self.pub[cam] = (self.create_publisher(PoseStamped, "/%s/wheel_pose" % cam, 5), self.create_publisher(PoseArray, "/%s/nuts" % cam, 5),
                             self.create_publisher(Image, "/%s/debug_image" % cam, 5))
            self.create_subscription(Image, "/%s/color/image_raw" % cam, lambda m, c=cam: self.on(c, "rgb", m), 5)
            self.create_subscription(Image, "/%s/depth/image_rect_raw" % cam, lambda m, c=cam: self.on(c, "depth", m), 5)
            self.create_subscription(CameraInfo, "/%s/color/camera_info" % cam, lambda m, c=cam: self.on(c, "K", m), 5)
            self.create_subscription(PoseStamped, "/%s/camera_pose" % cam, lambda m, c=cam: self.on(c, "T", m), 5)
        self.create_subscription(String, "/vision/request", self.on_req, 10)
        # 실시간 보기: 640x400 컬러 + 깊이 스트림마다 검출해서 초록색으로 그린 그림을 /<cam>/stream/annotated 로 냄
        self.live = {}
        self.pub_live = {}
        for cam in CAMS:
            self.pub_live[cam] = self.create_publisher(Image, "/%s/stream/annotated" % cam, 2)
            self.create_subscription(Image, "/%s/stream/image_raw" % cam, lambda m, c=cam: self.on_live(c, "rgb", m), 2)
            self.create_subscription(Image, "/%s/stream/depth" % cam, lambda m, c=cam: self.on_live(c, "depth", m), 2)
        self.get_logger().info("v14_vision ready (detector %s, OpenCV %s)%s. Waiting for shots from Isaac Sim ..." % (
            self.detector + (" + opencv fallback" if self.detector == "yolo" and self.fallback else ""), cv2.__version__, ", window on" if show else ""))

    def load_yolo(self, weights, conf):
        """YOLO 모델을 읽고 한 번 데움 (첫 촬영이 늦지 않게). 실패하면 OpenCV 로 돌고 그 사실을 크게 알림"""
        try:
            sys.path.insert(0, os.path.join(HERE, "yolo"))
            import vision_yolo as VY
            import torch
            dev = 0 if torch.cuda.is_available() else "cpu"
            self.VY, self.yd = VY, VY.YoloDetector(weights, conf=conf, imgsz=1280, device=dev)
            self.yd.detect(np.zeros((800, 1280, 3), np.uint8))
            self.detector = "yolo"
            self.get_logger().info("YOLO loaded: %s (device %s), used for %s" % (weights, dev, ", ".join(self.yolo_kinds)))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error("YOLO NOT loaded (%r) -> running OpenCV only. Run with ~/yolo_env/bin/python and check --weights" % e)

    def detect_shot(self, rgb, depth, K, kind):
        """촬영 한 장 검출 -> (det, 쓴 방식, YOLO 추론 ms). 방식: opencv | yolo (휠, A안) | hybrid (허브, B안) | opencv-fallback"""
        hub = kind == "look_hub"
        cv_detect = VZ.detect_hub if hub else VZ.detect_wheel
        if self.yd is None or kind not in self.yolo_kinds:
            return cv_detect(rgb, depth, K), "opencv", 0.0
        try:
            dets, ms_y = self.yd.detect(rgb)
            m = "hybrid" if hub else "yolo"
            det = self.VY.detect(m, rgb, depth, K, dets, hub=hub)
        except Exception as e:  # noqa: BLE001
            det, m, ms_y = {"ok": False, "why": "yolo exception: %r" % e}, "yolo", 0.0
        if (det.get("ok") and det.get("nuts") is not None) or not self.fallback:
            if not (det.get("ok") and det.get("nuts") is not None):
                self.get_logger().warn("%s: %s found no nuts (%s) -> reported as failed (no OpenCV fallback)" % (kind, m, det.get("why")))
            return det, m, ms_y
        det2 = cv_detect(rgb, depth, K)                                # YOLO 로 너트 5개를 못 정함 -> 기존 방식으로 다시
        self.get_logger().warn("%s: %s found no nuts (%s) -> OpenCV fallback: %s" % (kind, m, det.get("why"), "ok" if det2.get("nuts") is not None else det2.get("why")))
        if det2.get("ok") or not det.get("ok"):
            return det2, "opencv-fallback", ms_y
        return det, m, ms_y

    def heartbeat(self):
        self._hb_n += 1
        m = String()
        m.data = json.dumps({"node": "v14_vision", "n": self._hb_n, "wall": time.time()})
        self.pub_hb.publish(m)

    def on_req(self, m):
        r = json.loads(m.data)
        self.reqs[(r["cam"], r["sec"], r["nanosec"])] = r
        self.try_run((r["cam"], r["sec"], r["nanosec"]))

    def on(self, cam, what, m):
        key = (cam, m.header.stamp.sec, m.header.stamp.nanosec)
        b = self.buf.setdefault(key, {})
        if what == "rgb":
            b["rgb"] = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        elif what == "depth":
            b["depth"] = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width).astype(np.float64)
        elif what == "K":
            b["K"] = np.array(m.k, float).reshape(3, 3)
        else:
            T = np.eye(4)
            o, p = m.pose.orientation, m.pose.position
            T[:3, :3] = quat_to_R(o.x, o.y, o.z, o.w)
            T[:3, 3] = [p.x, p.y, p.z]
            b["T"] = T
        self.try_run(key)
        for k in [k for k in self.buf if k[1] < key[1] - 30]:           # 오래된 것 정리
            self.buf.pop(k, None)

    def on_live(self, cam, what, m):
        st = (m.header.stamp.sec, m.header.stamp.nanosec)
        slot = self.live.setdefault(cam, {})
        if slot.get("stamp") != st:
            slot.clear()
            slot["stamp"] = st
        if what == "rgb":
            slot["rgb"] = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        else:
            slot["depth"] = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width).astype(np.float64)
        if "rgb" not in slot or "depth" not in slot:
            return
        rgb, dep = slot.pop("rgb"), slot.pop("depth")
        if time.time() - getattr(self, "_live_last", 0.0) < 0.25:      # 촬영 요청(로봇 제어용)이 밀리지 않게 실시간 그림은 초당 3~4장까지만
            return
        h, w = dep.shape
        K = VZ.intrinsics(w, h)
        t0 = time.time()
        det, what_ = {"ok": False}, "-"
        try:
            det = VZ.detect_wheel(rgb, dep, K)
            what_ = "wheel"
            if not (det.get("ok") and det.get("nuts") is not None):
                d2 = VZ.detect_hub(rgb, dep, K)
                if d2.get("ok"):
                    det, what_ = d2, "hub studs"
        except Exception:  # noqa: BLE001
            det = {"ok": False}
        im = rgb.copy()
        G = (0, 255, 0)
        if det.get("ok"):
            e1, e2 = VZ.plane_basis(det["normal"])
            a = np.linspace(0, 2 * np.pi, 120)
            if det.get("rim_r"):
                C = det["center_rim"][None] + det["rim_r"] * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
                cv2.polylines(im, [VZ.project(C, K).astype(np.int32)], True, G, 2)
            if det.get("nuts") is not None:
                for u, v in VZ.project(det["nuts"], K):
                    cv2.circle(im, (int(u), int(v)), 6, G, 2)
                u, v = VZ.project(det["center"], K)[0]
                cv2.drawMarker(im, (int(u), int(v)), G, cv2.MARKER_CROSS, 16, 2)
        clr_txt = None
        if cam == "gripper" and det.get("ok") and det.get("rim_r") and what_ == "wheel":     # 집게 자리와 타이어-차체 거리
            try:
                tc = VZ.draw_clearance(im, dep, K, det, getattr(self, "jaw_th", (45.0, 135.0, 225.0, 315.0)), getattr(self, "jaw_need", VZ.JAW_NEED), scale=0.6)
                clr_txt = tc.get("text") if tc.get("ok") else None
            except Exception:  # noqa: BLE001
                pass
        ms = 1000 * (time.time() - t0)
        txt = "%s: %s" % (cam, ("%s, %s, %.2f m" % (what_, "nuts 5" if det.get("nuts") is not None else "rim only", float(det["center"][2]))) if det.get("ok") else "nothing found")
        cv2.rectangle(im, (0, 0), (w, 22), (0, 0, 0), -1)
        cv2.putText(im, txt + "  (%.0f ms)" % ms, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, G if det.get("ok") else (200, 200, 200), 1)
        if clr_txt:
            cv2.rectangle(im, (0, h - 22), (w, h), (0, 0, 0), -1)
            cv2.putText(im, clr_txt, (6, h - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.45, G if "OK" in clr_txt else (255, 60, 60), 1)
        out = Image()
        out.header = m.header
        out.height, out.width, out.encoding, out.is_bigendian, out.step = h, w, "rgb8", 0, 3 * w
        out.data = im.tobytes()
        self.pub_live[cam].publish(out)
        self._live_last = time.time()
        if self.show:
            self.panel(("live", cam), im)

    def try_run(self, key):
        b = self.buf.get(key, {})
        if not all(k in b for k in ("rgb", "depth", "K", "T")) or key not in self.reqs or b.get("done"):
            return
        b["done"] = True
        cam, req = key[0], self.reqs.pop(key)
        try:                                                             # vision_v14.py 가 바뀌었으면 다시 읽음 (노드를 껐다 켤 필요 없음)
            mt = os.path.getmtime(VZ.__file__)
            if mt != getattr(self, "_vz_mtime", mt):
                import importlib
                importlib.reload(VZ)
                self.get_logger().info("vision_v14.py reloaded")
            self._vz_mtime = mt
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("reload failed: %r" % e)
        t0 = time.time()
        VZ.set_fit(req.get("fit", "ransac"))                         # PC1 이 정한 맞춤 방식 (ransac | ls: RANSAC 적용 전 비교용)
        used, ms_y = "opencv", 0.0
        try:
            det, used, ms_y = self.detect_shot(b["rgb"], b["depth"], b["K"], req.get("kind"))
        except Exception as e:  # noqa: BLE001
            det = {"ok": False, "why": "exception: %r" % e}
        T = b["T"]
        res = {"id": req.get("id"), "cam": cam, "kind": req.get("kind"), "car": req.get("car"), "corner": req.get("corner"), "sec": key[1], "nanosec": key[2], "ok": bool(det.get("ok")), "why": det.get("why"),
               "detector": used, "ms_yolo": round(ms_y, 1)}
        if det.get("ok"):
            n_w = T[:3, :3] @ det["normal"]
            c_w = VZ.to_world(T, det["center"])[0]
            res.update({"center": c_w.tolist(), "axis_out": n_w.tolist(), "rim_r": float(det["rim_r"]) if det.get("rim_r") else None, "rim_inch": float(VZ.rim_inch(det["rim_r"])) if det.get("rim_r") else None, "n_blobs": int(det.get("n_blobs", 0)),
                        "nuts": None if det.get("nuts") is None else VZ.to_world(T, det["nuts"]).tolist(), "angle": det.get("angle"),
                        "center_rim": VZ.to_world(T, det["center_rim"])[0].tolist() if det.get("center_rim") is not None else None})
            try:
                tc = VZ.tire_and_clearance(b["depth"], b["K"], det)
                if tc.get("ok"):
                    res.update({"tire_r": tc["tire_r"], "clearance": tc["clearance"], "profile": [float(x) for x in tc["profile"]]})
            except Exception:  # noqa: BLE001
                pass
            try:                                                         # v14: 차량 스캔 거름용 (PC1 은 더 이상 직접 검출하지 않음)
                res.update({"rim_inlier": _js(det.get("rim_inlier")), "pcd_res": _js(det.get("pcd_res")), "pcd_r": _js(det.get("pcd_r")), "u": float(VZ.project(det["center"], b["K"])[0][0])})
            except Exception:  # noqa: BLE001
                pass
        if req.get("kind") == "look_seat":                               # v14: 장착 확인(스터드 끝 깊이)도 PC2 가 계산
            try:
                res["seat"] = _js(VZ.seat_check(b["depth"], b["K"], det))
            except Exception as e:  # noqa: BLE001
                res["seat"] = {"ok": False, "why": "seat check exception on PC2: %r" % e}
        res["ms"] = round(1000 * (time.time() - t0), 1)
        res["fit"] = VZ.FIT                                              # 실제로 쓴 맞춤 방식 (PC1 기록에 남음)
        out = String()
        out.data = json.dumps(res)
        self.pub_res.publish(out)
        self.get_logger().info("[%s] %s %s %s: %s  (%.0f ms)" % (used, cam, req.get("car"), req.get("corner"), "centre (%.4f, %.4f, %.4f) m, rim %.1f in, nuts %s" % (
            *res["center"], (res["rim_inch"] or 0.0), "5" if res.get("nuts") else "not found") if res["ok"] else "FAILED: %s" % res["why"], res["ms"]))
        # 보기용 그림과 자세 토픽
        im = b["rgb"].copy()
        pw, pn, pdbg = self.pub[cam]
        if det.get("ok"):
            e1, e2 = VZ.plane_basis(det["normal"])
            a = np.linspace(0, 2 * np.pi, 200)
            C = det["center_rim"][None] + (det["rim_r"] or PCD_R_DRAW) * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
            cv2.polylines(im, [VZ.project(C, b["K"]).astype(np.int32)], True, (255, 255, 0), 2)
            if det.get("nuts") is not None:
                for u, v in VZ.project(det["nuts"], b["K"]):
                    cv2.circle(im, (int(u), int(v)), 9, (255, 0, 0), 2)
            u, v = VZ.project(det["center"], b["K"])[0]
            cv2.drawMarker(im, (int(u), int(v)), (255, 0, 0), cv2.MARKER_CROSS, 26, 2)
            z = n_w / np.linalg.norm(n_w)
            x = np.cross([0, 0, 1.0], z)
            x /= np.linalg.norm(x)
            Rw = np.c_[x, np.cross(z, x), z]
            ps = PoseStamped()
            ps.header.stamp.sec, ps.header.stamp.nanosec, ps.header.frame_id = key[1], key[2], "world"
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = [float(v) for v in c_w]
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = [float(v) for v in R_to_quat(Rw)]
            pw.publish(ps)
            if res.get("nuts"):
                pa = PoseArray()
                pa.header = ps.header
                for p in res["nuts"]:
                    q = Pose()
                    q.position.x, q.position.y, q.position.z = [float(v) for v in p]
                    q.orientation = ps.pose.orientation
                    pa.poses.append(q)
                pn.publish(pa)
        if req.get("jaw_th"):
            self.jaw_th, self.jaw_need = tuple(float(x) for x in req["jaw_th"]), float(req.get("jaw_need", VZ.JAW_NEED))
        if cam == "gripper" and req.get("kind") == "look_wheel" and det.get("ok") and det.get("rim_r"):
            try:
                tc = VZ.draw_clearance(im, b["depth"], b["K"], det, getattr(self, "jaw_th", (45.0, 135.0, 225.0, 315.0)), getattr(self, "jaw_need", VZ.JAW_NEED))
                if tc.get("ok"):
                    cv2.rectangle(im, (0, im.shape[0] - 40), (im.shape[1], im.shape[0]), (0, 0, 0), -1)
                    cv2.putText(im, tc["text"], (10, im.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0) if tc["fits"] else (255, 60, 60), 2)
                    self.get_logger().info("clearance %s %s: %s | by jaw [mm]: %s" % (req.get("car"), req.get("corner"), tc["text"], {k: round(1000 * v) for k, v in tc["jaw"].items()}))
            except Exception as ex:  # noqa: BLE001
                self.get_logger().warn("clearance drawing skipped: %s" % ex)
        cv2.rectangle(im, (0, 0), (im.shape[1], 40), (0, 0, 0), -1)
        cv2.putText(im, "[%s] %s %s %s: %s" % (used, cam, req.get("car"), req.get("corner"), ("rim %.1f in, nuts %s, %.0f ms" % ((res["rim_inch"] or 0.0), "5" if res.get("nuts") else "-", res["ms"])) if res["ok"] else "FAILED"),
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        dbg = Image()
        dbg.header.stamp.sec, dbg.header.stamp.nanosec, dbg.header.frame_id = key[1], key[2], "%s_color_optical_frame" % cam
        dbg.height, dbg.width, dbg.encoding, dbg.is_bigendian, dbg.step = im.shape[0], im.shape[1], "rgb8", 0, 3 * im.shape[1]
        dbg.data = im.tobytes()
        pdbg.publish(dbg)
        if self.show:
            self.panel(("shot", cam), im)


    def panel(self, key, rgb):
        """--show: 여러 창 대신 창 하나(2x2)에 모아서 그림. 검출·토픽에는 영향 없음 (보여 주기만)"""
        self.panels[key] = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        grid = np.zeros((2 * PANEL_H, 2 * PANEL_W, 3), np.uint8)
        for (r, c), k in {(0, 0): ("live", "gripper"), (0, 1): ("live", "nutrunner"), (1, 0): ("shot", "gripper"), (1, 1): ("shot", "nutrunner")}.items():
            cell = np.full((PANEL_H, PANEL_W, 3), 40, np.uint8)
            im = self.panels.get(k)
            if im is not None:
                f = min(PANEL_W / im.shape[1], (PANEL_H - 24) / im.shape[0])
                im = cv2.resize(im, (int(im.shape[1] * f), int(im.shape[0] * f)), interpolation=cv2.INTER_AREA)
                y0, x0 = 24 + (PANEL_H - 24 - im.shape[0]) // 2, (PANEL_W - im.shape[1]) // 2
                cell[y0:y0 + im.shape[0], x0:x0 + im.shape[1]] = im
            else:
                cv2.putText(cell, "waiting ...", (PANEL_W // 2 - 60, PANEL_H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (150, 150, 150), 1)
            cell[:24] = (70, 45, 20)
            cv2.putText(cell, PANEL_TITLE[k], (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            cv2.rectangle(cell, (0, 0), (PANEL_W - 1, PANEL_H - 1), (90, 90, 90), 1)
            grid[r * PANEL_H:(r + 1) * PANEL_H, c * PANEL_W:(c + 1) * PANEL_W] = cell
        if self.scale != 1.0:
            grid = cv2.resize(grid, (int(grid.shape[1] * self.scale), int(grid.shape[0] * self.scale)), interpolation=cv2.INTER_AREA)
        if not self._win:
            cv2.namedWindow("v14 vision (PC2)", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("v14 vision (PC2)", grid.shape[1], grid.shape[0])
            cv2.moveWindow("v14 vision (PC2)", 40, 40)
            self._win = True
        cv2.imshow("v14 vision (PC2)", grid)
        cv2.waitKey(1)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--show", action="store_true", help="창 하나(2x2)에 검출 결과 표시")
    ap.add_argument("--scale", type=float, default=0.75)
    ap.add_argument("--detector", choices=["opencv", "yolo"], default=os.environ.get("V14_DETECTOR", "yolo"),
                    help="yolo (기본) = 휠 A안·허브 B안 | opencv = 예전 V14 (yolo 는 ultralytics 가 있는 파이썬 필요: ~/yolo_env/bin/python)")
    ap.add_argument("--weights", default=YOLO_WEIGHTS)
    ap.add_argument("--yolo-kinds", default=",".join(YOLO_KINDS), help="YOLO 를 쓸 촬영 종류 (쉼표). 나머지는 OpenCV")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--fallback", action="store_true", help="YOLO 가 못 찾은 촬영만 OpenCV 로 다시 계산 (기본 끔)")
    a, _ = ap.parse_known_args()
    show = a.show
    rclpy.init()
    node = VisionNode(show, a.detector, a.weights, [k for k in a.yolo_kinds.split(",") if k], a.conf, a.fallback)
    node.scale = a.scale
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if show:
                cv2.waitKey(1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
