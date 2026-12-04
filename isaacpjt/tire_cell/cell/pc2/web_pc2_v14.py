# -*- coding: utf-8 -*-
"""
PC2 웹 서버 (타이어 교체 모니터) - Isaac 과 분리
    python3 web_pc2_v14.py [--port 8014]          (ROS 2 Jazzy source, ROS_DOMAIN_ID = PC1 과 같게)
    보통은 run_pc2.sh 가 비전 노드와 같이 켬

화면(web_ui/index.html)과 주소(/api/state, /top.jpg, /cam/*.jpg, /shot/*.jpg, /api/start ...)는 예전과 같음.
데이터는 전부 ROS 2 로 주고받음 (PC1 Isaac 쪽: web_ui_v14.start_ros()):
    받음  /webui/state                         PC1 작업 상태 + 작업 진행 목록 (JSON)
          /webui/top/compressed                CCTV (위에서 본 화면)
          /webui/cam/<gripper|nutrunner>/compressed   로봇 카메라 실시간
          /<gripper|nutrunner>/debug_image     비전 노드 측정 결과 그림 (이 PC 의 비전 노드)
    보냄  /webui/cmd                           작업 시작 · 비상정지 · 재개 + 보고 있음 신호
"""
import argparse
import json
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # cell/ (데이터 자리: 장면 · plans · web_ui · models). 코드는 cell/pc1 · pc2 · common
for _d in ("pc1", "pc2", "common"):
    if os.path.join(HERE, _d) not in sys.path:
        sys.path.insert(0, os.path.join(HERE, _d))
sys.path.insert(0, HERE)
import web_ui_v14 as W  # noqa: E402  (화면 서버·상태 저장소를 그대로 씀. Isaac 관련 부분은 부르지 않음)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import CompressedImage, Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402

TAG = "[web_pc2_v14]"
OFFLINE = {"connected": False, "status": "offline", "status_text": "PC1 Isaac 연결 안 됨", "cars": W.CAR_LABEL}


class WebBridge(Node):
    def __init__(self):
        super().__init__("v14_web")
        self.last_state = 0.0
        self.pub_cmd = self.create_publisher(String, "/webui/cmd", 10)
        self.create_subscription(String, "/webui/state", self.on_state, 5)
        self.create_subscription(CompressedImage, "/webui/top/compressed", lambda m: self.on_jpg("top", m), 1)
        for cam in ("gripper", "nutrunner"):
            self.create_subscription(CompressedImage, "/webui/cam/%s/compressed" % cam, lambda m, c=cam: self.on_jpg(c, m), 1)
            self.create_subscription(Image, "/%s/debug_image" % cam, lambda m, c=cam: W._on_debug(c, m), 2)
        self.create_timer(0.2, self.tick)
        with W._S["lock"]:
            W._S["state"] = dict(OFFLINE)
            W._S["rev"] += 1

    def on_state(self, msg):
        try:
            st = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        log = st.pop("log", None)
        rev = st.pop("rev", None)
        st.pop("pc1_wall", None)
        with W._S["lock"]:
            was_off = not W._S["state"].get("connected")
            W._S["state"] = st
            if log is not None:
                W._S["log"] = log
            if rev is not None and (rev != W._S.get("pc1_rev") or was_off):
                W._S["pc1_rev"] = rev
                W._S["rev"] += 1
        if was_off:
            self.get_logger().info("PC1 Isaac 연결됨")
        self.last_state = time.time()

    def on_jpg(self, key, msg):
        jpg = bytes(msg.data)
        with W._S["lock"]:
            if key == "top":
                W._S["jpg"], W._S["jpg_t"] = jpg, time.time()
            else:
                W._S["cam_jpg"][key] = jpg

    def send(self, cmd, body=None):
        m = String()
        m.data = json.dumps({"cmd": cmd, "body": body or {}}, ensure_ascii=False)
        self.pub_cmd.publish(m)

    def tick(self):
        now = time.time()
        with W._S["lock"]:
            cmds, W._S["cmds"] = W._S["cmds"], []
            watching = now - W._S["seen"] < 3.0
            quiet = now - self.last_state if self.last_state else 0.0
            loading = now - getattr(self, "start_sent", 0.0) < 120.0      # 작업 시작 직후: PC1 이 차를 불러오느라 잠깐(수십 초) 멈춤
            if self.last_state and quiet > 3.0 and W._S["state"].get("connected"):
                if loading and quiet < 120.0:
                    if W._S["state"].get("status_text") != "작업 준비 중":
                        W._S["state"] = dict(W._S["state"], status="wait", status_text="작업 준비 중", can_start=False)
                        W._S["rev"] += 1
                elif quiet > 10.0:
                    W._S["state"] = dict(OFFLINE)                  # PC1 소식이 끊김
                    W._S["jpg"], W._S["cam_jpg"] = None, {}
                    W._S["rev"] += 1
                    self.get_logger().warn("PC1 Isaac 소식 끊김")
        for cmd, body in cmds:
            if cmd == "start":                                            # (12/03) 작업 시작 버튼 꺼 둠: PC1 로 보내지 않음
                continue
            if cmd in ("start", "car"):
                self.start_sent = now
            self.send(cmd, body)
            self.get_logger().info("명령 -> PC1: %s %s" % (cmd, json.dumps(body, ensure_ascii=False)))
        if watching and now - getattr(self, "seen_sent", 0.0) > 1.0:   # 보는 사람이 있을 때만 PC1 이 영상을 렌더
            self.seen_sent = now
            self.send("seen")


def _patch_state_shot_rev():
    """측정 결과 그림은 이 PC 에서 받으므로 shot_rev 는 이 PC 값을 씀"""
    orig = W.H.do_GET

    def do_GET(self):  # noqa: N802
        if self.path.startswith("/api/state"):
            with W._S["lock"]:
                W._S["state"]["shot_rev"] = W._S.get("shot_rev", 0)
        return orig(self)
    W.H.do_GET = do_GET


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=int(os.environ.get("WEB_PORT", "8014")))
    a = ap.parse_args()
    rclpy.init()
    node = WebBridge()
    _patch_state_shot_rev()
    W.TAG = TAG
    W._serve(a.port)
    print(TAG, "ROS_DOMAIN_ID=%s | PC1 기다리는 중 (/webui/state)" % os.environ.get("ROS_DOMAIN_ID", "0"), flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if W._S["srv"] is not None:
            W._S["srv"].shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
