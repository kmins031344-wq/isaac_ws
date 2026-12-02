# -*- coding: utf-8 -*-
"""
Isaac Sim 쪽 ROS 2 연결 (rclpy, 아이작심 내장 ROS 2 라이브러리 사용).
촬영 한 번 = 같은 시각 도장으로 네 토픽 + 요청 한 줄을 내보냄:
  /v10/<cam>/color/image_raw (rgb8)   /v10/<cam>/depth/image_rect_raw (32FC1, m)
  /v10/<cam>/color/camera_info        /v10/<cam>/camera_pose (PoseStamped, world <- 카메라 광학축)
  /v10/vision/request (String, JSON: id, cam, kind, car, corner)
비전 노드(vision_node.py)가 /v10/vision/result (String, JSON) 로 답함.   <cam> = gripper | nutrunner
"""
import json

import numpy as np

_S = {"ok": None, "node": None, "pub": {}, "inbox": [], "err": ""}


def init():
    """rclpy 를 쓸 수 있으면 True. 한 번만 시도"""
    if _S["ok"] is not None:
        return _S["ok"]
    try:
        import omni.kit.app
        em = omni.kit.app.get_app().get_extension_manager()
        if not em.is_extension_enabled("isaacsim.ros2.bridge"):
            em.set_extension_enabled_immediate("isaacsim.ros2.bridge", True)
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("v14_cell")
        for cam in ("gripper", "nutrunner"):
            _S["pub"][cam] = (node.create_publisher(Image, "/v10/%s/color/image_raw" % cam, 5), node.create_publisher(Image, "/v10/%s/depth/image_rect_raw" % cam, 5),
                              node.create_publisher(CameraInfo, "/v10/%s/color/camera_info" % cam, 5), node.create_publisher(PoseStamped, "/v10/%s/camera_pose" % cam, 5))
            _S["pub"][cam + "_stream"] = node.create_publisher(Image, "/v10/%s/stream/image_raw" % cam, 2)
            _S["pub"][cam + "_sdepth"] = node.create_publisher(Image, "/v10/%s/stream/depth" % cam, 2)
        _S["req"] = node.create_publisher(String, "/v10/vision/request", 5)
        node.create_subscription(String, "/v10/vision/result", lambda m: _S["inbox"].append(m.data), 10)
        node.create_subscription(String, "/v10/vision/heartbeat", _on_heartbeat, 5)       # v14: PC2 비전 노드 살아 있음 신호
        _S["node"], _S["ok"] = node, True
        print("[ros_bridge_v14] ROS 2 node 'v14_cell' up")
    except Exception as e:  # noqa: BLE001
        _S["ok"], _S["err"] = False, repr(e)
        print("[ros_bridge_v14] ROS 2 not available (vision runs in-process only):", e)
    return _S["ok"]


def reset():
    _S["ok"] = None


def n_listeners():
    return _S["req"].get_subscription_count() if _S["ok"] else 0


def _on_heartbeat(m):
    import time
    _S["hb_wall"] = time.time()                  # PC1 시계로 받은 시각 (두 PC 시계가 달라도 됨)


def spin():
    """받은 메시지를 처리함 (결과·살아 있음 신호). 매 스텝 불러 줌"""
    if not _S["ok"]:
        return
    import rclpy
    for _ in range(4):
        rclpy.spin_once(_S["node"], timeout_sec=0.0)


def pc2_alive(timeout=5.0):
    """PC2 비전 노드(v14)의 살아 있음 신호를 timeout 초(실제 시간) 안에 받았으면 True.
    구독자 수(n_listeners)는 rqt·topic echo·끊긴 노드도 세므로 v14 은 이 신호로만 PC2 연결을 판단함"""
    import time
    if not init():
        return False
    spin()
    return time.time() - _S.get("hb_wall", 0.0) <= timeout


def _quat(R):
    t = np.trace(R)
    if t > 0:
        s = 0.5 / np.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i], q[j], q[k], q[3] = 0.25 * s, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s, (R[k, j] - R[j, k]) / s
    return tuple(q)


def publish_shot(cam, rgb, depth, K, T_wc, t_sim, req, resend=0):
    """req: dict(id, kind, car, corner) -> 보냈으면 True. resend = 다시 보낸 횟수 (시각 도장을 1 us 씩 바꿔 노드가 새 촬영으로 받게 함)"""
    if not init():
        return False
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    t_sim = float(t_sim) + 1e-6 * int(resend)
    sec = int(t_sim)
    nsec = int(round((t_sim - sec) * 1e9))
    if nsec >= 1000000000:
        sec, nsec = sec + 1, nsec - 1000000000
    frame = "%s_color_optical_frame" % cam
    h, w = depth.shape

    def head(m, fid=frame):
        m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id = sec, nsec, fid
        return m
    im = head(Image())
    im.height, im.width, im.encoding, im.is_bigendian, im.step = h, w, "rgb8", 0, 3 * w
    im.data = np.ascontiguousarray(rgb[..., :3], dtype=np.uint8).tobytes()
    dm = head(Image())
    dm.height, dm.width, dm.encoding, dm.is_bigendian, dm.step = h, w, "32FC1", 0, 4 * w
    dm.data = np.ascontiguousarray(np.where(np.isfinite(depth), depth, 0.0), dtype=np.float32).tobytes()
    ci = head(CameraInfo())
    ci.height, ci.width, ci.distortion_model = h, w, "plumb_bob"
    ci.d = [0.0] * 5
    ci.k = [float(v) for v in np.array(K).reshape(-1)]
    ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    ci.p = [float(K[0][0]), 0.0, float(K[0][2]), 0.0, 0.0, float(K[1][1]), float(K[1][2]), 0.0, 0.0, 0.0, 1.0, 0.0]
    ps = head(PoseStamped(), "world")
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = [float(v) for v in T_wc[:3, 3]]
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = [float(v) for v in _quat(np.array(T_wc[:3, :3], float))]
    rq = String()
    rq.data = json.dumps(dict(req, cam=cam, sec=sec, nanosec=nsec))
    pi, pd, pc, pp = _S["pub"][cam]
    _S["req"].publish(rq)
    pc.publish(ci)
    pp.publish(ps)
    pd.publish(dm)
    pi.publish(im)
    return True


def publish_stream(cam, rgb, t_sim, depth=None):
    """실시간 보기용 컬러 (rqt_image_view 로 /v10/<cam>/stream/image_raw)"""
    if not _S["ok"]:
        return
    from sensor_msgs.msg import Image
    im = Image()
    im.header.stamp.sec = int(t_sim)
    im.header.stamp.nanosec = int((t_sim - int(t_sim)) * 1e9)
    im.header.frame_id = "%s_color_optical_frame" % cam
    h, w = rgb.shape[:2]
    im.height, im.width, im.encoding, im.is_bigendian, im.step = h, w, "rgb8", 0, 3 * w
    im.data = np.ascontiguousarray(rgb, dtype=np.uint8).tobytes()
    if depth is not None:                                    # 비전 노드가 실시간 검출 그림을 그리는 데 씀
        dm = Image()
        dm.header = im.header
        dm.height, dm.width, dm.encoding, dm.is_bigendian, dm.step = h, w, "32FC1", 0, 4 * w
        dm.data = np.ascontiguousarray(np.where(np.isfinite(depth), depth, 0.0), dtype=np.float32).tobytes()
        _S["pub"][cam + "_sdepth"].publish(dm)
    _S["pub"][cam + "_stream"].publish(im)


def poll():
    """받은 결과(JSON dict) 목록. 매 스텝 불러 줌"""
    if not _S["ok"]:
        return []
    spin()
    out = []
    while _S["inbox"]:
        try:
            out.append(json.loads(_S["inbox"].pop(0)))
        except Exception:  # noqa: BLE001
            pass
    return out
