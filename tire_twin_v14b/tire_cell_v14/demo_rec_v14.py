# -*- coding: utf-8 -*-
"""
시연 영상 녹화 (v14b, 2026-12-03): 셀이 도는 동안 뷰포트를 셀 시각 1/30 s 마다 한 장씩 저장 -> make_video() 로 mp4.
화면이 느려도 영상은 일정한 속도 (셀 시각 기준). 비전 답을 기다리느라 멈춘 구간은 영상에서 빠짐.

  Isaac Sim Script Editor:
      import demo_rec_v14 as REC; REC.start("/home/rokey/Videos/v14_demo", res=(1920, 1080))    # Play 중이거나 Play 하면 찍기 시작, 작업이 끝나면 저절로 멈춤
      REC.status()   /   REC.stop()
  영상 만들기 (Isaac 밖, 터미널):
      python3 demo_rec_v14.py /home/rokey/Videos/v14_demo  [out.mp4]
"""
import os
import sys

FPS = 30.0
MAX_PENDING = 3           # 아직 디스크에 안 써진 그림이 이보다 많으면 셀을 잠깐 세움 (밀린 그림이 메모리에 쌓여 PC 가 멈추는 것 방지)
_S = globals().get("_S") or {"sub": None, "dir": None, "n": 0, "w": 0, "held": False, "next": 0.0, "done": False, "log": None, "old_res": None}


def _tick(_e=None):
    try:
        m = sys.modules.get("cell_v14")
        ctl = m._state.get("ctl") if m is not None else None
        if ctl is None or _S["done"]:
            return
        t = float(ctl.t)
        if ctl.done or (t > 1.0 and t >= ctl.t_end - 0.02):
            stop()
            return
        while _S["w"] < _S["n"]:                                   # 디스크에 다 써진 그림까지 센다
            p = os.path.join(_S["dir"], "f%06d.png" % _S["w"])
            if os.path.exists(p) and os.path.getsize(p) > 0:
                _S["w"] += 1
            else:
                break
        pending = _S["n"] - _S["w"]
        if _S["held"]:
            if pending == 0:
                _S["held"] = False
                ctl.tl.play()
            return
        if pending > MAX_PENDING and ctl.tl.is_playing():
            _S["held"] = True
            ctl.tl.pause()
            return
        if not ctl.tl.is_playing() or t < _S["next"] - 1e-6:
            return
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        capture_viewport_to_file(get_active_viewport(), os.path.join(_S["dir"], "f%06d.png" % _S["n"]))
        _S["log"].write("%d,%.4f\n" % (_S["n"], t))
        _S["n"] += 1
        _S["next"] = max(_S["next"] + 1.0 / FPS, t - 0.5 / FPS)
    except Exception as ex:  # noqa: BLE001
        print("[demo_rec] error:", repr(ex))
        stop()


def start(out_dir, res=(1920, 1080)):
    import omni.kit.app
    from omni.kit.viewport.utility import get_active_viewport
    os.makedirs(out_dir, exist_ok=True)
    for f in os.listdir(out_dir):
        if f.startswith("f") and f.endswith(".png"):
            os.remove(os.path.join(out_dir, f))
    vp = get_active_viewport()
    _S["old_res"] = tuple(vp.resolution)
    vp.resolution = tuple(res)
    _S.update(dir=out_dir, n=0, w=0, held=False, next=0.0, done=False)
    _S["log"] = open(os.path.join(out_dir, "frames.csv"), "w")
    _S["sub"] = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(_tick, name="demo_rec_v14")
    print("[demo_rec] recording to", out_dir, res)


def stop():
    _S["sub"], _S["done"] = None, True
    if _S["log"]:
        _S["log"].close()
        _S["log"] = None
    try:
        from omni.kit.viewport.utility import get_active_viewport
        if _S["old_res"]:
            get_active_viewport().resolution = _S["old_res"]
    except Exception:  # noqa: BLE001
        pass
    print("[demo_rec] stopped: %d frames in %s" % (_S["n"], _S["dir"]))


def status():
    print("[demo_rec] frames %d, done %s, dir %s" % (_S["n"], _S["done"], _S["dir"]))
    return _S["n"], _S["done"]


def make_video(d, out=None, fps=FPS):
    import glob
    import cv2
    fs = sorted(glob.glob(os.path.join(d, "f*.png")))
    out = out or os.path.join(d, "demo.mp4")
    im = cv2.imread(fs[0])
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (im.shape[1], im.shape[0]))
    for f in fs:
        im = cv2.imread(f)
        if im is not None:
            vw.write(im)
    vw.release()
    print("video:", out, len(fs), "frames, %.1f s" % (len(fs) / fps))
    return out


if __name__ == "__main__":
    make_video(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
