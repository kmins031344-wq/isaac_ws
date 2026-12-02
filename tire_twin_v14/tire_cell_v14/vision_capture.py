# -*- coding: utf-8 -*-
"""
Isaac Sim 쪽 캡처: 카메라 프림 -> (컬러, 깊이, K, T_wc). 렌더 제품은 필요할 때 만들고 끝나면 지운다 (계속 켜 두면 시뮬레이션이 느려짐).
"""
import numpy as np
import omni.replicator.core as rep
import omni.usd
from pxr import UsdGeom

import vision_v14 as VZ

RES = (1280, 800)          # D455 컬러 기본 해상도
_CAMS = {}


def _key(prim_path, res):
    sid = id(omni.usd.get_context().get_stage())
    if _CAMS.get("_stage") != sid:                 # 씬을 새로 열었으면 예전 렌더 제품은 버림
        _CAMS.clear()
        _CAMS["_stage"] = sid
    return (prim_path, tuple(res))


def open_cam(prim_path, res=RES):
    k = _key(prim_path, res)
    if k not in _CAMS:
        rp = rep.create.render_product(prim_path, res)
        a = rep.AnnotatorRegistry.get_annotator("rgb")
        a.attach([rp])
        d = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        d.attach([rp])
        _CAMS[k] = (rp, a, d, res)
    return _CAMS[k]


def close_cam(prim_path, res=RES):
    c = _CAMS.pop(_key(prim_path, res), None)
    if c:
        rp, a, d, _ = c
        try:
            a.detach([rp])
            d.detach([rp])
            rp.destroy()
        except Exception as e:  # noqa: BLE001
            print("[vision] close_cam:", e)


def cam_pose(prim_path):
    """카메라 -> 월드 (OpenCV 축)"""
    st = omni.usd.get_context().get_stage()
    T = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(st.GetPrimAtPath(prim_path)), float).T
    T[:3, :3] /= np.linalg.norm(T[:3, :3], axis=0)
    return T @ VZ.USD_TO_CV


def grab_rgb(prim_path, res):
    """실시간 보기용: 컬러만 (준비 안 됐으면 None)"""
    rp, a, d, _ = open_cam(prim_path, res)
    rgb = a.get_data()
    if rgb is None or getattr(rgb, "size", 0) == 0:
        return None
    return np.array(rgb)[..., :3]


def grab_rgbd(prim_path, res):
    """실시간 보기용: 컬러 + 깊이 (준비 안 됐으면 None)"""
    rp, a, d, _ = open_cam(prim_path, res)
    rgb, dep = a.get_data(), d.get_data()
    if rgb is None or getattr(rgb, "size", 0) == 0 or dep is None or getattr(dep, "size", 0) == 0:
        return None
    return np.array(rgb)[..., :3], np.array(dep, dtype=np.float32)


def grab(prim_path, res=RES):
    """준비가 안 됐으면 None"""
    rp, a, d, res = open_cam(prim_path, res)
    rgb, dep = a.get_data(), d.get_data()
    if rgb is None or getattr(rgb, "size", 0) == 0 or dep is None or getattr(dep, "size", 0) == 0:
        return None
    rgb = np.array(rgb)[..., :3].copy()
    if rgb.max() == 0:
        return None
    return rgb, np.array(dep, dtype=np.float32).copy(), VZ.intrinsics(*res), cam_pose(prim_path)
