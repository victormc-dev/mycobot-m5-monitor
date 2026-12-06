# coding=utf-8
"""中心校准数据存储：相机校准中心 + 两臂 coords0。

「相机校准」板块负责写，分拣板块只负责读，两块面板互不 import，只共用这一个文件。

文件默认 `~/.mycobot/sorting_calib.json`，格式：

    {"version": 2,
     "centers": {"2": [u, v], ...},              # 按相机序号存校准中心像素坐标
     "coords0": {"feed": [x, y, z, yaw], ...}}   # 按臂存画面中心对应的绝对坐标

旧版（顶层直接是 `{相机: [u, v]}`）自动兼容。任何读写异常都不抛给界面：
读失败按「未校准」处理，写失败返回错误字符串由调用方记日志。
"""

from __future__ import annotations

import json
import os

CALIB_VERSION = 2


def path():
    """校准文件路径；目录建不出来时退到用户目录下的单文件。"""
    base = os.path.join(os.path.expanduser("~"), ".mycobot")
    try:
        os.makedirs(base, exist_ok=True)
    except Exception:
        return os.path.join(os.path.expanduser("~"), ".mycobot_sorting_calib.json")
    return os.path.join(base, "sorting_calib.json")


def load(file_path=None):
    """读取 (centers, coords0)。文件缺失/损坏一律返回 ({}, {})。"""
    try:
        with open(file_path or path(), "r", encoding="utf-8") as fh:
            raw = json.load(fh)
    except Exception:
        return {}, {}
    if not isinstance(raw, dict):
        return {}, {}

    centers_raw = raw.get("centers") if "centers" in raw else raw
    centers = {}
    for k, v in (centers_raw or {}).items():
        try:
            if isinstance(v, (list, tuple)) and len(v) == 2:
                centers[int(k)] = [float(v[0]), float(v[1])]
        except (TypeError, ValueError):
            continue

    coords0 = {}
    for k, v in (raw.get("coords0") or {}).items():
        try:
            if isinstance(v, (list, tuple)) and len(v) >= 3:
                coords0[str(k)] = [float(x) for x in v[:4]]
        except (TypeError, ValueError):
            continue
    return centers, coords0


def save(centers, coords0, file_path=None):
    """写回校准文件。成功返回 None，失败返回错误描述（不抛异常）。"""
    payload = {"version": CALIB_VERSION,
               "centers": {str(k): list(v) for k, v in (centers or {}).items()},
               "coords0": {str(k): list(v) for k, v in (coords0 or {}).items()}}
    try:
        with open(file_path or path(), "w", encoding="utf-8") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=1)
    except Exception as exc:
        return "{}: {}".format(type(exc).__name__, exc)
    return None


def calib_store_selftest():
    """纯文件层自检：往返、旧格式兼容、坏文件兜底。"""
    import tempfile

    tmpdir = tempfile.mkdtemp(prefix="mcb_store_")
    f = os.path.join(tmpdir, "c.json")
    try:
        assert load(f) == ({}, {}), "缺文件应返回空"
        centers = {2: [640.0, 360.0], 1: [600.0, 350.0]}
        coords0 = {"feed": [210.0, 40.0, 60.0, 5.0]}
        assert save(centers, coords0, f) is None, "保存失败"
        got_c, got_c0 = load(f)
        assert got_c == centers, "centers 往返不一致: {}".format(got_c)
        assert got_c0 == coords0, "coords0 往返不一致: {}".format(got_c0)

        # 旧格式：顶层直接是 {相机: [u,v]}
        with open(f, "w", encoding="utf-8") as fh:
            json.dump({"3": [100, 200]}, fh)
        got_c, got_c0 = load(f)
        assert got_c == {3: [100.0, 200.0]} and got_c0 == {}, "旧格式兼容失败: {}".format(got_c)

        # 坏文件：不能抛异常
        with open(f, "w", encoding="utf-8") as fh:
            fh.write("{not json")
        assert load(f) == ({}, {}), "坏文件应返回空"
    finally:
        try:
            for name in os.listdir(tmpdir):
                os.remove(os.path.join(tmpdir, name))
            os.rmdir(tmpdir)
        except OSError:
            pass
    return True


__all__ = ["path", "load", "save", "calib_store_selftest", "CALIB_VERSION"]
