# coding=utf-8
"""一键构建 v2.0.0：主程序 onedir → payload.zip → 单文件 Setup + Portable zip。"""
from __future__ import annotations

import hashlib
import os
import subprocess
import sys
import zipfile
from pathlib import Path

WHEELS = Path(__file__).resolve().parent
ROOT = WHEELS.parent
PY = Path(sys.executable)
DIST = WHEELS / "dist"
RELEASE = WHEELS / "release"
sys.path.insert(0, str(WHEELS))
from version import VERSION  # noqa: E402  发布版本唯一来源
SEP = os.pathsep


def run(cmd, cwd):
    print("RUN", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=str(cwd), check=True)


def build_main():
    cmd = [
        PY, "-m", "PyInstaller", "--noconfirm", "--clean",
        "--distpath", str(DIST), "--workpath", str(WHEELS / "build"),
        "--specpath", str(WHEELS),
        "--onedir", "--windowed", "--name", "MyCobotMonitor",
        "--paths", str(ROOT / "vendor"),
        "--add-data", str(ROOT / "vendor") + SEP + "vendor",
        "--hidden-import", "pymycobot.mycobot280",
        "--hidden-import", "pymycobot.mycobot320",
        "--hidden-import", "pymycobot.ultraArmP340",
        "--hidden-import", "pymycobot.ultraArm",
        # 分拣板块是懒加载（切换到板块才 import），显式声明避免打包漏文件
        "--hidden-import", "sorting_panel",
        "--hidden-import", "calib_panel",
        "--hidden-import", "p340_sorting",
        "--hidden-import", "p340_sorting.protocol",
        "--hidden-import", "p340_sorting.vision",
        "--hidden-import", "p340_sorting.arms",
        "--hidden-import", "p340_sorting.calibration",
        "--hidden-import", "p340_sorting.calib_store",
        "--hidden-import", "p340_sorting.flow",
        "--hidden-import", "PIL.ImageTk",
        # cv2 5.x 的 __init__ 硬写 `import numpy.core.multiarray`（numpy 1.x 兼容 shim），
        # 而 PyInstaller 6.11 的 numpy hook 只覆盖到 numpy 2.1，2.5 新增的
        # `numpy._core._exceptions` 等纯 Python 子模块会漏 → 打包版 cv2 直接
        # 报「requires numpy」。用 collect-submodules 全量收集，4MB 换稳定。
        "--collect-submodules", "numpy",
        "--collect-submodules", "cv2",
        "--hidden-import", "numpy",
        "--hidden-import", "numpy.core",
        "--hidden-import", "numpy.core.multiarray",
        str(ROOT / "joint_monitor.py"),
    ]
    run(cmd, ROOT)


def payload():
    run([PY, str(WHEELS / "make_payload.py")], WHEELS)


def build_setup():
    exe = "MyCobotMonitorSetup-v{}".format(VERSION)
    cmd = [
        PY, "-m", "PyInstaller", "--noconfirm", "--clean",
        "--onefile", "--name", exe,
        "--add-data", str(WHEELS / "payload.zip") + SEP + ".",
        str(WHEELS / "installer.py"),
    ]
    run(cmd, WHEELS)
    return DIST / (exe + ".exe")


def build_portable():
    RELEASE.mkdir(parents=True, exist_ok=True)
    src = DIST / "MyCobotMonitor"
    out = RELEASE / "MyCobotMonitorPortable-v{}.zip".format(VERSION)
    files = sorted(p for p in src.rglob("*") if p.is_file())
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for p in files:
            z.write(p, "MyCobotMonitor/" + p.relative_to(src).as_posix())
        z.writestr("MyCobotMonitor/PORTABLE_VERSION.txt", VERSION + "\n")
    print("PORTABLE_OK files={} size={}".format(len(files), out.stat().st_size))
    return out


def main():
    build_main()
    payload()
    setup = build_setup()
    portable = build_portable()
    target = RELEASE / setup.name
    target.write_bytes(setup.read_bytes())
    for p in (target, portable):
        print("ARTIFACT {} {} {}".format(
            p.name, p.stat().st_size, hashlib.sha256(p.read_bytes()).hexdigest()))
    print("BUILD_ALL_OK")


if __name__ == "__main__":
    main()
