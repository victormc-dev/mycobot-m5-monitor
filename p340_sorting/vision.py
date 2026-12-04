# coding=utf-8
"""ArUco 视觉：拆垛多块识别 + 码垛单块位姿（整合自 Unstacking_Camera / Palletizing_Camera）。

原版两个相机类几乎一样，差别只在收尾：
  * 拆垛相机一次识别多块木块，按「先 X 分两组、每组再按 Y 排」输出顺序，
    供拆垛臂从左到右依次抓取；
  * 码垛相机只认第一块，用 solvePnP 的旋转向量解出 yaw，再减 38° 得到吸盘姿态角。

整合后统一成一个类，两种输出用 detect_blocks() / detect_single() 区分。
所有 cv2 / numpy 都是**延迟导入**：没装 opencv 时界面仍能启动，只是视觉按钮报错，
不会因为缺依赖导致整个监控程序打不开。

相机内参与畸变系数沿用原版实测标定值（1280x720，marker 边长 22mm）：

    fx=827.295 fy=824.890 cx=368.877 cy=262.030
    k1=0.21780 k2=-0.56325 p1=0.01165 p2=0.01845 k3=-1.06314

换相机或改分辨率必须重标，否则 x/y 会有几十毫米的系统偏差。
"""

from __future__ import annotations

import time

# 原版标定值（勿随意改动）
CAMERA_MATRIX = ((827.29511682, 0.0, 368.87666292),
                 (0.0, 824.88958537, 262.03016541),
                 (0.0, 0.0, 1.0))
DIST_COEFFS = (0.21780081, -0.56324781, 0.01165061, 0.01845253, -1.0631406)
MARKER_LEN_M = 0.022          # 22mm 码
YAW_OFFSET = 38.0             # 原版：yaw_angle -= 38（吸盘与码面夹角）
SETTLE_FRAMES = 40            # 原版拆垛 41 帧、码垛 101 帧取稳定值，这里统一 40 帧


def deps_ready():
    """返回 (是否可用, 说明)。缺 opencv/numpy 时给出可复制的安装命令。"""
    try:
        import cv2  # noqa: F401
    except ImportError:
        return False, ("未安装 opencv-python，视觉分拣不可用。安装："
                       "pip install opencv-python numpy -i https://pypi.tuna.tsinghua.edu.cn/simple")
    try:
        import numpy  # noqa: F401
    except ImportError:
        return False, "未安装 numpy，视觉分拣不可用。安装：pip install numpy"
    if not hasattr(cv2, "aruco"):
        return False, "当前 opencv 不含 aruco 模块（需 opencv-contrib-python）"
    return True, "opencv 可用"


def normalize_yaw(euler_z):
    """把相机解出的 yaw 归一到 ±90 再减 38°，最后取反（原版顺序，不能换）。

    原版三次变换：`euler_z → 归一 ±90 → -38 → 返回值取反`。
    euler_z=0（码面正对）时应得到 +38，这是吸盘对齐时的基准姿态角。
    """
    yaw = float(euler_z)
    if yaw < -90:
        yaw += 90
    elif yaw > 90:
        yaw -= 90
    return round(-(yaw - YAW_OFFSET), 2)


def order_blocks(rows):
    """拆垛排序：先按 X 排序，前 3 块与后 3 块各自按 Y 升序，再合并。

    rows: [[id, x, y, z], ...]（单位 mm）。返回同结构列表。
    原版用 numpy argsort 实现，这里用纯 Python，便于无 numpy 环境自检。
    """
    ordered = sorted(rows, key=lambda r: r[1])          # 按 X
    head = sorted(ordered[:3], key=lambda r: r[2])      # 左组按 Y
    tail = sorted(ordered[3:], key=lambda r: r[2])      # 右组按 Y
    return [list(r) for r in (head + tail)]


class ArucoCamera:
    """USB 相机 + ArUco(DICT_6X6_250)。preview=True 时弹 cv2 窗口（调试用）。"""

    def __init__(self, index=0, pump_x=0.0, pump_y=0.0, preview=False, settle=SETTLE_FRAMES):
        self.index = int(index)
        self.pump_x = float(pump_x)
        self.pump_y = float(pump_y)
        self.preview = preview
        self.settle = int(settle)
        self.cap = None
        self.detector = None
        self._np = None
        self._cv = None
        self.last_error = ""

    # ---- 生命周期
    def open(self):
        ok, msg = deps_ready()
        if not ok:
            raise RuntimeError(msg)
        import cv2
        import numpy as np
        self._cv, self._np = cv2, np
        self.cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(self.index)     # 非 Windows / 无 DSHOW 时回退
        if not self.cap.isOpened():
            raise RuntimeError("相机 {} 打开失败（被其他程序占用或序号不对）".format(self.index))
        params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250), params)
        return self

    def close(self):
        self.destroy_window()
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:
            pass
        self.cap = None

    def destroy_window(self):
        if self.preview and self._cv is not None:
            try:
                self._cv.destroyAllWindows()
            except Exception:
                pass

    # ---- 单帧
    def read_frame(self):
        """只取一帧原始 BGR 图，不识别（界面实时画面用，走这条最省 CPU）。"""
        if self.cap is None:
            raise RuntimeError("相机未打开")
        ok, img = self.cap.read()
        if not ok:
            raise RuntimeError("取图失败，检查相机连接")
        return img

    def analyze(self, img):
        """对给定帧做一次识别，返回 (rows, corners, ids)。

        rows 每项 [id, u, v, x, y, z, rvec]：u/v 是**像素中心**（四角均值），
        x/y/z 是相机坐标 mm。界面拿 u/v 画十字与算中心偏差，拿 x/y/z 做补偿换算。
        """
        cv = self._cv
        gray = cv.cvtColor(img, cv.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        rows = []
        if ids is not None and len(corners) > 0:
            for i in range(len(ids)):
                rvec, tvec = self._solve(corners[i])
                pos = tvec.flatten()
                pts = corners[i].reshape(-1, 2)
                rows.append([int(ids[i][0] if hasattr(ids[i], "__len__") else ids[i]),
                             round(float(pts[:, 0].mean()), 1),
                             round(float(pts[:, 1].mean()), 1),
                             round(float(pos[0]) * 1000.0, 2),
                             round(float(pos[1]) * 1000.0, 2),
                             round(float(pos[2]) * 1000.0, 2), rvec])
        return rows, corners, ids

    def grab(self):
        """抓一帧并识别全部码，返回 [[id, x, y, z, rvec], ...]（mm，未做吸盘补偿）。"""
        if self.cap is None:
            raise RuntimeError("相机未打开")
        img = self.read_frame()
        rows, corners, ids = self.analyze(img)
        if corners is not None and len(corners) > 0:
            self._cv.aruco.drawDetectedMarkers(img, corners, ids)
        if self.preview:
            try:
                self._cv.imshow("sorting-camera-{}".format(self.index), img)
                self._cv.waitKey(1)
            except Exception:
                self.preview = False
        return [[r[0], r[3], r[4], r[5], r[6]] for r in rows]

    def _solve(self, corner):
        """solvePnP：替代 opencv 4.7 起移除的 estimatePoseSingleMarkers。"""
        cv, np = self._cv, self._np
        half = MARKER_LEN_M / 2.0
        obj = np.array([[-half, half, 0], [half, half, 0],
                        [half, -half, 0], [-half, -half, 0]], dtype=np.float64)
        pts = np.array(corner, dtype=np.float64).reshape(-1, 2).reshape(4, 1, 2)
        _, rvec, tvec = cv.solvePnP(obj, pts, np.array(CAMERA_MATRIX),
                                    np.array([DIST_COEFFS]))
        return rvec, tvec

    def _compensate(self, rows):
        """吸盘补偿：与原版一致（y -= pump_y，x += pump_x），只在输出前做一次。"""
        for r in rows:
            r[1] = round(r[1] + self.pump_x, 2)
            r[2] = round(r[2] - self.pump_y, 2)
        return rows

    # ---- 业务识别
    def detect_blocks(self, timeout=6.0):
        """拆垛：连续识别直到凑够 6 块并稳定 settle 帧，返回排序后的 6 块。"""
        deadline = time.time() + timeout
        last_n = 0
        stable = 0
        while time.time() < deadline:
            rows = self.grab()
            if len(rows) >= 6:
                if len(rows) == last_n:
                    stable += 1
                else:
                    stable, last_n = 0, len(rows)
                if stable >= self.settle:
                    return self._compensate(order_blocks([r[:4] for r in rows]))
            else:
                stable, last_n = 0, len(rows)
            time.sleep(0.01)
        raise RuntimeError("6 秒内未识别到 6 个以上 ArUco 码（识别到 {} 个）".format(last_n))

    def detect_single(self, timeout=6.0):
        """码垛：识别第一块，稳定 settle 帧后返回 (x, y, yaw, id)。"""
        deadline = time.time() + timeout
        stable = 0
        last_id = None
        while time.time() < deadline:
            rows = self.grab()
            if rows:
                first = rows[0]
                if first[0] == last_id:
                    stable += 1
                else:
                    stable, last_id = 0, first[0]
                if stable >= self.settle:
                    yaw = self._yaw_of(first[4])
                    self._compensate([first])       # 与 detect_blocks 保持同一补偿
                    return first[1], first[2], yaw, first[0]
            else:
                stable, last_id = 0, None
            time.sleep(0.01)
        raise RuntimeError("{} 秒内未识别到 ArUco 码".format(timeout))

    def _yaw_of(self, rvec):
        cv, np = self._cv, self._np
        rot, _ = cv.Rodrigues(np.reshape(np.array(rvec, dtype=np.float64), (3, 1)))
        euler = cv.RQDecomp3x3(rot)[0]
        return normalize_yaw(euler[2])


# ------------------------------------------------------------ 中心校准 / 叠加
def mm_per_px(z_mm, axis="x"):
    """像素偏差换算成毫米的比例：z / f（f 取标定内参 fx 或 fy）。

    相机正对工作面时，1 像素 ≈ z/f 毫米。木板在 300mm 处时约 0.36mm/px。
    """
    f = CAMERA_MATRIX[0][0] if axis == "x" else CAMERA_MATRIX[1][1]
    return abs(float(z_mm)) / f


def center_offset(rows, calib=None, img_size=None):
    """算出「校准中心 → 参考码中心」的偏差。

    rows: analyze() 的输出（含 u/v）；calib: (u, v) 校准中心，None 时用画面几何中心；
    img_size: (宽, 高)，用于缺省中心。

    返回 dict 或 None：{id, u, v, du_px, dv_px, du_mm, dv_mm, z}。
    参考码取「离校准中心最近」的那块，避免多点时拿错。
    """
    if not rows:
        return None
    if calib is None:
        if not img_size:
            return None
        calib = (img_size[0] / 2.0, img_size[1] / 2.0)
    cu, cv_ = float(calib[0]), float(calib[1])
    ref = min(rows, key=lambda r: (r[1] - cu) ** 2 + (r[2] - cv_) ** 2)
    du, dv = ref[1] - cu, ref[2] - cv_
    z = float(ref[5])
    kx, ky = mm_per_px(z, "x"), mm_per_px(z, "y")
    return {"id": ref[0], "u": ref[1], "v": ref[2],
            "du_px": round(du, 1), "dv_px": round(dv, 1),
            "du_mm": round(du * kx, 2), "dv_mm": round(dv * ky, 2), "z": round(z, 1)}


def overlay(img, rows, calib=None, cross=True):
    """在画面上画：画面中心十字（绿）、校准中心十字（黄）、码中心圆点 + ID（红）。

    直接改传进来的 img（OpenCV BGR），返回同一张图，便于链式调用。
    """
    if img is None:
        return img
    try:
        import cv2
    except ImportError:
        return img
    h, w = img.shape[:2]
    # 叠加大一号：画面缩到 430px 宽时仍看得清（1280 → 430 约 1/3）
    if cross:
        cx, cy = w // 2, h // 2
        cv2.line(img, (cx - 30, cy), (cx + 30, cy), (0, 220, 0), 2)
        cv2.line(img, (cx, cy - 30), (cx, cy + 30), (0, 220, 0), 2)
        cv2.putText(img, "frame center", (cx + 36, cy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 220, 0), 2, cv2.LINE_AA)
    if calib is not None:
        u, v = int(calib[0]), int(calib[1])
        cv2.line(img, (u - 26, v), (u + 26, v), (0, 200, 255), 3)
        cv2.line(img, (u, v - 26), (u, v + 26), (0, 200, 255), 3)
        cv2.circle(img, (u, v), 20, (0, 200, 255), 2)
    for r in rows or ():
        u, v = int(r[1]), int(r[2])
        cv2.circle(img, (u, v), 10, (60, 60, 255), -1)
        cv2.putText(img, "#{}".format(r[0]), (u + 14, v - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (60, 60, 255), 2, cv2.LINE_AA)
    return img


def to_rgb(img):
    """BGR → RGB（给 PIL / tkinter 用）；没有 cv2 时按通道翻转兜底。"""
    try:
        import cv2
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    except ImportError:
        return img[:, :, ::-1]



# ---------------------------------------------------------------- 自检
def vision_selftest():
    """不需要相机：只验证排序、yaw 归一化与依赖探测。"""
    rows = [[1, 30.0, 120.0, 320.0], [2, 10.0, 60.0, 320.0], [3, 50.0, 90.0, 320.0],
            [4, 30.0, 120.0, 350.0], [5, 10.0, 60.0, 350.0], [6, 50.0, 90.0, 350.0]]
    out = order_blocks(rows)
    # 按 X 升序排完是 [2,5,1,4,3,6]；前 3 块（2,5,1）与后 3 块（4,3,6）各自按 Y 升序。
    # 注意：原版就是「先切前 3 / 后 3 再各自排 Y」，不是按列分组，这里保持一致。
    assert [r[0] for r in out[:3]] == [2, 5, 1], "左组顺序错误: {}".format([r[0] for r in out[:3]])
    assert [r[0] for r in out[3:]] == [3, 6, 4], "右组顺序错误: {}".format([r[0] for r in out[3:]])

    # yaw：先归一到 ±90 再减 38，最后取反（原版 print 的 -yaw_angle）
    assert normalize_yaw(0) == 38.0, "yaw 基准应为 +38"
    assert normalize_yaw(120) == 8.0, "yaw>90 应先减 90"
    assert normalize_yaw(-120) == 68.0, "yaw<-90 应先加 90"
    assert normalize_yaw(10) == 28.0

    ok, msg = deps_ready()
    assert isinstance(ok, bool) and msg, "依赖探测应返回说明文本"
    return True


__all__ = ["ArucoCamera", "CAMERA_MATRIX", "DIST_COEFFS", "MARKER_LEN_M",
           "deps_ready", "normalize_yaw", "order_blocks", "vision_selftest"]
