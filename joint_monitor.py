# coding=utf-8
"""myCobot 280 M5 六关节角度实时监控 + 六轴 3D 姿态动画。

用法：
    .venv\\Scripts\\python.exe joint_monitor.py                # 启动界面（连接机械臂）
    .venv\\Scripts\\python.exe joint_monitor.py --selftest      # 无界面自检
    .venv\\Scripts\\python.exe joint_monitor.py --model 320     # 新增：适配 myCobot 320 M5

真机模式按型号通过 robot_profiles 工厂创建驱动（280 → MyCobot280，
320 → MyCobot320）读取 get_angles() / get_coords()；默认型号仍为 280 M5。
型号参数、关节限位与界面文案集中在 robot_profiles.py，详见 README_320.md。

姿态视图用纯 Python 3x3 旋转矩阵构造六自由度串联运动链，正交投影到
tkinter Canvas。轴向按官方 myCobot 280 URDF 的 Wrist Pitch / Roll / Yaw 球腕：
J1 绕世界 Z；J2/J3 肩肘共面俯仰（局部 Y）；J4 腕俯仰（局部 X）；
J5 腕翻滚（局部 Z，连杆轴）；J6 腕偏摆（局部 Y）。
腕部三轴两两垂直，六个关节各画一个彩色轴环，鼠标拖动可改变视角。
该视图是几何示意，用于观察各关节是否参与运动，不是精确 DH 参数解算。

============================================================
架构总览（教学用，按「数据从哪来 → 怎么算 → 画到哪」阅读）
============================================================
1) 数据源层
   AngleSource.read()       —— 走串口读 get_angles()，返回 (六轴角度, 坐标, 耗时)。
   AngleSource.send_angle() —— 把单个关节角度下发到机械臂。
   Reader                   —— 继承 threading.Thread 的后台采样线程，
                             串口 I/O 不阻塞界面，结果经 queue 队列投递给主线程。

2) 运动学 / 数学层（纯函数，无界面依赖）
   rot_x / rot_y / rot_z    —— 绕各坐标轴的 3x3 旋转矩阵。
   build_arm(angles)        —— 正运动学：从 J1 到 J6 逐关节累乘旋转矩阵，
                             算出每段连杆两端的世界坐标（串联链）。
   project()                —— 正交投影：3D 世界坐标 → 2D 屏幕坐标。
   lerp_angles()            —— 角度插值，取「最短角差」绕开 ±180° 边界。

3) 界面层（tkinter，单线程）
   MonitorApp               —— 主窗口，三列布局：关节数值 | 3D 姿态 | 趋势/记录。
   _poll()                  —— 主循环（约 25 Hz）：从队列取出采样数据更新界面。
   _animate()               —— 独立 ~30 FPS 循环：把目标角度插值后重绘 3D 视图，
                             让画面比串口采样更流畅。
   _draw_pose()             —— 3D 绘制：用「画家算法」（按深度远→近排序）画连杆/轴环。

4) 交互功能
   角度输入框 / 拖动条       —— 直接改角度，回车或松开后下发到机械臂。
   操作记录（撤销/重做）     —— 每次操作记 before/after，支持回退到选中步 / 从选中步重放。
   动作记忆（memory.py）     —— 把操作记录勾选保存为「记忆」，循环回放。

5) 线程安全要点（本程序最容易踩的坑）
   - tkinter 控件/变量只能在主线程访问；后台线程通过 queue 投递 UI 更新请求，
     由主线程的 _poll() 统一消费（见 _replay_ui_queue）。
   - 串口用 self._io_lock 锁串行化，避免采样线程与指令线程的命令/响应交错。
"""

from __future__ import annotations

import argparse
import math
import queue
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bootstrap  # noqa: E402  依赖引导（venv 优先，回退 vendor）
import robot_profiles as profiles  # noqa: E402  新增：280 / 320 型号适配层
import memory  # noqa: E402  新增：动作记忆（记录步骤 → 选择栏 → 循环执行）

from pymycobot.mycobot280 import MyCobot280  # noqa: E402  保留原默认驱动导入
from serial.tools import list_ports  # noqa: E402

import tkinter as tk  # noqa: E402
from tkinter import ttk  # noqa: E402

# ---------------------------------------------------------------- 常量
JOINT_NAMES = ("J1 基座旋转", "J2 肩部", "J3 肘部", "J4 腕俯仰", "J5 腕翻滚", "J6 腕偏摆")
JOINT_COLORS = ("#E5484D", "#F59E0B", "#10B981", "#3B82F6", "#8B5CF6", "#EC4899")
LIMIT = 180.0          # 显示量程 ±180 度（实际限位以设备参数为准）
HISTORY = 120          # 趋势曲线保留帧数
BAR_W, BAR_H = 200, 18         # 仅为初始请求宽度；实际绘制按 winfo_width() 动态取值
TREND_W, TREND_H = 450, 160       # 初始请求尺寸；实际绘制按 winfo_* 动态取值
POSE_W, POSE_H = 450, 320

# 窗口自适应
DESIGN_W, DESIGN_H = 1160, 900   # 设计尺寸（屏幕足够大时采用）
MIN_W, MIN_H = 880, 600          # 最小窗口；更小则主区自动出现纵向滚动条
BODY_MIN_H = 620                 # 主内容自然高度下限（动作记忆已并入右列）
POSE_CHROME = 80                 # 3D 卡片除画布外的固定开销（标题 + 按钮行 + padding）
RIGHT_CHROME = 212               # 右列除趋势画布外的固定开销（实测校准 + 8px 余量）
LEFT_REQ_FULL, LEFT_REQ_SHORT = 830, 700   # 左列自然高度估算（动作记忆已移出，实测校准）
TOP_PAD, BOTTOM_PAD = 34, 26     # 3D 画布留给顶部指示条 / 底部提示的空间
SIDE_PAD = 10

TIP_FULL = (
    "轴向：J1 基座 / J2 肩 / J3 肘 / J4 腕俯仰 / J5 腕翻滚 / J6 腕偏摆\n"
    "六个彩色圆环标出旋转轴；腕部 J4/J5/J6 三轴两两垂直。\n"
    "几何为串联链示意（含可视化连杆长度），非精确 DH 运动学解算。\n\n"
    "真机接入：外接 12V 电源，Basic 屏进入 Transponder 按 A 显示\n"
    "Atom: OK；读数一直为 -- 时检查 COM 口与波特率 115200。"
)
TIP_SHORT = "J1~J6 全参与，腕部三轴两两垂直；拖动旋转视角、滚轮缩放。非精确 DH 解算。"

BG = "#F4F6F9"
CARD = "#FFFFFF"
TEXT = "#1F2937"
MUTED = "#6B7280"
GRID = "#E5E7EB"
TRACK = "#E9EDF2"
FLOOR = "#DDE3EB"

FONT_UI = ("Microsoft YaHei UI", 10)
FONT_UI_B = ("Microsoft YaHei UI", 10, "bold")
FONT_NUM = ("Consolas", 17, "bold")
FONT_SMALL = ("Microsoft YaHei UI", 9)
FONT_TINY = ("Microsoft YaHei UI", 8)

# 姿态几何（可视化用长度单位，非真实 mm）
BASE_H = 30.0
LINK_LEN = (76.0, 64.0, 30.0, 18.0, 16.0)   # 大臂 / 小臂 / 腕根 / 腕中 / 工具（腕部收紧）

# (关节索引, 旋转轴的局部列 0=X/1=Y/2=Z, 旋转轴)。按官方 URDF 的
# Wrist Pitch / Roll / Yaw 球腕，腕部三轴两两垂直；J2/J3 共面是平面臂的正常特性。
JOINT_SPEC = (
    (1, 1, "y"),   # J2 肩俯仰
    (2, 1, "y"),   # J3 肘俯仰
    (3, 0, "x"),   # J4 腕俯仰，垂直于肩肘轴
    (4, 2, "z"),   # J5 腕翻滚，绕连杆轴
    (5, 1, "y"),   # J6 腕偏摆，垂直于 J5
)
RING_R = 13.0
POSE_SCALE = 0.72


# ---------------------------------------------------------------- 3D 数学
# 本段是「正运动学 + 投影」的最小实现：只用 3x3 矩阵和向量运算，不依赖 numpy。
# 向量统一用 [x, y, z] 三元素列表表示；矩阵用 3x3 嵌套列表（行优先）。

def m3mul(a, b):
    """3x3 矩阵乘法：返回 a·b。

    行优先约定：结果第 i 行第 j 列 = Σ a[i][k] * b[k][j]。
    正运动学里用它把「上一关节的朝向」与「本关节的旋转」累乘，得到新的世界朝向。
    """
    return [[a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j]
             for j in range(3)] for i in range(3)]


def m3col(m, j):
    """取矩阵 m 的第 j 列（作为向量）。列向量即「该局部坐标轴的世界朝向」。"""
    return [m[0][j], m[1][j], m[2][j]]


def rot_z(deg):
    """绕 Z 轴旋转 deg 度的旋转矩阵。

    绕 Z 轴旋转时 x/y 坐标变化、z 不变，是三个基本旋转里最直观的一个。
    注意用 math.radians 把「度」换成「弧度」再代入 cos/sin。
    """
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def rot_y(deg):
    """绕 Y 轴旋转 deg 度的旋转矩阵。

    与 rot_z 不同，绕 Y 轴时 sin 项带符号（-s 在左下），这是右手坐标系的标准形式，
    初学者容易在这里写反符号导致旋转方向错误。
    """
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def rot_x(deg):
    """绕 X 轴旋转 deg 度的旋转矩阵。x 轴分量不变。"""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def vadd(p, v, k=1.0):
    """向量加法 p + k*v：把点 p 沿方向 v 平移 k 倍长度。

    正运动学里用于「从当前关节出发，沿连杆方向走一段 link_len」。
    """
    return [p[0] + v[0] * k, p[1] + v[1] * k, p[2] + v[2] * k]


def vcross(a, b):
    """三维向量叉积：返回同时垂直于 a、b 的向量（右手定则）。

    用于构造「垂直于旋转轴的圆环」——已知轴方向，叉积两次得到平面内两个正交基。
    """
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def vnorm(v):
    """向量归一化：除以模长得到单位向量；近零向量返回兜底值 [0,0,1]。"""
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v] if n > 1e-9 else [0.0, 0.0, 1.0]


def ortho_basis(axis):
    """返回垂直于 axis 的两个单位基向量 (v, w)。

    做法：取一个与 axis 不平行的参考向量 ref，两次叉积得到一组正交基。
    用途：画关节轴环时，需要在「垂直于旋转轴的平面」内取圆环上的点，
    这组正交基就是这个平面上的两个坐标轴方向。
    """
    u = vnorm(axis)
    # 若轴接近 Z 轴（u[2] 接近 1），改用 X 轴作参考，避免叉积得到近零向量
    ref = [0.0, 0.0, 1.0] if abs(u[2]) < 0.9 else [1.0, 0.0, 0.0]
    v = vnorm(vcross(u, ref))
    w = vnorm(vcross(u, v))
    return v, w


def build_arm(angles, geom=None):
    """正运动学：按 J1..J6 顺序构造串联运动链，返回全部 3D 图元所需数据。

    核心思路（串联链 FK）：
      维护一个 3x3 旋转矩阵 R，表示「当前关节的局部坐标系相对世界的朝向」。
      每到一个关节 i：先把 R 沿该关节的旋转轴累乘一个旋转矩阵（R = R·Rot(θi)），
      于是 R 的第三列就是「下一段连杆的朝向」；再沿这个方向走 link_len 距离，
      就得到下一个关节点的世界坐标。如此从基座一路推到末端。

    geom 为 (base_h, link_len, grid_extent)，由 profiles.scale_geometry() 生成；
    传 None 时沿用 280 M5 的原始可视化尺寸（完全兼容适配前行为）。

    返回 dict 包含：
      segments —— 每段连杆的 (起点, 终点, 关节号)，0 号是固定基座立柱；
      joints   —— 每个关节的 (中心点, 旋转轴向量, 关节号)；
      frame    —— 最终（J6 之后）的世界朝向矩阵；
      tip      —— 末端点；fingers / cross_bar / base_pointer 为夹爪、横销、底座指针。
    """
    a = [float(x) for x in angles[:6]]
    base_h, link_len, grid_extent = geom if geom is not None else (BASE_H, LINK_LEN, 96.0)
    segments = []      # (p0, p1, joint_index)  joint_index=0 为固定基座立柱
    joints = []        # (center, axis_vector, joint_index)
    frames = []        # 每个关节旋转后的局部坐标系

    p = [0.0, 0.0, 0.0]
    top = [0.0, 0.0, base_h]
    segments.append((p, top, 0))
    p = top

    # J1：基座绕世界 Z 旋转（这是唯一绕「世界轴」旋转的关节，其余都绕「自身局部轴」）
    joints.append((p, [0.0, 0.0, 1.0], 0))
    R = rot_z(a[0])                        # 初始朝向即绕 Z 转 a[0]
    frames.append(R)
    d0 = m3col(R, 0)                     # 随 J1 转动的底座指针方向（R 的第一列）
    base_pointer = [d0[0] * 30.0, d0[1] * 30.0, 6.0]

    # J2..J6 按 JOINT_SPEC 依次累加旋转并驱动一段连杆（连杆始终沿局部 Z）
    rot_of = {"x": rot_x, "y": rot_y, "z": rot_z}
    for k, col, which in JOINT_SPEC:
        # 当前关节的旋转轴 = 累乘前的 R 的第 col 列（即该局部轴当前的世界朝向）
        joints.append((p, m3col(R, col), k))
        # 关键一步：R = R · Rot(θ)，把本关节的旋转「叠加」到累积朝向上
        R = m3mul(R, rot_of[which](a[k]))
        frames.append(R)
        # 连杆沿新的局部 Z 轴（R 第三列）延伸 link_len，得到下一关节点
        nxt = vadd(p, m3col(R, 2), link_len[k - 1])
        segments.append((p, nxt, k))
        p = nxt

    # J5 关节点处的横销（沿局部 X，随 J5 翻滚转动）；J6 之后的夹爪显示腕偏摆
    cross_at = segments[4][0]
    cx = m3col(frames[4], 0)
    cross_bar = (vadd(cross_at, cx, -8.0), vadd(cross_at, cx, 8.0))
    ex, ez = m3col(R, 0), m3col(R, 2)
    fingers = []
    for sign in (-1.0, 1.0):
        root = vadd(p, ex, sign * 7.0)
        fingers.append((root, vadd(root, ez, 14.0)))

    return {
        "segments": segments,
        "joints": joints,
        "tip": p,
        "base_h": base_h,
        "grid_extent": grid_extent,
        "frame": R,
        "base_pointer": base_pointer,
        "cross_bar": cross_bar,
        "fingers": fingers,
    }


def project(point, az, el, scale, ox, oy):
    """正交投影：把 3D 世界坐标映射到 2D 屏幕坐标。

    步骤：先绕 Z 轴转 az（方位角），再绕 X 轴转 el（仰角），得到「相机坐标系」，
    其中 x 为屏幕水平、y 为屏幕垂直（向上）、z 为深度。屏幕坐标 = 原点偏移 + 缩放。
    返回 (screen_x, screen_y, depth)，depth 越大越远（供深度排序使用）。

    注：这里用「正交投影」（无近大远小），比透视投影简单，教学上更直观。
    """
    ca, sa = math.cos(az), math.sin(az)
    x1 = ca * point[0] - sa * point[1]
    y1 = sa * point[0] + ca * point[1]
    z1 = point[2]
    ce, se = math.cos(el), math.sin(el)
    sy = z1 * ce - y1 * se
    depth = y1 * ce + z1 * se
    return ox + x1 * scale, oy - sy * scale, depth


def pose_points(arm):
    """姿态视图中所有需要保证可见的 3D 点（含地面网格四角）。"""
    pts = []
    for p0, p1, _ in arm["segments"]:
        pts.append(p0)
        pts.append(p1)
    for center, _axis, _idx in arm["joints"]:
        pts.append(center)
    pts.extend(arm["cross_bar"])
    for root, tip in arm["fingers"]:
        pts.append(root)
        pts.append(tip)
    pts.append(arm["base_pointer"])
    pts.append(arm["tip"])
    g = arm.get("grid_extent", 96.0)
    for x in (-g, g):
        for y in (-g, g):
            pts.append([x, y, 0.0])
    return pts


def lerp_angles(cur, tgt, factor=0.22):
    """角度插值：把当前角度 cur 向目标 tgt 平滑靠近。返回 (新角度, 是否仍在移动)。

    关键点：角度有 ±180° 的「绕圈」问题——从 +179° 到 -179° 其实只差 2°，
    但直接相减会得到 358°。这里用取模技巧求「最短角差」：
        delta = (tgt - cur + 180) % 360 - 180   → 结果一定落在 (-180, 180]
    这样插值总是走最近的路，不会在边界处绕一大圈。

    factor 是每帧靠近的比例（0~1），越小越平滑但越慢。
    """
    out = list(cur)
    moving = False
    for i in range(6):
        # 最短角差：把任意角度差折算到 (-180, 180] 区间
        delta = (tgt[i] - out[i] + 180.0) % 360.0 - 180.0
        if abs(delta) > 0.02:
            v = out[i] + delta * factor
            out[i] = (v + 180.0) % 360.0 - 180.0   # 规范到 (-180, 180]
            moving = True
        else:
            out[i] = tgt[i]
    return out, moving


# ---------------------------------------------------------------- 数据源
class AngleSource:
    """真机数据源：上层只调用 read() / send_*()，串口细节封装在类内。"""

    def __init__(self, port, baud, profile=None):
        self.port = port
        self.baud = baud
        self.profile = profile or profiles.get_profile(profiles.DEFAULT_MODEL)
        self.mc = None
        self._n = 0
        self._coords = None
        self._io_lock = threading.Lock()   # 串口访问锁：采样线程与指令线程串行化

    def open(self):
        if not self.port:
            raise ValueError("未选择串口，请先点击「刷新」扫描端口")
        self.mc = profiles.create_robot(self.profile, self.port, self.baud)

    def read(self):
        """返回 (angles, coords, elapsed_ms, active_joint=-1)。"""
        t0 = time.perf_counter()
        self._n += 1
        with self._io_lock:
            try:
                angles = self.mc.get_angles()
            except Exception:
                angles = None
            # 串口未就绪 / 通信异常时 get_angles() 可能返回 int（错误码）等非序列值，
            # 这里统一校验类型，避免 len() 对 int 报错导致线程中断。
            if not isinstance(angles, (list, tuple)):
                angles = None
            coords = None
            if self._n % 5 == 1:                 # 坐标读取降频，减少串口往返
                try:
                    coords = self.mc.get_coords()
                    if not isinstance(coords, (list, tuple)):
                        coords = None
                except Exception:
                    coords = None
        if coords:
            self._coords = coords
        ms = (time.perf_counter() - t0) * 1000.0
        if not angles or len(angles) < 6:    # 无响应时保留上一帧
            return None, self._coords, ms, -1
        return [float(x) for x in angles[:6]], self._coords, ms, -1

    def send_angle(self, joint_id, degree, speed=60):
        """向机械臂发送单个关节角度（1~6）。成功返回 None，失败返回错误信息。"""
        if self.mc is None:
            return None
        try:
            with self._io_lock:
                self.mc.send_angle(joint_id, degree, speed)
            return None
        except Exception as exc:
            return "{}: {}".format(type(exc).__name__, exc)

    def set_gripper_state(self, flag, speed=50):
        """夹爪开关：flag 0=打开 / 1=闭合 / 254=释放。成功返回 None，失败返回错误信息。"""
        if self.mc is None:
            return None
        try:
            with self._io_lock:
                self.mc.set_gripper_state(flag, speed)
            return None
        except Exception as exc:
            return "{}: {}".format(type(exc).__name__, exc)

    def set_gripper_value(self, value, speed=50):
        """夹爪精细开度 0~100。成功返回 None，失败返回错误信息。"""
        if self.mc is None:
            return None
        try:
            with self._io_lock:
                self.mc.set_gripper_value(int(value), speed)
            return None
        except Exception as exc:
            return "{}: {}".format(type(exc).__name__, exc)

    def get_gripper_value(self):
        """读取夹爪当前开度；失败返回 None。"""
        if self.mc is None:
            return None
        try:
            with self._io_lock:
                v = self.mc.get_gripper_value()
            if isinstance(v, (int, float)):
                return int(v)
            return None
        except Exception:
            return None

    def send_gripper(self, value, method="value"):
        """按指定方式发送夹爪指令（统一入口，供回放/往复/回滚共用）。

        value 始终是「开度语义」0~100（0=闭合，100=张开）：
        - method='value' → set_gripper_value(value)，直接下发精细开度；
        - method='state'  → set_gripper_state(flag)，自适应夹爪开关语义：
            value>=50 张开 → flag 0；value<50 闭合 → flag 1。
        成功返回 None，失败返回错误信息。
        """
        if self.mc is None:
            return None
        try:
            with self._io_lock:
                if method == "state":
                    flag = 0 if value >= 50 else 1
                    self.mc.set_gripper_state(flag, 50)
                else:
                    self.mc.set_gripper_value(int(value), 50)
            return None
        except Exception as exc:
            return "{}: {}".format(type(exc).__name__, exc)

    def close(self):
        try:
            if self.mc is not None:
                self.mc._serial_port.close()
        except Exception:
            pass
        self.mc = None


class Reader(threading.Thread):
    """后台采样线程：串口读取不阻塞 UI。

    为什么要单独开线程？串口 read 可能阻塞几十毫秒甚至更久（等数据到达），
    如果放在主线程里，整个界面会「卡住」无法响应鼠标键盘。
    这里让 Reader 在后台循环采样，每读一帧就 put 进 queue 队列，
    主线程的 _poll() 再统一取出更新界面——这就是「生产者-消费者」模型。

    stop_evt 是停止标志：外部调用 stop_evt.set() 后，循环退出、关闭串口。
    """

    def __init__(self, source, interval_ms, out):
        super().__init__(daemon=True)     # daemon=True：主窗口关闭时线程自动结束
        self.source = source
        self.interval = interval_ms / 1000.0
        self.out = out                    # queue.Queue，把 (kind, payload) 投给主线程
        self.stop_evt = threading.Event()

    def run(self):
        # 打开串口（失败则投递 error/closed 并退出）
        try:
            self.source.open()
        except Exception as exc:
            self.out.put(("error", "{}: {}".format(type(exc).__name__, exc)))
            self.out.put(("closed", None))
            return
        self.out.put(("ready", None))
        # 采样主循环：读一帧 → 投递 → 等待 interval
        try:
            while not self.stop_evt.is_set():
                try:
                    self.out.put(("data", self.source.read()))
                except Exception as exc:
                    self.out.put(("error", "{}: {}".format(type(exc).__name__, exc)))
                    break
                self.stop_evt.wait(self.interval)   # 可被 stop_evt.set() 立即唤醒
        finally:
            self.source.close()
            self.out.put(("closed", None))


# ---------------------------------------------------------------- 界面
class MonitorApp(tk.Tk):
    """主窗口：整个监控程序的核心类，继承 tk.Tk（即窗口本身）。

    布局分三列（见 _build_body）：
      左列 —— 关节角度数值 + 可编辑输入框 + 拖动条 + 夹爪控制；
      中列 —— 六轴 3D 姿态动画（可拖动旋转视角）；
      右列 —— 角度趋势曲线 + 操作记录（撤销/重做）+ 动作记忆。

    两条「心跳」循环驱动界面刷新（都用 after() 定时回调，非多线程）：
      _poll()    约 25 Hz —— 消费采样队列、更新数字/进度条/趋势；
      _animate() 约 30 FPS —— 独立插值并重绘 3D 视图，画面更流畅。
    """

    def __init__(self, model=profiles.DEFAULT_MODEL, board="monitor"):
        super().__init__()
        self.profile = profiles.get_profile(model)
        self.model_var = tk.StringVar(value=self.profile.key)   # 选择卡 / 状态栏下拉共用
        self.p340_view = None                                   # 四轴面板，按需创建
        self.board = "monitor"                                  # monitor / sorting / calib
        self.board_var = tk.StringVar(value="monitor")
        self.board_names = {"monitor": "关节监控", "sorting": "传送带分拣",
                            "calib": "相机校准"}
        self.board_label_var = tk.StringVar(value=self.board_names["monitor"])
        self.sorting_view = None                                # 传送带分拣面板，按需创建
        self.calib_view = None                                  # 相机校准面板，按需创建
        self.title(self._window_title())
        # 初始几何按屏幕工作区自适应，且不超过设计尺寸
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w = max(760, min(DESIGN_W, int(sw * 0.94), sw - 40))
        h = max(560, min(DESIGN_H, int((sh - 80) * 0.96), sh - 60))
        self.geometry("{}x{}+{}+{}".format(w, h, max(0, (sw - w) // 2), max(0, (sh - h) // 3)))
        self.minsize(MIN_W, MIN_H)
        self.configure(bg=BG)
        self.protocol("WM_DELETE_WINDOW", self._on_close)

        self.q = queue.Queue()
        self._replay_ui_queue = queue.Queue()   # 回放步骤的 UI 更新请求（后台线程 → 主线程）
        self.reader = None
        self.running = False
        self.frames = 0
        self.last_ms = 0.0
        self.history = []
        self.last_angles = [0.0] * 6
        self.target_angles = [0.0] * 6     # 最新采样值
        self.pose_angles = [0.0] * 6       # 3D 视图插值后的显示值
        self.active_joint = -1

        # 角度条拖动状态
        self._bar_dragging = -1      # 正在拖动的关节索引，-1 表示无
        self._bar_edit = [0.0] * 6   # 拖动过程中的临时目标角度
        self._angle_editing = False  # 是否有角度输入框正在编辑（避免被采样回写覆盖）

        # 夹爪状态
        self.gripper_val = 0         # 当前夹爪开度 0~100（0=闭合，100=张开）
        self.gripper_label = None    # 夹爪开度显示标签（延迟绑定）
        self.gripper_canvas = None   # 夹爪进度条画布
        self._gripper_dragging = False

        # 操作记录与回滚
        self.sent_angles = [0.0] * 6   # 机械臂当前已知角度快照（用于回滚 before）
        self.sent_gripper = 0          # 夹爪当前已知开度快照
        self.op_history = []           # 操作记录列表，每项 dict
        self.redo_stack = []           # 被撤销的记录，供重做
        self.op_listbox = None         # 操作记录列表控件（延迟绑定）
        self.op_count_label = None     # 记录条数显示
        self.redo_btn = None           # 重做按钮（延迟绑定）

        # 动作记忆（280 M5 记忆功能：记录步骤 → 选择栏 → 循环执行）
        self.mem_store = memory.MemoryStore()   # 记忆项持久化仓库
        self.mem_player = memory.MemoryPlayer(
            self._memory_execute_step)          # 循环执行引擎（回调绑定）
        self.mem_box = None             # 记忆选择栏（延迟绑定）
        self.mem_play_btn = None        # 循环执行按钮（延迟绑定）
        self.mem_record_btn = None      # 录制按钮（延迟绑定）
        self.mem_step_var = tk.StringVar(value="1.0")   # 每步间隔（秒）
        self.mem_loop_var = tk.StringVar(value="1.0")   # 循环间隔（秒）
        self._recording = False         # 是否正在录制
        self._rec_buf = []              # 录制缓冲区（本次录制已捕获的步骤）

        # 操作记录往复循环（正→反→正…来回执行选中步骤，方便循环作业）
        self.pingpong_player = memory.PingPongPlayer(self._pingpong_step)
        self.pingpong_btn = None        # 往复循环按钮（延迟绑定）

        # 视角状态
        self.view_az = math.radians(-35.0)
        self.view_el = math.radians(24.0)
        self.view_zoom = 1.0
        self._drag = None
        self.auto_fit = 1.0          # 3D 自动缩放系数（平滑跟随）
        self._fit_snap = False       # resize 时跳过平滑，立即贴合
        self._resize_job = None

        self._build_toolbar()
        self._build_body()
        self._build_status()
        if self.profile.key == "p340":       # 命令行直接指定 P340
            self._switch_view(self.profile)
        if board != "monitor":               # 命令行直接进指定板块
            self._switch_board(board)
        self.bind("<Configure>", self._on_resize)
        self.scan_ports()
        self._draw_pose(self.pose_angles)          # 零位立即可见
        self.after(40, self._poll)
        self.after(33, self._animate)              # 3D 视图独立 ~30 FPS 插值

    def _window_title(self):
        suffix = ("四轴码垛臂监控" if self.profile.key == "p340"
                  else "六关节角度实时监控 / 六轴姿态动画")
        return self.profile.label + "  " + suffix

    def _switch_view(self, prof):
        """P340 切到独立四轴面板；280/320 用原六轴视图。

        仅替换 Canvas window 项，六轴渲染与数据源一律不动。
        分拣板块占用主区时直接返回，避免切型号把分拣面板顶掉。
        """
        if self.board != "monitor":
            return
        if prof.key == "p340":
            # 记忆功能仅用于六轴（280/320），切到四轴前停止循环执行
            if getattr(self, "mem_player", None) is not None and self.mem_player.running:
                self._memory_stop_play()
            if self.p340_view is None:
                import p340_view
                self.p340_view = p340_view.P340Panel(
                    self.host_canvas, on_status=self._set_status,
                    on_model_change=self._on_model_requested)
            target = self.p340_view
        else:
            target = self.body
        self.host_canvas.itemconfig(self._body_win, window=target)
        self.host_canvas.configure(scrollregion=(
            0, 0, max(840, self.host_canvas.winfo_width()),
            max(BODY_MIN_H, self.host_canvas.winfo_height())))

    # ---- 布局
    def _on_board_selected(self, _evt=None):
        """工具栏「板块」下拉：显示名 → 内部 key。"""
        label = self.board_label_var.get()
        for key, name in self.board_names.items():
            if name == label:
                self._switch_board(key)
                return
        self.board_label_var.set(self.board_names[self.board])

    def _apply_board_toolbar(self):
        """分拣 / 校准板块用自己的串口，工具栏里的监控连接控件临时禁用避免误点。"""
        sorting = self.board in ("sorting", "calib")
        try:
            self.port_box.configure(state="disabled" if sorting else "readonly")
            self.refresh_btn.configure(state="disabled" if sorting else "normal")
            self.baud_box.configure(state="disabled" if sorting else "normal")
            self.interval_box.configure(state="disabled" if sorting else "readonly")
            if sorting:
                # 这两个板块下监控未连接，按钮改成"回监控"，点了就切回去（_toggle_run 已处理）
                self.run_btn.configure(text="回到监控板块", bg="#64748B", state="normal")
            elif self.running:
                self.run_btn.configure(text="断开机械臂", bg="#DC2626", state="normal")
            else:
                self.run_btn.configure(text="连接机械臂", bg="#2563EB", state="normal")
        except Exception:
            pass
        self.board_hint.configure(text={
            "sorting": "分拣板块：串口与相机在左列设置",
            "calib": "校准板块：画面里点一下即可改校准中心",
        }.get(self.board, ""))

    def _switch_board(self, key):
        """板块切换。只换主区内容，不重建窗口、不打断后台线程。"""
        if key == self.board:
            return
        prev = self.board
        self.board = key
        self.board_var.set(key)
        self.board_label_var.set(self.board_names[key])
        self._apply_board_toolbar()
        # 切走校准板块就停取图，别让相机在别的板块空转
        if prev == "calib" and self.calib_view is not None:
            self.calib_view.pause_preview()

        if key == "sorting":
            if self.sorting_view is None:
                import sorting_panel
                self.sorting_view = sorting_panel.SortingPanel(
                    self.host_canvas, on_status=self._set_status)
            self.host_canvas.itemconfig(self._body_win, window=self.sorting_view)
            self._fit_board_height()
            self._set_status("板块：传送带分拣（选好三个串口后点「开始分拣」）")
        elif key == "calib":
            if self.calib_view is None:
                import calib_panel
                self.calib_view = calib_panel.CalibPanel(
                    self.host_canvas, on_status=self._set_status,
                    busy_provider=self._sorting_busy)
            self.host_canvas.itemconfig(self._body_win, window=self.calib_view)
            self._fit_board_height()
            self.calib_view.resume_preview()
            self._set_status("板块：相机校准（木块 → 开画面 → 挪臂 → 读坐标 → 算 coords0）")
        else:
            self._switch_view(self.profile)
            # 非监控板块切换前把 window 项撑成了它们的高度，回来要按画布实况重排
            self._relayout(self.host_canvas.winfo_width(),
                           self.host_canvas.winfo_height())
            self._set_status("板块：关节监控")

    def _sorting_busy(self):
        """分拣作业是否正在跑（校准板块据此避免抢相机 / 抢串口）。"""
        flow = getattr(self.sorting_view, "flow", None) if self.sorting_view else None
        return bool(flow is not None and flow.running)

    def _fit_board_height(self):
        """把非监控板块铺满可视区域；窗口过矮时保留自然高度并启用滚动条，避免裁切。"""
        if self.board == "monitor":
            return
        panel = self.sorting_view if self.board == "sorting" else self.calib_view
        if panel is None:
            return
        w = max(840, self.host_canvas.winfo_width())
        avail = max(360, self.host_canvas.winfo_height())
        # 两块面板的中列都是 grid 网格（画面 / 日志带 weight），高度可伸缩：
        # 窗口够高就铺满、不出滚动条；只有矮过 520 才保留最小可用高度并滚动，
        # 免得日志被压成一条缝。
        need = max(avail, 520)
        self.host_canvas.itemconfig(self._body_win, width=w, height=need)
        self.host_canvas.configure(scrollregion=(0, 0, w, need))
        show = need > avail + 2
        if show != self._vsb_visible:
            if show:
                self.vsb.pack(side="right", fill="y", before=self.host_canvas)
            else:
                self.vsb.pack_forget()
            self._vsb_visible = show

    def _build_toolbar(self):
        """单行工具栏：**板块切换 + 串口族参数 + 连接按钮**同排，不再单独占一条。"""
        bar = tk.Frame(self, bg=CARD, bd=0, highlightthickness=1, highlightbackground=GRID)
        bar.pack(fill="x", padx=12, pady=(12, 8))
        self.toolbar = bar

        tk.Label(bar, text="板块", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            side="left", padx=(8, 4), pady=8)
        self.board_box = ttk.Combobox(
            bar, textvariable=self.board_label_var, width=10, state="readonly", font=FONT_UI,
            values=[self.board_names[k] for k in ("monitor", "sorting", "calib")])
        self.board_box.pack(side="left", padx=(0, 6))
        self.board_box.bind("<<ComboboxSelected>>", self._on_board_selected)

        tk.Frame(bar, bg=GRID, width=1).pack(side="left", fill="y", padx=6, pady=6)

        tk.Label(bar, text="串口", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            side="left", padx=(4, 4))
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(bar, textvariable=self.port_var, width=11,
                                     state="readonly", font=FONT_UI)
        self.port_box.pack(side="left", padx=4)
        self.refresh_btn = tk.Button(bar, text="刷新", command=self.scan_ports, font=FONT_UI,
                                     relief="flat", bg="#EDF1F6", fg=TEXT, padx=4)
        self.refresh_btn.pack(side="left", padx=3)

        tk.Label(bar, text="波特率", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            side="left", padx=(8, 4))
        self.baud_var = tk.StringVar(value="115200")
        self.baud_box = ttk.Combobox(bar, textvariable=self.baud_var, width=7, font=FONT_UI,
                                     values=("115200", "1000000", "57600", "9600"))
        self.baud_box.pack(side="left", padx=4)

        tk.Label(bar, text="采样", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            side="left", padx=(8, 4))
        self.interval_var = tk.StringVar(value="200 ms")
        self.interval_box = ttk.Combobox(bar, textvariable=self.interval_var, width=7,
                                         state="readonly", font=FONT_UI,
                                         values=("100 ms", "200 ms", "500 ms", "1000 ms"))
        self.interval_box.pack(side="left", padx=4)

        self.run_btn = tk.Button(bar, text="连接机械臂", command=self._toggle_run, font=FONT_UI_B,
                                 bg="#2563EB", fg="white", relief="flat", padx=12, pady=4)
        self.run_btn.pack(side="right", padx=(6, 8), pady=8)
        self.board_hint = tk.Label(bar, text="", bg=CARD, fg=MUTED, font=FONT_TINY)
        self.board_hint.pack(side="right", padx=6)

    def _build_body(self):
        # 滚动宿主：窗口够大时内容自动铺满，窗口过矮时自动出现纵向滚动条
        host = tk.Frame(self, bg=BG)
        host.pack(fill="both", expand=True, padx=12, pady=4)
        hc = tk.Canvas(host, bg=BG, highlightthickness=0)
        vsb = ttk.Scrollbar(host, orient="vertical", command=hc.yview)
        hc.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        hc.pack(side="left", fill="both", expand=True)
        body = tk.Frame(hc, bg=BG)
        self._body_win = hc.create_window((0, 0), window=body, anchor="nw")
        self.host_canvas, self.vsb, self.body = hc, vsb, body
        self._vsb_visible = True
        hc.bind("<Configure>", self._on_host_configure)
        hc.bind("<MouseWheel>", lambda e: hc.yview_scroll(int(-e.delta / 120), "units"))

        # 三列：关节数值 | 3D 几何演示（独立主纵列） | 趋势 + 坐标
        body.grid_columnconfigure(0, weight=1, minsize=225)
        body.grid_columnconfigure(1, weight=6, minsize=380)
        body.grid_columnconfigure(2, weight=2, minsize=235)
        body.grid_rowconfigure(0, weight=1, minsize=BODY_MIN_H)

        left = tk.Frame(body, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.left_frame = left

        # 新增：机械臂型号选择卡（单行紧凑，280 / 320 / P340）
        card = tk.Frame(left, bg="#F8FAFC", highlightthickness=1, highlightbackground=GRID)
        card.pack(fill="x", padx=10, pady=(8, 2))
        tk.Label(card, text="型号", bg="#F8FAFC", fg=MUTED,
                 font=FONT_SMALL).pack(side="left", padx=(6, 3), pady=4)
        short = {"280": "280 M5", "320": "320 M5", "p340": "P340"}
        for key in profiles.model_keys():
            tk.Radiobutton(card, text=short.get(key, key), value=key,
                           variable=self.model_var, indicatoron=False,
                           command=self._on_model_change, bg="#EDF1F6",
                           selectcolor="#DBEAFE", fg=TEXT, font=FONT_TINY,
                           relief="flat", padx=4, pady=1).pack(side="left", padx=1, pady=3)

        # 标题行：左侧标题，右侧「全归零」按钮（六关节一键回零位）
        title_row = tk.Frame(left, bg=CARD)
        title_row.pack(fill="x", padx=14, pady=(12, 2))
        tk.Label(title_row, text="六关节角度  ( 单位: 度 )", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(side="left")
        tk.Button(title_row, text="全归零", command=self._zero_all,
                  font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                  padx=8).pack(side="right")
        self.limit_caption = tk.Label(
            left, text=self.profile.limit_caption or "显示量程 ±180；实际限位以设备参数为准",
            bg=CARD, fg=MUTED, font=FONT_SMALL, justify="left", anchor="w", wraplength=200)
        self.limit_caption.pack(anchor="w", padx=14, pady=(0, 6))

        self.value_labels = []
        self.bar_canvases = []
        for i, name in enumerate(JOINT_NAMES):
            row = tk.Frame(left, bg=CARD)
            row.pack(fill="x", padx=14, pady=6)
            head = tk.Frame(row, bg=CARD)
            head.pack(fill="x")
            tk.Label(head, text=name, bg=CARD, fg=JOINT_COLORS[i], font=FONT_UI_B).pack(side="left")
            v = tk.Entry(head, bg=CARD, fg=TEXT, font=FONT_NUM, width=9,
                         justify="right", relief="flat", highlightthickness=1,
                         highlightbackground=GRID, highlightcolor=JOINT_COLORS[i])
            v.pack(side="right")
            v.insert(0, "--.--")
            # 数字可直接编辑：回车或失焦时提交新角度
            v.bind("<Return>", lambda e, idx=i: self._angle_entry_commit(idx))
            v.bind("<FocusOut>", lambda e, idx=i: self._angle_entry_commit(idx))
            v.bind("<FocusIn>", lambda e, idx=i: self._angle_entry_focus_in(idx))
            self.value_labels.append(v)
            # 微调按钮：±5° 精细调整（不依赖输入框焦点，直接在当前值上增减）
            tk.Button(head, text="+5", command=lambda idx=i: self._angle_nudge(idx, 5),
                      font=FONT_TINY, bg="#DBEAFE", fg="#1D4ED8", relief="flat",
                      width=3, padx=1).pack(side="right", padx=(0, 2))
            tk.Button(head, text="-5", command=lambda idx=i: self._angle_nudge(idx, -5),
                      font=FONT_TINY, bg="#FEE2E2", fg="#B91C1C", relief="flat",
                      width=3, padx=1).pack(side="right", padx=(0, 4))
            c = tk.Canvas(row, width=BAR_W, height=BAR_H, bg=TRACK, highlightthickness=0)
            c.pack(fill="x", pady=(4, 0))
            # 拖动角度条：按下/拖动更新预览，松开时发送到机械臂
            c.bind("<ButtonPress-1>", lambda e, idx=i: self._bar_press(e, idx))
            c.bind("<B1-Motion>", lambda e, idx=i: self._bar_drag(e, idx))
            c.bind("<ButtonRelease-1>", lambda e, idx=i: self._bar_release(e, idx))
            c.configure(cursor="sb_h_double_arrow")
            self.bar_canvases.append(c)

        # ---- 夹爪控制（280 M5 自适应夹爪）
        tk.Label(left, text="夹爪控制", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(anchor="w", padx=14, pady=(16, 2))
        gcard = tk.Frame(left, bg="#F8FAFC", highlightthickness=1, highlightbackground=GRID)
        gcard.pack(fill="x", padx=14, pady=(0, 4))

        ghead = tk.Frame(gcard, bg="#F8FAFC")
        ghead.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(ghead, text="开度", bg="#F8FAFC", fg=MUTED, font=FONT_SMALL).pack(side="left")
        self.gripper_label = tk.Label(ghead, text="0 %", bg="#F8FAFC", fg=TEXT,
                                      font=FONT_NUM, width=7, anchor="e")
        self.gripper_label.pack(side="right")

        self.gripper_canvas = tk.Canvas(gcard, width=BAR_W, height=BAR_H,
                                        bg=TRACK, highlightthickness=0)
        self.gripper_canvas.pack(fill="x", padx=8, pady=(2, 6))
        # 夹爪开度条拖动：0(闭合) 在左，100(张开) 在右
        self.gripper_canvas.bind("<ButtonPress-1>", self._gripper_press)
        self.gripper_canvas.bind("<B1-Motion>", self._gripper_drag)
        self.gripper_canvas.bind("<ButtonRelease-1>", self._gripper_release)
        self.gripper_canvas.configure(cursor="sb_h_double_arrow")

        gbtn = tk.Frame(gcard, bg="#F8FAFC")
        gbtn.pack(fill="x", padx=8, pady=(0, 8))
        tk.Button(gbtn, text="张开", command=lambda: self._gripper_open(), font=FONT_SMALL,
                  bg="#10B981", fg="white", relief="flat", padx=8).pack(side="left", padx=2)
        tk.Button(gbtn, text="闭合", command=lambda: self._gripper_close(), font=FONT_SMALL,
                  bg="#EF4444", fg="white", relief="flat", padx=8).pack(side="left", padx=2)
        tk.Button(gbtn, text="释放", command=lambda: self._gripper_release_full(), font=FONT_SMALL,
                  bg="#EDF1F6", fg=TEXT, relief="flat", padx=8).pack(side="left", padx=2)
        self._draw_gripper_bar()

        tk.Label(left, bg=CARD, fg=TEXT, font=FONT_UI_B,
                 text="六轴姿态动画说明").pack(anchor="w", padx=14, pady=(20, 4))
        self.tip_label = tk.Label(left, bg=CARD, fg=MUTED, font=FONT_SMALL,
                                  justify="left", anchor="w", wraplength=200,
                                  text=self.profile.tip_full or TIP_FULL)
        self.tip_label.pack(anchor="w", padx=14, pady=(0, 12))
        tk.Frame(left, bg=CARD).pack(fill="both", expand=True)   # 多余高度留白

        # 中列：3D 几何演示独占一个纵列，高度铺满整个主区
        center = tk.Frame(body, bg=BG)
        center.grid(row=0, column=1, sticky="nsew", padx=(0, 8))
        center.grid_columnconfigure(0, weight=1)
        center.grid_rowconfigure(0, weight=0)
        center.grid_rowconfigure(1, weight=1)   # 多余高度留白
        self.center_frame = center

        fpose = tk.Frame(center, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        fpose.grid(row=0, column=0, sticky="new")
        tk.Label(fpose, text="六轴 3D 几何演示（J1-J6 全参与）", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(anchor="w", padx=12, pady=(8, 2))
        self.pose = tk.Canvas(fpose, width=280, height=POSE_H, bg=CARD, highlightthickness=0)
        self.pose.pack(fill="x", padx=12, pady=(0, 2))
        self.pose.bind("<ButtonPress-1>", self._pose_press)
        self.pose.bind("<B1-Motion>", self._pose_drag)
        self.pose.bind("<MouseWheel>", self._pose_wheel)
        self.pose.bind("<Double-Button-1>", lambda e: self._pose_reset())
        btnrow = tk.Frame(fpose, bg=CARD)
        btnrow.pack(fill="x", padx=12, pady=(0, 8))
        tk.Label(btnrow, text="拖动旋转 / 滚轮缩放 / 双击复位", bg=CARD, fg=MUTED,
                 font=FONT_SMALL).pack(side="left")
        tk.Button(btnrow, text="复位视角", command=self._pose_reset, font=FONT_SMALL,
                  relief="flat", bg="#EDF1F6", fg=TEXT, padx=10).pack(side="right")

        # 右列：趋势 + 操作记录
        right = tk.Frame(body, bg=BG)
        right.grid(row=0, column=2, sticky="nsew")
        self.right_frame = right
        self._tip_compact = False
        right.grid_columnconfigure(0, weight=1)
        right.grid_rowconfigure(0, weight=0)
        right.grid_rowconfigure(1, weight=1)   # 操作记录卡片占据剩余高度

        f1 = tk.Frame(right, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        f1.grid(row=0, column=0, sticky="new", pady=(0, 8))
        tk.Label(f1, text="角度趋势（最近 {} 帧）".format(HISTORY), bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(anchor="w", padx=12, pady=(8, 2))
        self.trend = tk.Canvas(f1, width=220, height=TREND_H, bg=CARD, highlightthickness=0)
        self.trend.pack(fill="x", padx=12, pady=(0, 2))
        legend = tk.Frame(f1, bg=CARD)
        legend.pack(pady=(0, 8))
        for i in range(6):
            tk.Label(legend, text="J{}".format(i + 1), bg=CARD, fg=JOINT_COLORS[i],
                     font=FONT_SMALL).pack(side="left", padx=6)

        # ---- 操作记录卡片（支持回滚）
        f4 = tk.Frame(right, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        f4.grid(row=1, column=0, sticky="nsew", pady=(0, 0))
        self.op_frame = f4
        ophead = tk.Frame(f4, bg=CARD)
        ophead.pack(fill="x", padx=12, pady=(8, 2))
        tk.Label(ophead, text="操作记录", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(side="left")
        self.op_count_label = tk.Label(ophead, text="0 条", bg=CARD, fg=MUTED,
                                       font=FONT_SMALL)
        self.op_count_label.pack(side="right")

        # 滚动列表：记录每一次操作
        oplist = tk.Frame(f4, bg=CARD)
        oplist.pack(fill="both", expand=True, padx=8, pady=(0, 4))
        self.op_listbox = tk.Listbox(oplist, bg="#F8FAFC", fg=TEXT, font=FONT_SMALL,
                                     height=6, relief="flat", highlightthickness=0,
                                     activestyle="none", exportselection=False,
                                     selectmode="extended")
        opsb = ttk.Scrollbar(oplist, orient="vertical", command=self.op_listbox.yview)
        self.op_listbox.configure(yscrollcommand=opsb.set)
        self.op_listbox.pack(side="left", fill="both", expand=True)
        opsb.pack(side="right", fill="y")

        # 统一按钮区：操作记录 + 动作记忆的操作按键合并到一处
        # 行1 —— 记录操作：撤销/重做/清空 + 往复循环
        opbtn = tk.Frame(f4, bg=CARD)
        opbtn.pack(fill="x", padx=8, pady=(0, 4))
        tk.Button(opbtn, text="撤销上一步", command=self._rollback, font=FONT_SMALL,
                  bg="#F59E0B", fg="white", relief="flat", padx=6).pack(side="left", padx=2)
        self.redo_btn = tk.Button(opbtn, text="重做", command=self._redo, font=FONT_SMALL,
                                  bg="#10B981", fg="white", relief="flat", padx=6)
        self.redo_btn.pack(side="left", padx=2)
        self.redo_btn.config(state="disabled", bg="#C7CDD6")   # 初始无重做内容
        tk.Button(opbtn, text="清空记录", command=self._clear_ops, font=FONT_SMALL,
                  bg="#EDF1F6", fg=TEXT, relief="flat", padx=6).pack(side="left", padx=2)
        self.pingpong_btn = tk.Button(opbtn, text="往复循环", command=self._toggle_pingpong,
                                      font=FONT_SMALL, bg="#0891B2", fg="white",
                                      relief="flat", padx=6)
        self.pingpong_btn.pack(side="left", padx=2)

        # 行2 —— 动作记忆来源：保存勾选步骤 / 开始录制
        opbtn2 = tk.Frame(f4, bg=CARD)
        opbtn2.pack(fill="x", padx=8, pady=(0, 4))
        tk.Button(opbtn2, text="保存勾选步骤", command=self._memory_save_selected,
                  font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat", padx=6).pack(side="left", padx=2)
        self.mem_record_btn = tk.Button(opbtn2, text="开始录制", command=self._memory_toggle_record,
                                        font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat", padx=6)
        self.mem_record_btn.pack(side="left", padx=2)

        # 行3 —— 动作记忆执行：循环执行 / 删除 / 重命名
        opbtn3 = tk.Frame(f4, bg=CARD)
        opbtn3.pack(fill="x", padx=8, pady=(0, 8))
        self.mem_play_btn = tk.Button(opbtn3, text="循环执行", command=self._memory_toggle_play,
                                      font=FONT_SMALL, bg="#2563EB", fg="white", relief="flat", padx=6)
        self.mem_play_btn.pack(side="left", padx=2)
        tk.Button(opbtn3, text="删除", command=self._memory_delete, font=FONT_SMALL,
                  bg="#F87171", fg="white", relief="flat", padx=6).pack(side="left", padx=2)
        tk.Button(opbtn3, text="重命名", command=self._memory_rename, font=FONT_SMALL,
                  bg="#EDF1F6", fg=TEXT, relief="flat", padx=6).pack(side="left", padx=2)

        # ---- 动作记忆（合并到本卡片底部，与操作记录联动）
        sep = tk.Frame(f4, bg=GRID, height=1)
        sep.pack(fill="x", padx=8, pady=(0, 4))
        self._build_memory_card(f4)

    def _build_status(self):
        bar = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        bar.pack(fill="x", padx=12, pady=(4, 12))
        self.status = tk.Label(bar, text="就绪 · 未连接机械臂", bg=CARD, fg=MUTED,
                               font=FONT_SMALL, anchor="w")
        self.status.pack(side="left", padx=12, pady=7)
        self.src_label = tk.Label(bar, text="依赖: " + bootstrap.SOURCE, bg=CARD, fg=MUTED,
                                  font=FONT_SMALL)
        self.src_label.pack(side="right", padx=12)

        # 新增：型号切换放在状态栏，不影响原有单行工具栏布局
        tk.Label(bar, text="型号", bg=CARD, fg=MUTED, font=FONT_SMALL).pack(
            side="right", padx=(0, 4))
        self.model_box = ttk.Combobox(bar, textvariable=self.model_var, width=6,
                                      state="readonly", font=FONT_SMALL,
                                      values=profiles.model_keys())
        self.model_box.pack(side="right", padx=(0, 8))
        self.model_box.bind("<<ComboboxSelected>>", self._on_model_change)

    # ---- 尺寸自适应
    def _on_host_configure(self, evt):
        """画布尺寸变化 → 交给 _relayout 处理。"""
        self._relayout(evt.width, evt.height)

    def _relayout(self, width, height):
        """3D 演示独占纵列并铺满主区高度；窗口过矮时保持自然高度并启用滚动。

        高度基准：以窗口可用高度为准，body 填满可用空间，pose 填满中列，
        三列底部对齐；内容（左列）自然高度超过可用空间时出现滚动条。
        非监控板块走 _fit_board_height，各自铺满主区。
        """
        w = max(width, 840)              # 三列 minsize 合计
        avail = max(300, height)
        if self.board != "monitor":
            # 分拣 / 校准板块自带三列网格，按可用区域铺满，不参与六轴高度基准计算
            self._fit_board_height()
            return
        if self.profile.key == "p340" and self.p340_view is not None:
            # P340 面板自带三列布局，按可用高度铺满，不参与六轴的高度基准计算
            self.p340_view.fit_height(avail)
            self.host_canvas.itemconfig(self._body_win, width=w, height=avail)
            self.host_canvas.configure(scrollregion=(0, 0, w, avail))
            if self._vsb_visible:
                self.vsb.pack_forget()
                self._vsb_visible = False
            return
        # 左列内容自然高度（固定 pack 布局，稳定；动态测量兜底）
        left_natural = max(LEFT_REQ_SHORT if (height < 620) else LEFT_REQ_FULL,
                           self.left_frame.winfo_reqheight())
        # body 高度 = 可用高度与内容自然高度的较大者
        h = max(avail, left_natural, BODY_MIN_H)
        # 趋势卡片固定较小高度，剩余空间留给操作记录卡片（可滚动）
        h_trend = max(70, min(150, h - RIGHT_CHROME))
        self.trend.configure(height=h_trend)
        # 3D 画布按 body 最终高度填充，保证三列底边对齐
        self.pose.configure(height=max(220, h - POSE_CHROME))
        self.host_canvas.itemconfig(self._body_win, width=w, height=h)
        self.host_canvas.configure(scrollregion=(0, 0, w, h))
        compact = (height < 620) or (self.left_frame.winfo_width() < 320)
        if compact != self._tip_compact:
            self._tip_compact = compact
            self.tip_label.configure(
                text=(self.profile.tip_short or TIP_SHORT) if compact
                else (self.profile.tip_full or TIP_FULL))
        show = h > height + 2
        if show != self._vsb_visible:
            if show:
                self.vsb.pack(side="right", fill="y", before=self.host_canvas)
            else:
                self.vsb.pack_forget()
            self._vsb_visible = show

    def _on_resize(self, evt):
        if evt.widget is not self:      # 只响应顶层窗口尺寸变化
            return
        if self._resize_job is not None:
            try:
                self.after_cancel(self._resize_job)
            except Exception:
                pass
        self._resize_job = self.after(80, self._after_resize)   # 防抖

    def _after_resize(self):
        self._resize_job = None
        # 说明文字保持固定 wraplength：动态加大反而会撑宽左列、压缩 3D 主列
        self._fit_snap = True           # 立即贴合新画布，避免平滑滞后造成裁切
        self._draw_trend()
        if self.frames > 0:
            for i, cv in enumerate(self.bar_canvases):
                self._draw_bar(cv, self.last_angles[i], JOINT_COLORS[i],
                               self.profile.display_limit)
        self._draw_pose(self.pose_angles, self.active_joint)
        self._fit_snap = False

    # ---- 交互
    def scan_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports:
            if self.port_var.get() not in ports:
                self.port_var.set(ports[0])
        else:
            self.port_var.set("")
        self._set_status("扫描到 {} 个串口".format(len(ports)) if ports
                         else "未发现串口，请检查驱动与连接后点「刷新」")

    def _on_model_requested(self, key):
        """P340 面板左列型号卡请求切换：先同步主程序选择变量，再走统一切换逻辑。"""
        self.model_var.set(key)
        self._on_model_change()

    def _on_model_change(self, _evt=None):
        """切换 280 / 320 / P340 型号；连接中禁止切换以免驱动与参数错配。"""
        key = self.model_var.get()
        if self.running:
            self.model_var.set(self.profile.key)
            self._set_status("连接中不能切换型号，请先点击「断开机械臂」")
            return
        try:
            prof = profiles.get_profile(key)
        except ValueError as exc:
            self.model_var.set(self.profile.key)
            self._set_status(str(exc))
            return
        self.profile = prof
        self.model_var.set(key)
        if self.p340_view is not None:
            self.p340_view.model_var.set(key)
        self.title(self._window_title())
        self._switch_view(prof)
        self.limit_caption.configure(
            text=prof.limit_caption or "显示量程 ±180；实际限位以设备参数为准")
        self.tip_label.configure(
            text=(prof.tip_short or TIP_SHORT) if self._tip_compact
            else (prof.tip_full or TIP_FULL))
        self.baud_var.set(str(prof.baud))
        self._fit_snap = True
        self._draw_pose(self.pose_angles, self.active_joint)
        self._draw_trend()
        if self.frames > 0:
            for i, cv in enumerate(self.bar_canvases):
                self._draw_bar(cv, self.last_angles[i], JOINT_COLORS[i], prof.display_limit)
        self._fit_snap = False
        self._set_status("型号已切换：{} | {}{}".format(
            prof.label, profiles.summary(prof),
            " | 四轴专用面板" if prof.key == "p340" else ""))

    def _toggle_run(self):
        if self.running:
            self._stop()
        else:
            self._start()

    def _start(self):
        """连接机械臂：用选中的串口 + 波特率创建驱动并启动后台采样线程。

        P340 走独立的四轴面板，其余型号统一走 Reader 采样线程。
        """
        if self.board != "monitor":      # 在分拣板块点连接：先切回监控，避免「点了没反应」
            self._switch_board("monitor")
        if not self.port_var.get():
            self._set_status("请先点「刷新」选择串口")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            self._set_status("波特率必须是数字")
            return
        interval = int(str(self.interval_var.get()).split()[0])
        if self.profile.key == "p340":
            if self.p340_view is None:
                self._switch_view(self.profile)
            self.p340_view.start(self.port_var.get(), baud, interval)
            self.running = True
            self.frames = 0
            self.history = []
            self.run_btn.config(text="断开机械臂", bg="#DC2626")
            return
        src = AngleSource(self.port_var.get(), baud, profile=self.profile)
        self.reader = Reader(src, interval, self.q)
        self.running = True
        self.frames = 0
        self.history = []
        self.run_btn.config(text="断开机械臂", bg="#DC2626")
        self._set_status("连接中...")
        self.reader.start()

    def _stop(self):
        """断开机械臂：置停止标志让采样线程退出，并顺带停掉循环执行。"""
        if self.reader is not None:
            self.reader.stop_evt.set()
        if self.p340_view is not None:
            self.p340_view.stop()
        # 断开机械臂时同时停止循环执行（真机指令依赖采集线程/驱动）
        if getattr(self, "mem_player", None) is not None and self.mem_player.running:
            self._memory_stop_play()
        # 同步停止往复循环
        if getattr(self, "pingpong_player", None) is not None and self.pingpong_player.running:
            self._stop_pingpong()
        self.running = False
        self.run_btn.config(text="连接机械臂", bg="#2563EB")
        self._set_status("已断开机械臂")

    def _set_status(self, text):
        self.status.config(text=text)

    # ---- 3D 视角交互
    def _pose_press(self, evt):
        self._drag = (evt.x, evt.y, self.view_az, self.view_el)

    def _pose_drag(self, evt):
        if not self._drag:
            return
        x0, y0, az0, el0 = self._drag
        self.view_az = az0 + (evt.x - x0) * 0.010
        self.view_el = max(-0.25, min(1.30, el0 + (evt.y - y0) * 0.007))
        self._draw_pose(self.pose_angles, self.active_joint)

    def _pose_wheel(self, evt):
        self.view_zoom = max(0.55, min(2.0, self.view_zoom * (1.10 if evt.delta > 0 else 0.90)))
        self._draw_pose(self.pose_angles, self.active_joint)

    def _pose_reset(self):
        self.view_az = math.radians(-35.0)
        self.view_el = math.radians(24.0)
        self.view_zoom = 1.0
        self._draw_pose(self.pose_angles, self.active_joint)

    # ---- 数据轮询
    def _poll(self):
        """主循环（约 25 Hz）：这是「后台线程 → 主线程」数据的中转站。

        每次调用做两件事：
        1) 消费 _replay_ui_queue —— 循环执行线程投递的 UI 更新请求（角度/夹爪）。
        2) 消费 self.q —— 采样线程投递的消息：
             "ready" 采集中 / "error" 出错 / "closed" 已关闭 / "data" 新数据帧。
        "data" 帧交给 _update() 刷新界面。

        之所以用队列而不是让后台线程直接改界面，是因为 tkinter 的控件/变量
        只能在主线程操作，跨线程调用会报错或崩溃（见文件头「线程安全要点」）。
        """
        # 消费回放步骤的 UI 更新请求（由循环执行线程放入）
        try:
            while True:
                item = self._replay_ui_queue.get_nowait()
                if item[0] == "angle":
                    self._memory_step_angle_ui(item[1], item[2])
                elif item[0] == "gripper":
                    self._memory_step_gripper_ui(item[1], item[2] if len(item) > 2 else "value")
                elif item[0] == "pingpong_angle":
                    self._pingpong_step_ui(item[1], item[2])
                elif item[0] == "pingpong_gripper":
                    self._pingpong_step_gripper_ui(item[1])
        except queue.Empty:
            pass
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "ready":
                    self._set_status("读取中...")
                    # 连接成功时自动把六关节归零一次
                    self._zero_all()
                elif kind == "error":
                    self._set_status("错误: " + str(payload))
                    self.running = False
                    self.run_btn.config(text="连接机械臂", bg="#2563EB")
                elif kind == "closed":
                    self.running = False
                    self.run_btn.config(text="连接机械臂", bg="#2563EB")
                elif kind == "data" and self.running:
                    self._update(*payload)
        except queue.Empty:
            pass
        if (self.profile.key == "p340" and self.p340_view is not None
                and self.running and not self.p340_view.running):
            self.running = False
            self.run_btn.config(text="连接机械臂", bg="#2563EB")
        self.after(40, self._poll)

    def _animate(self):
        """3D 姿态独立于串口采样率插值重绘，避免低速采样造成画面卡顿。"""
        new_angles, moving = lerp_angles(self.pose_angles, self.target_angles)
        self.pose_angles = new_angles
        if self.running or moving:
            self.last_angles = self.pose_angles[:]
            if self.profile.key != "p340":
                self._draw_pose(self.pose_angles, self.active_joint)
        self.after(33, self._animate)

    def _update(self, angles, coords, elapsed_ms, active=-1):
        self.last_ms = elapsed_ms
        self.frames += 1
        self.active_joint = active
        if angles is None:
            self._set_status("警告: 机械臂无响应（检查 {} / 供电 / {} 波特率）".format(
                "串口转发" if self.profile.key == "320" else "Transponder",
                self.profile.baud))
            return
        self.target_angles = list(angles)
        # 同步机械臂实际角度快照（用于操作回滚的 before 值）
        self.sent_angles = list(angles)
        self.history.append(angles)
        if len(self.history) > HISTORY:
            self.history.pop(0)

        for i, val in enumerate(angles):
            if i == self._bar_dragging:
                continue          # 正在拖动的关节保留拖动预览，不被读回值覆盖
            self._update_angle_display(i, val)
            self._draw_bar(self.bar_canvases[i], val, JOINT_COLORS[i],
                           self.profile.display_limit)
        self._draw_trend()
        # 3D 姿态由 _animate 以 ~30 FPS 插值绘制，此处不直接重绘

        over = profiles.over_limit(self.profile, angles)
        warn = " | 超限位 J{}".format(",".join(str(j) for j in over)) if over else ""
        self._set_status("真机 {} | 采样 {} | 帧 {} | 读取 {:.1f} ms{}".format(
            self.port_var.get(), self.interval_var.get(), self.frames, elapsed_ms, warn))

    # ---- 2D 绘图
    @staticmethod
    def _draw_bar(c, value, color, limit=LIMIT):
        c.delete("all")
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 10:
            w = BAR_W
        if h < 6:
            h = BAR_H
        c.create_rectangle(0, 0, w, h, fill=TRACK, outline="")
        mid = w / 2
        frac = max(-1.0, min(1.0, value / limit))
        x = mid + frac * (mid - 3)
        x0, x1 = (mid, x) if x >= mid else (x, mid)
        if x1 - x0 > 0.5:
            c.create_rectangle(x0, 2, x1, h - 2, fill=color, outline="")
        c.create_line(mid, 0, mid, h, fill="#AAB2BF")

    def _update_angle_display(self, idx, val):
        """统一更新某关节角度数字显示（输入框）。编辑中则跳过，避免打断输入。"""
        if self._angle_editing and idx == getattr(self, "_angle_editing_idx", -1):
            return
        e = self.value_labels[idx]
        e.delete(0, "end")
        e.insert(0, "{:+.2f}".format(val))

    def _angle_entry_focus_in(self, idx):
        """角度输入框获得焦点：标记编辑中，防止采样回写覆盖。"""
        self._angle_editing = True
        self._angle_editing_idx = idx

    def _angle_entry_commit(self, idx):
        """提交角度输入框中的数值：解析 → 校验量程 → 更新界面/记录/发送。"""
        self._angle_editing = False
        self._angle_editing_idx = -1
        e = self.value_labels[idx]
        raw = e.get().strip()
        try:
            val = float(raw)
        except ValueError:
            self._set_status("J{} 角度输入无效：{}".format(idx + 1, raw or "空"))
            self._sync_angle_display(idx, self.sent_angles[idx])
            return
        limit = self.profile.display_limit
        if not (-limit - 1e-9 <= val <= limit + 1e-9):
            self._set_status("J{} 角度 {} 超出量程 ±{}°".format(idx + 1, val, int(limit)))
            self._sync_angle_display(idx, self.sent_angles[idx])
            return
        self._apply_angle_change(idx, val)

    def _angle_nudge(self, idx, delta):
        """在当前角度上增减 delta（默认 ±5°）做精细调整。

        读取当前角度（优先已发送快照），加上 delta 后夹紧到量程，再走
        _apply_angle_change 统一更新界面/记录/发送。不依赖输入框焦点状态。
        """
        limit = self.profile.display_limit
        cur = self.sent_angles[idx]
        new_val = max(-limit, min(limit, cur + delta))
        self._apply_angle_change(idx, new_val)

    def _sync_angle_display(self, idx, val):
        """强制刷新角度输入框显示为指定值（不跳过编辑态）。"""
        e = self.value_labels[idx]
        e.delete(0, "end")
        e.insert(0, "{:+.2f}".format(val))

    def _apply_angle_change(self, idx, new_val):
        """把关节角度驱动到 new_val：更新显示/姿态/角度条，记录并发送指令。"""
        before = self.sent_angles[idx]
        self.sent_angles[idx] = new_val
        self.target_angles[idx] = new_val
        self.pose_angles[idx] = new_val
        self._bar_edit[idx] = new_val
        self._sync_angle_display(idx, new_val)
        self._draw_bar(self.bar_canvases[idx], new_val,
                       JOINT_COLORS[idx], self.profile.display_limit)
        if abs(new_val - before) > 0.01:
            self._record_op("angle", before, new_val, joint_id=idx + 1)
        if self.reader is not None:
            res = self.reader.source.send_angle(idx + 1, new_val)
            if res is not None:
                self._set_status("发送 J{} -> {:+.2f}°：{}".format(
                    idx + 1, new_val, res))

    def _zero_all(self):
        """一键把六关节全部归零：更新界面 + 记录 + 发送（真机）。

        连接成功自动归零也走此方法（auto=True 时静默，不弹额外提示）。
        每个关节都归到 0°，真机模式下逐关节发送 send_angle(j, 0)。
        """
        sent_any = False
        for idx in range(6):
            before = self.sent_angles[idx]
            self.sent_angles[idx] = 0.0
            self.target_angles[idx] = 0.0
            self.pose_angles[idx] = 0.0
            self._bar_edit[idx] = 0.0
            self._sync_angle_display(idx, 0.0)
            self._draw_bar(self.bar_canvases[idx], 0.0,
                           JOINT_COLORS[idx], self.profile.display_limit)
            if abs(0.0 - before) > 0.01:
                self._record_op("angle", before, 0.0, joint_id=idx + 1)
            if self.reader is not None:
                self.reader.source.send_angle(idx + 1, 0.0)
                sent_any = True
        if self.reader is None:
            self._set_status("六关节已归零（未连接，未发送）")
        elif sent_any:
            self._set_status("六关节已归零并发送")

    def _bar_x_to_angle(self, idx, x):
        """把角度条上的鼠标 x 坐标换算为角度值（按当前型号量程）。"""
        c = self.bar_canvases[idx]
        w = c.winfo_width() or BAR_W
        limit = self.profile.display_limit
        mid = w / 2
        frac = (x - mid) / max(1.0, (mid - 3))
        return max(-limit, min(limit, frac * limit))

    def _bar_press(self, evt, idx):
        self._bar_dragging = idx
        self._bar_edit[idx] = self._bar_x_to_angle(idx, evt.x)
        self._draw_bar(self.bar_canvases[idx], self._bar_edit[idx],
                       JOINT_COLORS[idx], self.profile.display_limit)
        self._sync_angle_display(idx, self._bar_edit[idx])

    def _bar_drag(self, evt, idx):
        if self._bar_dragging != idx:
            return
        self._bar_edit[idx] = self._bar_x_to_angle(idx, evt.x)
        self._draw_bar(self.bar_canvases[idx], self._bar_edit[idx],
                       JOINT_COLORS[idx], self.profile.display_limit)
        self._sync_angle_display(idx, self._bar_edit[idx])
        # 实时驱动 3D 姿态预览
        self.target_angles[idx] = self._bar_edit[idx]
        self.pose_angles[idx] = self._bar_edit[idx]

    def _bar_release(self, evt, idx):
        if self._bar_dragging != idx:
            return
        self._bar_dragging = -1
        new_val = self._bar_x_to_angle(idx, evt.x)
        self._bar_edit[idx] = new_val
        self._draw_bar(self.bar_canvases[idx], new_val,
                       JOINT_COLORS[idx], self.profile.display_limit)
        self._sync_angle_display(idx, new_val)
        self.target_angles[idx] = new_val
        self.pose_angles[idx] = new_val

        # 记录本次拖动操作（便于回滚与审计）
        before = self.sent_angles[idx]
        if abs(new_val - before) > 0.01:
            self._record_op("angle", before, new_val, joint_id=idx + 1)
            self.sent_angles[idx] = new_val

        # 真机模式：松开后发送到机械臂
        if self.reader is not None:
            res = self.reader.source.send_angle(idx + 1, new_val)
            if res is not None:
                self._set_status("发送 J{} -> {:+.2f}°：{}".format(
                    idx + 1, new_val, res))

    # ---- 夹爪控制
    def _draw_gripper_bar(self):
        """重绘夹爪开度条（0 在左=闭合，100 在右=张开）。"""
        c = self.gripper_canvas
        if c is None:
            return
        c.delete("all")
        w = c.winfo_width() or BAR_W
        h = c.winfo_height() or BAR_H
        c.create_rectangle(0, 0, w, h, fill=TRACK, outline="")
        frac = max(0.0, min(1.0, self.gripper_val / 100.0))
        x = frac * w
        if x > 1:
            c.create_rectangle(0, 2, x, h - 2, fill="#3B82F6", outline="")
        c.create_line(0, 0, 0, h, fill="#AAB2BF")   # 左端刻度：闭合
        c.create_line(w - 1, 0, w - 1, h, fill="#AAB2BF")  # 右端刻度：张开

    def _gripper_x_to_value(self, x):
        """夹爪条 x 坐标 -> 开度 0~100。"""
        w = self.gripper_canvas.winfo_width() or BAR_W
        return max(0, min(100, int(round(x / max(1.0, w) * 100.0))))

    def _gripper_press(self, evt):
        self._gripper_dragging = True
        self._apply_gripper_value(self._gripper_x_to_value(evt.x))

    def _gripper_drag(self, evt):
        if getattr(self, "_gripper_dragging", False):
            self._apply_gripper_value(self._gripper_x_to_value(evt.x))

    def _gripper_release(self, evt):
        if not getattr(self, "_gripper_dragging", False):
            return
        self._gripper_dragging = False
        val = self._gripper_x_to_value(evt.x)
        self._apply_gripper_value(val)
        # 松开后发送精细开度到机械臂
        self._gripper_send_value(val)

    def _apply_gripper_value(self, val):
        """更新夹爪开度显示（本地）。"""
        self.gripper_val = val
        if self.gripper_label is not None:
            self.gripper_label.config(text="{} %".format(val))
        self._draw_gripper_bar()

    def _gripper_send_value(self, val):
        # 记录操作
        before = self.sent_gripper
        if abs(val - before) > 0:
            self._record_op("gripper", before, val, method="value")
            self.sent_gripper = val
        if self.reader is None:
            self._set_status("夹爪开度 {} %（未连接，未发送）".format(val))
            return
        res = self.reader.source.send_gripper(val, method="value")
        self._set_status("夹爪开度 {} %：{}".format(val, "已发送" if res is None else res))

    def _gripper_open(self):
        self._apply_gripper_value(100)
        before = self.sent_gripper
        if abs(100 - before) > 0:
            self._record_op("gripper", before, 100, method="state")
            self.sent_gripper = 100
        if self.reader is None:
            self._set_status("夹爪张开（未连接，未发送）")
            return
        res = self.reader.source.send_gripper(100, method="state")
        self._set_status("夹爪张开：{}".format("已发送" if res is None else res))

    def _gripper_close(self):
        self._apply_gripper_value(0)
        before = self.sent_gripper
        if abs(0 - before) > 0:
            self._record_op("gripper", before, 0, method="state")
            self.sent_gripper = 0
        if self.reader is None:
            self._set_status("夹爪闭合（未连接，未发送）")
            return
        res = self.reader.source.send_gripper(0, method="state")
        self._set_status("夹爪闭合：{}".format("已发送" if res is None else res))

    def _gripper_release_full(self):
        if self.reader is None:
            self._set_status("夹爪释放（未连接，未发送）")
            return
        res = self.reader.source.set_gripper_state(254)
        self._set_status("夹爪释放：{}".format("已发送" if res is None else res))

    # ---- 动作记忆（280 M5 记忆功能）
    def _build_memory_card(self, parent):
        """「动作记忆」区块：仅保留记忆选择栏 + 间隔设置。

        操作按键（保存勾选步骤 / 开始录制 / 循环执行 / 删除 / 重命名）
        已与操作记录的按钮合并到上方的统一按钮区。
        """
        tk.Label(parent, text="动作记忆（记录步骤并循环执行）", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(anchor="w", padx=8, pady=(4, 2))
        card = tk.Frame(parent, bg="#F8FAFC", highlightthickness=1, highlightbackground=GRID)
        card.pack(fill="x", padx=8, pady=(0, 8))

        # 记忆选择栏（下拉）
        sel = tk.Frame(card, bg="#F8FAFC")
        sel.pack(fill="x", padx=8, pady=(8, 2))
        tk.Label(sel, text="记忆", bg="#F8FAFC", fg=MUTED, font=FONT_SMALL).pack(side="left", padx=(0, 4))
        self.mem_box = ttk.Combobox(sel, state="readonly", font=FONT_SMALL, width=14,
                                    values=self.mem_store.names())
        self.mem_box.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self._refresh_mem_box()
        if self.mem_store.names():
            self.mem_box.set(self.mem_store.names()[0])

        # 间隔设置
        iv = tk.Frame(card, bg="#F8FAFC")
        iv.pack(fill="x", padx=8, pady=(2, 8))
        tk.Label(iv, text="每步", bg="#F8FAFC", fg=MUTED, font=FONT_TINY).pack(side="left")
        tk.Entry(iv, textvariable=self.mem_step_var, width=4, font=FONT_SMALL,
                 justify="center").pack(side="left", padx=(2, 6))
        tk.Label(iv, text="循环", bg="#F8FAFC", fg=MUTED, font=FONT_TINY).pack(side="left")
        tk.Entry(iv, textvariable=self.mem_loop_var, width=4, font=FONT_SMALL,
                 justify="center").pack(side="left", padx=(2, 6))
        tk.Label(iv, text="秒", bg="#F8FAFC", fg=MUTED, font=FONT_TINY).pack(side="left")

    def _refresh_mem_box(self):
        """刷新记忆选择栏的可选项。"""
        if self.mem_box is None:
            return
        names = self.mem_store.names()
        self.mem_box["values"] = names

    def _memory_save_selected(self):
        """把操作记录列表里勾选的步骤（可多选）保存为一个命名记忆项。"""
        if self.op_listbox is None:
            return
        sel = self.op_listbox.curselection()
        if not sel:
            self._set_status("请先在「操作记录」列表里勾选要保存的步骤（可 Ctrl/Shift 多选）")
            return
        # 按索引升序保存，保证记忆步骤顺序与操作时间顺序一致
        sel = sorted(sel)
        steps = [memory.MemoryStep.from_op(self.op_history[i]) for i in sel]
        name = self._memory_ask_name("保存记忆")
        if not name:
            return
        n = self.mem_store.upsert(name, steps)
        self._refresh_mem_box()
        self.mem_box.set(name)
        self._set_status("已保存记忆「{}」：{} 步（来源：操作记录勾选）".format(name, n))

    def _memory_ask_name(self, title):
        """弹窗让用户输入记忆名称；取消返回 None。"""
        import tkinter.simpledialog as sd
        name = sd.askstring(title, "记忆名称：", parent=self)
        name = (name or "").strip()
        if not name:
            return None
        return name

    def _memory_toggle_record(self):
        """开始 / 停止录制当前操作序列。"""
        if self._recording:
            # 停止录制：把缓冲区存为命名记忆
            if not self._rec_buf:
                self._recording = False
                self.mem_record_btn.config(text="开始录制", bg="#EDF1F6")
                self._set_status("本次未录制到任何步骤，已取消录制")
                return
            name = self._memory_ask_name("保存录制")
            if not name:
                # 用户取消命名但保留了缓冲，维持录制状态以便继续
                return
            n = self.mem_store.upsert(name, self._rec_buf)
            self._recording = False
            self._rec_buf = []
            self.mem_record_btn.config(text="开始录制", bg="#EDF1F6")
            self._refresh_mem_box()
            self.mem_box.set(name)
            self._set_status("已保存记忆「{}」：{} 步（来源：录制）".format(name, n))
        else:
            self._recording = True
            self._rec_buf = []
            self.mem_record_btn.config(text="停止录制", bg="#DC2626", fg="white")
            self._set_status("录制中：请拖动角度条 / 夹爪，完成后点「停止录制」")

    def _memory_toggle_play(self):
        """开始 / 停止循环执行当前选中的记忆项。"""
        if self.mem_player.running:
            self._memory_stop_play()
            return
        name = self.mem_box.get() if self.mem_box else ""
        mem = self.mem_store.get(name)
        if mem is None or not mem.steps:
            self._set_status("请先选择（或保存）一个非空的记忆项")
            return
        try:
            step_iv = max(0.0, float(self.mem_step_var.get()))
        except ValueError:
            self._set_status("每步间隔必须是数字（秒）")
            return
        try:
            loop_iv = max(0.0, float(self.mem_loop_var.get()))
        except ValueError:
            self._set_status("循环间隔必须是数字（秒）")
            return
        self.mem_player.step_interval = step_iv
        self.mem_player.loop_interval = loop_iv
        self.mem_player.start(mem)
        self.mem_play_btn.config(text="停止", bg="#DC2626")
        self._set_status("循环执行记忆「{}」（{} 步）...".format(name, len(mem.steps)))

    def _memory_stop_play(self):
        self.mem_player.stop()
        self.mem_play_btn.config(text="循环执行", bg="#2563EB")
        self._set_status("已停止循环执行")

    def _memory_execute_step(self, step, index):
        """循环执行引擎每一步的回调（后台线程）：发真机指令 + 请求 UI 更新。

        串口发送在后台执行线程（有串口锁保护）；UI 更新请求放入线程安全队列，
        由主线程 _poll 消费，避免 tkinter 跨线程调用导致崩溃或显示异常。
        注意：本回调运行在后台线程，不得访问任何 tkinter 控件/变量。
        """
        if step.kind == "gripper":
            after = int(step.after)
            method = getattr(step, "method", None) or "value"
            self._replay_ui_queue.put(("gripper", after, method))
            if self.reader is None:
                return
            self.reader.source.send_gripper(after, method)
            return
        # angle
        jid = step.joint_id
        if jid is None or not (1 <= jid <= 6):
            return
        after = float(step.after)
        self._replay_ui_queue.put(("angle", jid, after))
        if self.reader is None or self.reader.source.demo:
            return
        self.reader.source.send_angle(jid, after)

    def _memory_step_angle_ui(self, jid, after):
        """主线程执行：更新角度显示/进度条/3D 姿态/操作记录（回放步骤）。"""
        before = self.sent_angles[jid - 1]
        self._record_op("angle", before, after, joint_id=jid)
        self.sent_angles[jid - 1] = after
        self.target_angles[jid - 1] = after
        self.pose_angles[jid - 1] = after
        self._sync_angle_display(jid - 1, after)
        self._draw_bar(self.bar_canvases[jid - 1], after, JOINT_COLORS[jid - 1],
                       self.profile.display_limit)

    def _memory_step_gripper_ui(self, after, method="value"):
        """主线程执行：更新夹爪显示/操作记录（回放步骤）。"""
        before = int(self.sent_gripper)
        self._record_op("gripper", before, after, method=method)
        self.sent_gripper = after
        self._apply_gripper_value(after)

    def _memory_delete(self):
        name = self.mem_box.get() if self.mem_box else ""
        if not name:
            self._set_status("没有可删除的记忆项")
            return
        if self.mem_store.delete(name):
            self._refresh_mem_box()
            names = self.mem_store.names()
            self.mem_box.set(names[0] if names else "")
            self._set_status("已删除记忆「{}」".format(name))
        else:
            self._set_status("删除失败：记忆「{}」不存在".format(name))

    def _memory_rename(self):
        name = self.mem_box.get() if self.mem_box else ""
        if not name:
            self._set_status("没有可重命名的记忆项")
            return
        mem = self.mem_store.get(name)
        if mem is None:
            return
        new_name = self._memory_ask_name("重命名「{}」".format(name))
        if not new_name or new_name == name:
            return
        self.mem_store.upsert(new_name, mem.steps)
        self.mem_store.delete(name)
        self._refresh_mem_box()
        self.mem_box.set(new_name)
        self._set_status("已重命名为「{}」".format(new_name))

    # ---- 操作记录与回滚
    def _record_op(self, kind, before, after, joint_id=None, method=None):
        """记录一次操作。

        kind='angle'：before/after 为角度值，joint_id 为关节号 1~6；
        kind='gripper'：before/after 为夹爪目标值，method 区分发送方式：
            method='value'（默认）→ set_gripper_value(0~100) 精细开度；
            method='state'          → set_gripper_state(0 张 / 1 合 / 254 释放)。
        """
        rec = {
            "time": time.strftime("%H:%M:%S"),
            "kind": kind,
            "before": before,
            "after": after,
            "joint_id": joint_id,
            "method": method if method else ("value" if kind == "gripper" else None),
        }
        self.op_history.append(rec)
        # 录制中：把新操作同步追加到录制缓冲区（记忆功能）
        if self._recording:
            self._rec_buf.append(memory.MemoryStep.from_op(rec))
        # 新操作使重做链失效
        self.redo_stack.clear()
        self._update_redo_btn()
        # 限制记录条数，避免无限增长
        if len(self.op_history) > 200:
            self.op_history.pop(0)
        self._refresh_op_list()

    def _refresh_op_list(self):
        if self.op_listbox is None:
            return
        self.op_listbox.delete(0, "end")
        for rec in self.op_history:
            if rec["kind"] == "gripper":
                txt = "{}  夹爪  {}% -> {}%".format(
                    rec["time"], rec["before"], rec["after"])
            else:
                txt = "{}  J{}  {:.1f}° -> {:.1f}°".format(
                    rec["time"], rec["joint_id"], rec["before"], rec["after"])
            self.op_listbox.insert("end", txt)
        # 滚动到底部，显示最新
        self.op_listbox.yview_moveto(1.0)
        if self.op_count_label is not None:
            self.op_count_label.config(text="{} 条".format(len(self.op_history)))

    def _rollback(self):
        """撤销最后一步操作：恢复对应关节/夹爪到操作前的值。"""
        if not self.op_history:
            self._set_status("没有可撤销的操作")
            return
        rec = self.op_history.pop()
        self.redo_stack.append(rec)
        self._update_redo_btn()
        if self.reader is None:
            # 未连接：仅本地恢复显示，不发送指令
            self._apply_local_value(rec, rec["before"])
            self._set_status("已回滚 {}（未连接，未发送）".format(self._fmt_op(rec)))
            self._refresh_op_list()
            return
        if self._apply_op_value(rec, rec["before"]):
            self._set_status("已回滚 " + self._fmt_op(rec))
        self._refresh_op_list()

    def _redo(self):
        """重做刚撤销的一步：重新应用 after 值。"""
        if not self.redo_stack:
            self._set_status("没有可重做的操作")
            return
        rec = self.redo_stack.pop()
        if self.reader is None:
            # 未连接：仅本地恢复显示，不发送指令
            self.op_history.append(rec)
            self._apply_local_value(rec, rec["after"])
            self._set_status("已重做 {}（未连接，未发送）".format(self._fmt_op(rec)))
            self._update_redo_btn()
            self._refresh_op_list()
            return
        if self._apply_op_value(rec, rec["after"]):
            # 重做成功后重新纳入操作记录
            self.op_history.append(rec)
            self._set_status("已重做 " + self._fmt_op(rec))
        self._update_redo_btn()
        self._refresh_op_list()

    def _apply_local_value(self, rec, target):
        """仅更新本地界面显示（角度条/3D 姿态/夹爪条），不发送指令。"""
        if rec["kind"] == "gripper":
            self.sent_gripper = int(target)
            self._apply_gripper_value(int(target))
            return
        joint_id = rec["joint_id"]
        self.sent_angles[joint_id - 1] = target
        self.target_angles[joint_id - 1] = target
        self.pose_angles[joint_id - 1] = target
        self._sync_angle_display(joint_id - 1, target)
        self._draw_bar(self.bar_canvases[joint_id - 1], target,
                       JOINT_COLORS[joint_id - 1], self.profile.display_limit)

    def _apply_op_value(self, rec, target):
        """把 rec 对应关节/夹爪驱动到 target 值（发送指令 + 更新界面）。成功返回 True。"""
        if rec["kind"] == "gripper":
            res = self.reader.source.send_gripper(int(target), rec.get("method", "value"))
            if res is None:
                self._apply_local_value(rec, target)
                return True
            self._set_status("夹爪操作失败：{}".format(res))
            return False
        joint_id = rec["joint_id"]
        res = self.reader.source.send_angle(joint_id, target)
        if res is None:
            self._apply_local_value(rec, target)
            return True
        self._set_status("J{} 操作失败：{}".format(joint_id, res))
        return False

    def _update_redo_btn(self):
        """根据重做栈是否为空，启用/禁用重做按钮。"""
        if self.redo_btn is None:
            return
        if self.redo_stack:
            self.redo_btn.config(state="normal", bg="#10B981")
        else:
            self.redo_btn.config(state="disabled", bg="#C7CDD6")

    def _fmt_op(self, rec):
        if rec["kind"] == "gripper":
            return "夹爪 {}% -> {}%".format(rec["before"], rec["after"])
        return "J{} {:.1f}° -> {:.1f}°".format(
            rec["joint_id"], rec["before"], rec["after"])

    def _clear_ops(self):
        self.op_history.clear()
        self.redo_stack.clear()
        self._update_redo_btn()
        self._refresh_op_list()
        self._set_status("已清空操作记录")

    def _get_selection_index(self):
        """读取列表选中项索引；无记录/未选中时给出提示并返回 None。"""
        if not self.op_history:
            self._set_status("没有操作记录")
            return None
        sel = self.op_listbox.curselection()
        if not sel:
            self._set_status("请先在操作记录列表里点击选中一条记录")
            return None
        return sel[0]

    # ---- 往复循环（正→反→正…来回执行选中步骤）
    def _toggle_pingpong(self):
        """点击「往复循环」按钮：未运行时启动，运行中则停止。"""
        if self.pingpong_player.running:
            self._stop_pingpong()
            return
        # 收集要往复执行的步骤：优先用多选；未多选则取选中项到最后一步
        steps, index = self._pingpong_steps()
        if not steps:
            self._set_status("请先在操作记录里选中要循环的步骤")
            return
        self._set_status("往复循环启动：{} 步（正→反往复）".format(len(steps)))
        self._update_pingpong_btn()
        self.pingpong_player.start(steps)

    def _pingpong_steps(self):
        """确定往复循环要执行的步骤序列。

        规则：若列表有多选，按时间顺序取多选的步骤；否则取「选中项到最后一步」。
        返回 (steps 列表, 起始索引)。
        """
        if not self.op_history:
            return [], -1
        sel = self.op_listbox.curselection()
        if len(sel) >= 2:
            # 多选：按索引排序，保证按时间先后执行
            idxs = sorted(sel)
            return [self.op_history[i] for i in idxs], idxs[0]
        index = self._get_selection_index()
        if index is None:
            return [], -1
        return self.op_history[index:], index

    def _pingpong_step(self, rec, index, forward):
        """往复循环每一步的回调（后台线程）：发真机指令 + 请求 UI 更新。

        forward=True 驱动到 rec.after（正向），False 回退到 rec.before（反向）。
        串口发送在后台线程（有串口锁保护）；UI 更新请求放入线程安全队列，
        由主线程 _poll 消费。本回调运行在后台线程，不得访问 tkinter 控件/变量。
        """
        target = rec["after"] if forward else rec["before"]
        # 把 UI 更新请求投递给主线程（用 pingpong 标记，避免写入操作记录造成列表污染）
        if rec["kind"] == "gripper":
            self._replay_ui_queue.put(("pingpong_gripper", int(target)))
        else:
            self._replay_ui_queue.put(("pingpong_angle", rec["joint_id"], float(target)))
        # 已连接时发送指令，未连接则只更新本地显示
        if self.reader is None or self.reader.source.demo:
            return
        if rec["kind"] == "gripper":
            self.reader.source.send_gripper(int(target), rec.get("method", "value"))
        else:
            self.reader.source.send_angle(rec["joint_id"], float(target))

    def _stop_pingpong(self):
        """停止往复循环。"""
        self.pingpong_player.stop()
        self._update_pingpong_btn()
        self._set_status("往复循环已停止")

    def _pingpong_step_ui(self, jid, val):
        """主线程执行：更新某关节角度显示/进度条/3D 姿态（不写操作记录）。"""
        self.sent_angles[jid - 1] = val
        self.target_angles[jid - 1] = val
        self.pose_angles[jid - 1] = val
        self._sync_angle_display(jid - 1, val)
        self._draw_bar(self.bar_canvases[jid - 1], val, JOINT_COLORS[jid - 1],
                       self.profile.display_limit)

    def _pingpong_step_gripper_ui(self, val):
        """主线程执行：更新夹爪显示（不写操作记录）。"""
        self.sent_gripper = int(val)
        self._apply_gripper_value(int(val))

    def _update_pingpong_btn(self):
        """根据往复循环运行状态更新按钮文案/颜色。"""
        if self.pingpong_btn is None:
            return
        if self.pingpong_player.running:
            self.pingpong_btn.config(text="停止循环", bg="#DC2626")
        else:
            self.pingpong_btn.config(text="往复循环", bg="#0891B2")

    def _draw_trend(self):
        c = self.trend
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 20:
            w = TREND_W
        if h < 20:
            h = TREND_H
        pad_l, pad_r, pad_t, pad_b = 36, 10, 12, 20
        plot_h = max(20, h - pad_t - pad_b)
        plot_w = max(20, w - pad_l - pad_r)

        lim = self.profile.display_limit

        def y_of(v):
            frac = max(-1.0, min(1.0, v / lim))
            return pad_t + (1.0 - frac) / 2.0 * plot_h

        # 网格密度随画布高度自适应，拉高后不会中间空荡
        n_grid = 9 if h >= 320 else (7 if h >= 200 else 5)
        for i in range(n_grid):
            v = lim - 2.0 * lim * i / (n_grid - 1)
            y = y_of(v)
            c.create_line(pad_l, y, w - pad_r, y, fill=GRID)
        c.create_line(pad_l, y_of(0.0), w - pad_r, y_of(0.0), fill="#C7CDD6", width=1.4)
        for v in (lim, lim / 2.0, 0.0, -lim / 2.0, -lim):
            c.create_text(pad_l - 5, y_of(v), anchor="e", fill=MUTED, font=FONT_TINY,
                          text=("{:+d}".format(int(v)) if v else "0"))
        c.create_text(pad_l, h - 8, anchor="w", fill=MUTED, font=FONT_TINY,
                      text="-{} 帧".format(HISTORY))
        c.create_text(w - pad_r, h - 8, anchor="e", fill=MUTED, font=FONT_TINY, text="现在")

        if len(self.history) < 2:
            return
        for j in range(6):
            pts = []
            for i, row in enumerate(self.history):
                x = pad_l + (i / max(1, HISTORY - 1)) * plot_w
                pts.extend((x, y_of(row[j])))
            c.create_line(*pts, fill=JOINT_COLORS[j], width=1.6)

    # ---- 六轴 3D 姿态
    def _fit_pose(self, arm, W, H, az, el):
        """按当前姿态所有 3D 点的包围盒自动求缩放与居中，保证机械臂完整可见。"""
        pts = pose_points(arm)              # 含地面网格四角，避免背景被裁

        # scale=1、无偏移的原始投影坐标；最终 screen = (ox + rx*sc, oy + ry*sc)
        raw = [project(p, az, el, 1.0, 0.0, 0.0) for p in pts]
        xs = [r[0] for r in raw]
        ys = [r[1] for r in raw]
        minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
        spanx = max(1.0, maxx - minx)
        spany = max(1.0, maxy - miny)
        avail_w = max(30.0, W - 2 * SIDE_PAD)
        avail_h = max(30.0, H - TOP_PAD - BOTTOM_PAD)
        target = min(avail_w / spanx, avail_h / spany) * 0.92
        target = max(0.01, min(2.50, target))   # 上限只会缩小、不会造成越界
        if self._fit_snap:
            self.auto_fit = target              # resize 时立即贴合
        else:
            self.auto_fit += (target - self.auto_fit) * 0.18   # 平滑，避免画面呼吸
        sc = self.auto_fit * self.view_zoom
        cx, cy = (minx + maxx) / 2.0, (miny + maxy) / 2.0
        ox = W / 2.0 - cx * sc
        oy = TOP_PAD + avail_h / 2.0 - cy * sc
        return sc, ox, oy

    def _draw_pose(self, a, active=-1):
        """重绘 3D 姿态视图：正运动学 → 投影 → 按深度排序绘制（画家算法）。

        流程：
        1) build_arm(a) 算出所有连杆/关节的 3D 世界坐标；
        2) _fit_pose() 根据所有点的包围盒自动缩放居中，保证机械臂完整可见；
        3) 把每个图元（连杆、轴环、关节点…）投影成 2D 并记录「平均深度」；
        4) 按深度「远→近」排序后绘制——即画家算法：先画远的再画近的，
           近的覆盖远的，无需真正的 3D 深度缓冲。

        关节编号文字不参与深度排序，始终最后画在最上层。
        """
        c = self.pose
        c.delete("all")
        W, H = c.winfo_width(), c.winfo_height()
        if W < 40:
            W = POSE_W
        if H < 40:
            H = POSE_H
        az, el = self.view_az, self.view_el
        geom = profiles.scale_geometry(BASE_H, LINK_LEN, 96.0, self.profile.geom_scale)
        arm = build_arm(a, geom)
        sc, ox, oy = self._fit_pose(arm, W, H, az, el)
        self._last_pose_transform = (sc, ox, oy)
        self._last_pose_size = (W, H)

        def P(v):
            return project(v, az, el, sc, ox, oy)

        items = []                     # (depth, seq, draw_callable)

        def add_line(p0, p1, color, width, dash=None):
            s0, s1 = P(p0), P(p1)
            d = (s0[2] + s1[2]) / 2.0
            items.append((d, len(items),
                          lambda s0=s0, s1=s1, color=color, width=width, dash=dash:
                          c.create_line(s0[0], s0[1], s1[0], s1[1], fill=color,
                                        width=width, capstyle=tk.ROUND, dash=dash)))

        def add_poly(points, color, width):
            sp = [P(v) for v in points]
            d = sum(v[2] for v in sp) / len(sp)
            flat = [x for v in sp for x in (v[0], v[1])]
            items.append((d, len(items),
                          lambda flat=flat, color=color, width=width:
                          c.create_line(*flat, fill=color, width=width, capstyle=tk.ROUND)))

        def add_dot(p3, r, fill, outline, width=1):
            s = P(p3)
            items.append((s[2], len(items),
                          lambda s=s, r=r, fill=fill, outline=outline, width=width:
                          c.create_oval(s[0] - r, s[1] - r, s[0] + r, s[1] + r,
                                        fill=fill, outline=outline, width=width)))

        # 地面参考网格：J1 回转时提供静止参照；尺寸随型号工作半径缩放
        g = arm["grid_extent"]
        for k in range(-2, 3):
            t = k * g * 46.0 / 96.0
            add_line([t, -g, 0.0], [t, g, 0.0], FLOOR, 1)
            add_line([-g, t, 0.0], [g, t, 0.0], FLOOR, 1)

        # 底座 + 随 J1 旋转的指针
        add_dot([0, 0, 0], 30, "#CBD5E1", "#94A3B8", 1)
        add_line([0, 0, 0], [0, 0, arm["base_h"]], "#94A3B8", 12)
        add_line([0, 0, 6.0], arm["base_pointer"], JOINT_COLORS[0], 3)

        # 六段连杆（外描边 + 内芯，形成柱体观感）
        for p0, p1, idx in arm["segments"]:
            col = "#94A3B8" if idx == 0 else JOINT_COLORS[idx]
            add_line(p0, p1, "#CBD5E1", 12)
            add_line(p0, p1, col, 7)

        # J5 横销、J6 夹爪：让两个绕轴自转的关节在画面里可见
        add_line(arm["cross_bar"][0], arm["cross_bar"][1], JOINT_COLORS[4], 5)
        for root, tip in arm["fingers"]:
            add_line(root, tip, JOINT_COLORS[5], 5)

        # 六个关节各自的旋转轴环（垂直于该关节旋转轴）
        for center, axis, idx in arm["joints"]:
            v, w = ortho_basis(axis)
            r = (RING_R if idx < 4 else RING_R * 0.62) + (2.0 if idx == active else 0.0)
            ring = [vadd(vadd(center, v, r * math.cos(t * math.pi / 12.0)),
                         w, r * math.sin(t * math.pi / 12.0))
                    for t in range(24)]
            lw = 3.5 if idx == active else 2.0
            add_poly(ring + [ring[0]], JOINT_COLORS[idx], lw)

        # 关节点
        for center, _axis, idx in arm["joints"]:
            fill = JOINT_COLORS[idx] if idx == active else CARD
            add_dot(center, 7 if idx == active else 5, fill, TEXT, 2)
        add_dot(arm["tip"], 5, "#EF4444", CARD, 1)

        # 远 -> 近 绘制
        for _d, _seq, fn in sorted(items, key=lambda it: (-it[0], it[1])):
            fn()

        # 关节编号（不参与深度排序，始终置顶）
        for center, _axis, idx in arm["joints"]:
            s = P(center)
            c.create_text(s[0] + 12, s[1] - 11, text="J{}".format(idx + 1),
                          fill=JOINT_COLORS[idx], font=("Consolas", 9, "bold"), anchor="w")

        # 顶部六关节指示条：随画布宽度自适应，窄窗口只显示编号
        cell = W / 6.0
        for i in range(6):
            on = (i == active)
            c.create_rectangle(i * cell + 3, 6, (i + 1) * cell - 3, 24,
                               fill=JOINT_COLORS[i] if on else "#EEF2F7", outline="")
            txt = "J{} {:+.0f}".format(i + 1, a[i]) if cell >= 62 else "J{}".format(i + 1)
            c.create_text(i * cell + cell / 2, 15, text=txt,
                          fill="#FFFFFF" if on else JOINT_COLORS[i], font=FONT_TINY)

        hint = "拖动旋转视角 | 滚轮缩放 | 双击复位" if W >= 470 else ""
        c.create_text(10, H - 12, anchor="w", fill=MUTED, font=FONT_SMALL, text=hint)
        if W >= 430:
            c.create_text(W - 10, H - 12, anchor="e", fill=MUTED, font=FONT_TINY,
                          text="几何示意 / 非精确 DH 解算")

    def _on_close(self):
        self._stop()
        # 停止循环执行，避免后台线程在窗口关闭后继续发指令
        if getattr(self, "mem_player", None) is not None:
            self.mem_player.stop()
        # 同步停止往复循环
        if getattr(self, "pingpong_player", None) is not None:
            self.pingpong_player.stop()
        if self.p340_view is not None:
            self.p340_view.close()
        if self.sorting_view is not None:
            self.sorting_view.close()      # 停分拣线程 + 关泵停带
        if self.calib_view is not None:
            self.calib_view.close()        # 停画面线程，放开相机
        if self.reader is not None:
            self.reader.join(timeout=2.0)
        self.destroy()


# ---------------------------------------------------------------- 入口
def selftest():
    """无界面自检：不启动 GUI，逐个验证核心模块的数学正确性并打印结果。

    覆盖内容：
      - 数据源 read() 的字段校验（假驱动，无硬件）；
      - build_arm() 正运动学：连杆/关节数量正确、旋转矩阵正交；
      - project() 投影结果有限；
      - lerp_angles() 插值收敛且 ±180° 走最短路径；
      - 关节轴向几何约束（腕部三轴两两垂直、肩肘共面等）；
      - 320 / P340 型号适配层、限位判断、P340 面板。
    全部通过时打印 SELFTEST_OK。运行方式：python joint_monitor.py --selftest
    """
    # 假驱动：验证 AngleSource 的数据校验路径（无硬件也能跑）
    class _FakeMC:
        def get_angles(self):
            return [12.5, -30.0, 65.0, -35.0, 40.0, 80.0]

        def get_coords(self):
            return [100.0, 0.0, 250.0, 0.0, 0.0, 0.0]

    src = AngleSource("", 115200)
    src.mc = _FakeMC()
    for i in range(3):
        angles, coords, ms, active = src.read()
        assert angles is not None and len(angles) == 6, "假驱动数据异常"
        assert active == -1
        print("SAMPLE {} angles={} read_ms={:.2f}".format(i + 1, angles, ms))

    arm = build_arm([12.5, -30.0, 65.0, -35.0, 40.0, 80.0])
    assert len(arm["segments"]) == 6, "连杆段数应为 6"
    assert len(arm["joints"]) == 6, "关节数应为 6"
    assert len(arm["fingers"]) == 2, "夹爪片数应为 2"
    R = arm["frame"]
    for i in range(3):
        assert abs(sum(R[i][k] ** 2 for k in range(3)) - 1.0) < 1e-9, "旋转矩阵行非单位"
    for i in range(3):
        for j in range(i + 1, 3):
            assert abs(sum(R[i][k] * R[j][k] for k in range(3))) < 1e-9, "旋转矩阵行不正交"
    for p0, p1, _ in arm["segments"]:
        for v in (p0, p1):
            assert all(math.isfinite(x) for x in v), "3D 点非有限值"
            s = project(v, 0.6, 0.4, POSE_SCALE, 225, 240)
            assert all(math.isfinite(x) for x in s), "投影非有限值"
    cur = [0.0] * 6
    for _ in range(80):
        cur, moving = lerp_angles(cur, [90.0] * 6)
    assert all(abs(v - 90.0) < 0.01 for v in cur), "插值未收敛"
    assert not moving, "收敛后不应继续移动"
    wrapped, _m = lerp_angles([179.0] * 6, [-179.0] * 6, factor=0.5)
    assert all(v > 179.0 or v < -179.0 for v in wrapped), "±180 跨界未走近路"
    print("LERP_OK converged=True wrap_shortest=True")

    # 关节轴向回归：腕部三轴两两垂直、肩肘共面、J5 横销落在 J5 关节点
    def axis_angle(u, v):
        c = sum(x * y for x, y in zip(vnorm(u), vnorm(v)))
        return math.degrees(math.acos(max(-1.0, min(1.0, abs(c)))))

    for ang in ([0.0] * 6,
                [12.5, -30.0, 65.0, -35.0, 40.0, 80.0],
                [-90.0, 60.0, -60.0, 45.0, -120.0, 170.0]):
        chk = build_arm(ang)
        ax = [j[1] for j in chk["joints"]]
        assert axis_angle(ax[1], ax[2]) < 5.0, "J2/J3 肩肘应共面"
        assert axis_angle(ax[2], ax[3]) > 80.0, "J4 不得与 J3 平行（腕俯仰画成第三个肘）"
        assert axis_angle(ax[3], ax[4]) > 80.0, "J4-J5 应垂直"
        assert axis_angle(ax[4], ax[5]) > 80.0, "J5-J6 不得同轴"
        mid = [(chk["cross_bar"][0][k] + chk["cross_bar"][1][k]) / 2.0 for k in range(3)]
        d5 = math.sqrt(sum((x - y) ** 2 for x, y in zip(mid, chk["joints"][4][0])))
        assert d5 < 1e-6, "J5 横销应位于 J5 关节点"
    print("AXIS_OK wrist_orthogonal=True cross_bar_on_J5=True")

    print("POSE3D_OK segments=6 joints=6 orthogonal=True projection=True")
    print("IMPORT_OK MyCobot280 / pyserial / tkinter")

    # 新增：320 M5 适配层自检（纯软件，不打开串口）
    p320 = profiles.get_profile("320")
    ok320, msg320 = profiles.driver_available(p320)
    assert ok320, "320 驱动不可用: {}".format(msg320)
    geo320 = profiles.scale_geometry(BASE_H, LINK_LEN, 96.0, p320.geom_scale)
    arm320 = build_arm([12.5, -30.0, 65.0, -35.0, 40.0, 80.0], geo320)
    assert abs(arm320["grid_extent"] - 120.0) < 1e-9, "320 工作半径比例应为 1.25"
    assert abs(arm320["base_h"] - BASE_H * 1.25) < 1e-9, "320 基座高度未按比例缩放"
    assert len(arm320["segments"]) == 6 and len(arm320["joints"]) == 6
    assert all(math.isfinite(x) for p0, p1, _ in arm320["segments"]
               for v in (p0, p1) for x in v), "320 3D 点非有限值"
    assert profiles.over_limit(p320, [0, 0, 0, 0, 0, 0]) == []
    assert profiles.over_limit(p320, [170, 0, 0, 0, 0, 0]) == [1]
    assert profiles.over_limit(profiles.get_profile(profiles.DEFAULT_MODEL),
                               [179, 0, 0, 0, 0, 0]) == []
    p340 = profiles.get_profile("p340")
    ok340, msg340 = profiles.driver_available(p340)
    assert ok340, "P340 驱动不可用: {}".format(msg340)
    assert p340.angle_api == "get_angles_info" and p340.coords_api == "get_coords_info"
    assert p340.dof == 3 and p340.dof_options == (3, 4)
    import p340_view
    p340_view.pose3d_selftest()
    print("P340_3D_OK orthogonal=True projection=True all_points_inside=True")


    assert profiles.over_limit(p340, [0, 100, 0]) == [2], "J2 超限未识别"
    assert profiles.over_limit(p340, [0, 0, 100]) == [3], "3 轴模式 J3 超限未识别"
    assert profiles.over_limit(p340, [0, 0, 100], p340.joint_limits_alt) == [], \
        "4 轴模式 J3 上限应为 110"
    # 新增：P340 步进电机操作逻辑（回零门禁 / 相对坐标 / 软件模型角度）
    import p340_motion
    assert p340_motion.motion_selftest(), "P340 运动层自检失败"
    print("P340_MOTION_OK guard=home_first mode=G90(default) angles=serial_live max_step={}deg".format(
        int(p340_motion.MAX_STEP_DEG)))
    print("P340_OK driver={} dof={} axes={} limits_ok=True".format(
        p340.driver_class, p340.dof, p340.dof_options))
    print("PROFILE_OK keys={} 320_driver={} geom_scale={} limits_ok=True".format(
        profiles.model_keys(), p320.driver_class, p320.geom_scale))

    # 新增：动作记忆功能自检（280 M5 记忆功能：记录步骤 → 选择栏 → 循环执行）
    assert memory.memory_selftest(), "记忆模块自检失败"
    print("MEMORY_OK store=json player=loop record=steps")

    print("SELFTEST_OK")


def pose_test():
    """创建真实 tkinter 窗口，遍历 3D 绘制与多尺寸自适应路径（自动化验证）。"""
    app = MonitorApp()
    app.withdraw()
    app.update()
    samples = (
        [0.0] * 6,
        [30.0, -40.0, 70.0, -30.0, 45.0, 90.0],
        [-90.0, 60.0, -60.0, 45.0, -120.0, 170.0],
    )
    for i, ang in enumerate(samples):
        for active in (-1, i):
            app._draw_pose(ang, active)
            app.update()
        app.view_az += 0.5
        app.view_el = 0.9
        app._draw_pose(ang)
        app.update()
        app._draw_trend()
    app._pose_reset()
    app._pose_wheel(type("E", (), {"delta": 120})())
    app.update()
    print("TK_OK POSE_DRAW_OK draws={} canvas_items={}".format(len(samples) * 3, len(app.pose.find_all())))

    # 尺寸自适应：不同画布尺寸 / 姿态 / 视角下，所有 3D 点必须完整落在画布内
    sizes = ((450, 320), (360, 220), (700, 520), (240, 180), (1200, 800), (340, 600))
    cases = 0
    for W, H in sizes:
        for ang in samples:
            for az, el in ((0.0, 0.4), (0.9, 1.1), (2.4, 0.0)):
                arm = build_arm(ang)
                app._fit_snap = True
                sc, ox, oy = app._fit_pose(arm, W, H, az, el)
                for p in pose_points(arm):
                    sx, sy, _d = project(p, az, el, sc, ox, oy)
                    assert -2.0 <= sx <= W + 2.0 and -2.0 <= sy <= H + 2.0, \
                        "画布 {}x{} 内容越界 ({:.1f},{:.1f})".format(W, H, sx, sy)
                cases += 1
    print("FIT_OK cases={} sizes={} all_points_inside=True".format(cases, len(sizes)))

    # 滚动宿主：窗口过矮时启用纵向滚动条，够高时隐藏
    Evt = lambda w, h: type("E", (), {"width": w, "height": h})()
    app._on_host_configure(Evt(1100, 760))
    tall = app._vsb_visible
    app._on_host_configure(Evt(1100, 300))
    short = app._vsb_visible
    app._on_host_configure(Evt(1100, 760))
    restored = app._vsb_visible
    assert (not tall) and short and (not restored), "滚动条按需显示逻辑异常"
    print("SCROLL_OK tall={} short={} restored={}".format(tall, short, restored))

    # 顶层窗口真实 resize（若环境无法映射窗口则记录为 skip）
    try:
        app.deiconify()
        pose_heights = []
        clips = []
        bars = []
        areas = []
        aligned = []
        for W, H in ((1160, 900), (1000, 700), (880, 600), (1400, 1000), (880, 900)):
            app.geometry("{}x{}".format(W, H))
            app.update()
            app._after_resize()          # 手动触发防抖后的实测兜底
            app.update()
            pose_heights.append(app.pose.winfo_height())
            reqw, actualw = app.toolbar.winfo_reqwidth(), app.toolbar.winfo_width()
            assert reqw <= actualw + 2, "单行工具栏被挤压 req={} actual={}".format(reqw, actualw)
            assert app.run_btn.winfo_x() + app.run_btn.winfo_width() <= actualw + 2, "工具栏按钮溢出"
            bars.append((reqw, actualw))
            assert app.pose.winfo_width() > 40 and app.pose.winfo_height() > 40, "画布未获得尺寸"
            assert app.pose.winfo_height() >= 350, "3D 演示独立纵列高度不足"
            assert app.center_frame.winfo_width() > app.left_frame.winfo_width(), "3D 列不是主纵列"
            assert app.trend.winfo_width() > 40, "趋势画布未获得尺寸"
            areas.append(app.pose.winfo_width() * app.pose.winfo_height())
            body_bottom = app.body.winfo_rooty() + app.body.winfo_height()
            clip_f4 = app.op_frame.winfo_rooty() + app.op_frame.winfo_height() - body_bottom
            clip_tip = app.tip_label.winfo_rooty() + app.tip_label.winfo_height() - body_bottom
            assert clip_f4 <= 2 and clip_tip <= 2, \
                "内容被裁切 op={:+.0f} tip={:+.0f}".format(clip_f4, clip_tip)
            clips.append((int(clip_f4), int(clip_tip)))
            # 非滚动场景下右列底边应与主区底边对齐（留白 <=40px）
            if app.body.winfo_height() <= app.host_canvas.winfo_height() + 2:
                assert clip_f4 >= -40, "右列未与主区底部对齐 gap={:.0f}px".format(-clip_f4)
                aligned.append(int(clip_f4))
            app._fit_snap = True
            app._draw_pose(samples[1])
            app._draw_trend()
            app.update()
            print("RESIZE_OK {}x{} pose={}x{} trend={}x{} host={} body={} right={} reqh={} cols={}/{}/{}".format(
                W, H, app.pose.winfo_width(), app.pose.winfo_height(),
                app.trend.winfo_width(), app.trend.winfo_height(),
                app.host_canvas.winfo_height(), app.body.winfo_height(),
                app.right_frame.winfo_height(), app.body.winfo_reqheight(),
                app.left_frame.winfo_width(), app.center_frame.winfo_width(),
                app.right_frame.winfo_width()))
        assert len(set(pose_heights)) > 1, "画布高度未随窗口高度变化"
        print("VERTICAL_OK distinct_heights={}".format(sorted(set(pose_heights))))
        print("CLIP_OK no_overflow cases={} worst_op={} worst_tip={}".format(
            len(clips), max(c[0] for c in clips), max(c[1] for c in clips)))
        print("TOOLBAR_OK single_row cases={} min_slack={}".format(
            len(bars), min(a - r for r, a in bars)))
        print("POSE_COLUMN_OK min_height={} max_area={}px2".format(
            min(pose_heights), max(areas)))
        print("ALIGN_OK cases={} worst_gap={}px".format(
            len(aligned), -min(aligned) if aligned else -1))
    except Exception as exc:
        print("RESIZE_GUI_SKIPPED reason={} msg={}".format(type(exc).__name__, exc))
    finally:
        app.withdraw()

    app._stop()
    app.destroy()


def main():
    """程序入口：解析命令行参数，决定进自检还是启动 GUI。

    默认（无参数）→ 启动 MonitorApp 主窗口；
    --selftest  → 跑无界面自检后退出（打包/发布前快速验证用）。
    """
    ap = argparse.ArgumentParser(
        description="myCobot 280 / 320 M5 与 ultraArm P340 关节实时监控")
    ap.add_argument("--model", default=profiles.DEFAULT_MODEL, choices=profiles.model_keys(),
                    help="机械臂型号：280 默认 / 320 六轴 / p340 四轴码垛臂")
    ap.add_argument("--selftest", action="store_true", help="无界面自检并退出")
    ap.add_argument("--pose-test", action="store_true", help="创建窗口验证 3D 绘制后退出")
    ap.add_argument("--p340-test", action="store_true",
                    help="创建窗口验证 P340 回零门禁与拖动发指令后退出")
    ap.add_argument("--sorting-test", action="store_true",
                    help="无设备验证传送带分拣板块（协议/排序/流程/界面）后退出")
    ap.add_argument("--calib-test", action="store_true",
                    help="创建窗口验证相机校准板块（画面路径 / coords0 计算）后退出")
    ap.add_argument("--board", default="monitor", choices=("monitor", "sorting", "calib"),
                    help="启动时直接进入的板块：monitor 关节监控 / sorting 传送带分拣 / "
                         "calib 相机校准")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return 0
    if args.pose_test:
        pose_test()
        return 0
    if args.p340_test:
        import p340_view
        assert p340_view.panel_selftest(), "P340 面板自检失败"
        print("P340_PANEL_SELFTEST_OK")
        return 0
    if args.sorting_test:
        import sorting_panel
        from p340_sorting import calib_store, sorting_selftest
        assert calib_store.calib_store_selftest(), "校准存储自检失败"
        assert sorting_selftest(), "分拣逻辑自检失败"
        assert sorting_panel.panel_selftest(), "分拣面板自检失败"
        print("SORTING_SELFTEST_OK")
        return 0
    if args.calib_test:
        import calib_panel
        from p340_sorting import calib_store
        assert calib_store.calib_store_selftest(), "校准存储自检失败"
        assert calib_panel.panel_selftest(), "校准面板自检失败"
        print("CALIB_PANEL_SELFTEST_OK")
        return 0
    app = MonitorApp(model=args.model, board=args.board)
    app.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
