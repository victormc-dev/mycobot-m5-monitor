# coding=utf-8
"""「传送带分拣」板块（新板块，整合 Desktop/P340Sorting_Completed 的整套流程）。

从主界面工具栏左侧的「板块」下拉进入，与「关节监控」共用主区。三列布局：

    左列 —— 设备与工艺参数（3 个串口 / 2 个相机 / 吸盘补偿 / 速度 / 目标块数）
    中列 —— 启停控制 + **相机实时画面（含中心校准）** + 实时日志
    右列 —— 手动调试（传送带正反转、两臂回零、吸泵、单帧识别）

相机画面直接嵌在界面里（Canvas + PIL），不用另开 cv2 窗口：
  · 绿色十字 = 画面几何中心；黄色十字 = 校准中心（可点画面任意处设定）
  · 红点 = 当前识别到的 ArUco 码中心，底部实时显示与校准中心的像素/毫米偏差
  · 中心坐标校准：读臂 M114 绝对坐标 → 减掉视觉偏移 → 得到 coords0（画面中心
    对应的臂坐标），抓取目标 = coords0 + 视觉偏移，换工位不必逐点示教

所有阻塞操作（回零、识别、整套流程、预览读帧）都在后台线程执行，界面只通过
queue 收消息，不出现「点一下按钮窗口白掉」的情况；分拣运行中禁用会抢串口的手动按钮。

与 p340_view 一样，本模块不反向 import joint_monitor，颜色字体独立定义。
"""

from __future__ import annotations

import json
import os
import queue
import threading
import time

import tkinter as tk
from tkinter import ttk

from p340_sorting import arms as arms_mod
from p340_sorting import calibration
from p340_sorting import flow as flow_mod
from p340_sorting import protocol, vision

try:                                    # 内嵌画面依赖 Pillow；缺了只关画面，不拖垮板块
    from PIL import Image, ImageTk
    PIL_OK = True
except Exception:                       # pragma: no cover
    Image = ImageTk = None
    PIL_OK = False

# 与主界面一致的浅色主题
BG = "#F4F6F9"
CARD = "#FFFFFF"
TEXT = "#1F2937"
MUTED = "#6B7280"
GRID = "#E5E7EB"
OK_BG, OK_FG = "#ECFDF5", "#047857"
RUN_BG, RUN_FG = "#EFF6FF", "#1D4ED8"
BAD_BG, BAD_FG = "#FEF2F2", "#B91C1C"
FONT_UI = ("Microsoft YaHei UI", 10)
FONT_UI_B = ("Microsoft YaHei UI", 10, "bold")
FONT_SMALL = ("Microsoft YaHei UI", 9)
FONT_TINY = ("Microsoft YaHei UI", 8)
FONT_MONO = ("Consolas", 8)

LOG_MAX = 400          # 日志保留行数，超出丢弃最旧的


class SortingPanel(tk.Frame):
    """分拣板块面板。对外接口：start / stop / close。"""

    def __init__(self, parent, on_status=None):
        super().__init__(parent, bg=BG)
        self.on_status = on_status or (lambda _t: None)
        self.flow = None                 # 当前作业（SortingFlow 或 None）
        self.ui_q = queue.Queue()        # 工作线程 → 主线程消息
        self.belt = None                 # 手动调试用传送带
        self.dbg_feed = None             # 调试连接的两臂
        self.dbg_stack = None
        self._closing = False

        # 实时画面
        self.preview_evt = threading.Event()   # 置位 = 请求停止预览线程
        self._preview_thread = None
        self._preview_src = "feed"             # 预览哪台相机：feed / stack
        self._photo = None                      # 必须持有引用，否则 Tk 会回收成空白
        self._frame_buf = None                  # 最新帧 (rgb, w, h)，后台写、主线程读
        self._frame_lock = threading.Lock()
        self._marks = []                        # 最近一次识别结果（analyze 输出）
        self._img_box = (0, 0, 1, 1)            # 画面在 Canvas 里的实际显示矩形
        self._img_size = (1280, 720)
        self._fps = 0.0

        # 中心坐标校准：按相机序号存校准中心 (u, v)；coords0 按臂存 4 元坐标
        self.calib, self.coords0 = self._load_calib()
        self._arm_xyz = None                    # 最近一次「读臂坐标」的结果
        self._arm_from = ""                     # 读的是哪条臂（feed / stack）
        self._pick_mode = False                 # True = 下一次点击画面即设校准中心

        self._build()
        self.after(120, self._poll)
        self.after(60, self._pump_frames)
        ok, msg = vision.deps_ready()
        self._log("依赖检查：" + msg)
        self._log("三台设备分别接 USB：拆垛臂 / 码垛臂 / 传送带，串口不可重复。")
        self._log("点「开画面」可看相机实时图像，点画面任意处可将该点设为校准中心。")


    # ---------------------------------------------------------------- 布局
    def _build(self):
        # 标题行
        head = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        head.pack(fill="x", padx=10, pady=(10, 6))
        top = tk.Frame(head, bg=CARD)
        top.pack(fill="x")
        tk.Label(top, text="传送带分拣 · 拆垛 → 传送带 → 视觉码垛", bg=CARD, fg=TEXT,
                 font=FONT_UI_B).pack(side="left", padx=10, pady=(8, 2))
        tk.Label(top, text="ultraArm 分拣套装（双相机 + 双机械臂 + 传送带）", bg=CARD,
                 fg=MUTED, font=FONT_SMALL).pack(side="left", padx=4, pady=(8, 2))
        self.state_badge = tk.Label(top, text="● 待机", bg="#F1F5F9", fg=MUTED,
                                    font=FONT_UI_B, padx=8, pady=2)
        self.state_badge.pack(side="right", padx=10, pady=(8, 2))
        self.count_label = tk.Label(top, text="已码放 0 / 18   已上料 0   异常 0", bg=CARD,
                                    fg=MUTED, font=FONT_SMALL)
        self.count_label.pack(side="right", padx=8, pady=(8, 2))

        body = tk.Frame(self, bg=BG)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        body.grid_columnconfigure(0, weight=0, minsize=248)
        body.grid_columnconfigure(1, weight=1, minsize=330)
        body.grid_columnconfigure(2, weight=0, minsize=214)
        body.grid_rowconfigure(0, weight=1)
        self.body = body

        left = tk.Frame(body, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self._build_config(left)

        center = tk.Frame(body, bg=BG)
        center.grid(row=0, column=1, sticky="nsew")
        center.grid_rowconfigure(1, weight=1)      # 画面吃掉剩余高度，日志固定矮
        center.grid_columnconfigure(0, weight=1)
        self._build_control(center)
        self._build_preview(center)
        self._build_log(center)

        right = tk.Frame(body, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        right.grid(row=0, column=2, sticky="nsew", padx=(8, 0))
        self._build_manual(right)

    def _build_config(self, box):
        tk.Label(box, text="设备与参数", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            anchor="w", padx=12, pady=(8, 2))

        row = tk.Frame(box, bg=CARD)
        row.pack(fill="x", padx=12, pady=(0, 2))
        tk.Label(row, text="串口（点刷新扫描）", bg=CARD, fg=MUTED, font=FONT_TINY).pack(side="left")
        tk.Button(row, text="刷新", command=self._scan_ports, font=FONT_TINY, relief="flat",
                  bg="#EDF1F6", fg=TEXT, padx=6).pack(side="right", pady=2)

        self.port_vars = {}
        for key, label in (("feed", "拆垛臂"), ("stack", "码垛臂"), ("belt", "传送带")):
            line = tk.Frame(box, bg=CARD)
            line.pack(fill="x", padx=12, pady=1)
            tk.Label(line, text=label, bg=CARD, fg=TEXT, font=FONT_SMALL, width=6,
                     anchor="w").pack(side="left")
            var = tk.StringVar()
            self.port_vars[key] = var
            box_cb = ttk.Combobox(line, textvariable=var, width=12, state="readonly",
                                  font=FONT_SMALL, values=())
            box_cb.pack(side="left", padx=2)
            self.__dict__["port_box_" + key] = box_cb

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=3)

        self.var_feed_cam = tk.IntVar(value=2)
        self.var_stack_cam = tk.IntVar(value=1)
        self._spin_row(box, "拆垛相机", self.var_feed_cam, 0, 5)
        self._spin_row(box, "码垛相机", self.var_stack_cam, 0, 5)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=3)

        tk.Label(box, text="吸盘补偿 (mm)", bg=CARD, fg=MUTED, font=FONT_TINY).pack(
            anchor="w", padx=12)
        grid = tk.Frame(box, bg=CARD)
        grid.pack(fill="x", padx=12, pady=2)
        self.var_feed_px = tk.StringVar(value="-20")
        self.var_feed_py = tk.StringVar(value="-10")
        self.var_stack_px = tk.StringVar(value="0")
        self.var_stack_py = tk.StringVar(value="0")
        tk.Label(grid, text="X", bg=CARD, fg=MUTED, font=FONT_TINY).grid(
            row=0, column=1, padx=2)
        tk.Label(grid, text="Y", bg=CARD, fg=MUTED, font=FONT_TINY).grid(
            row=0, column=2, padx=2)
        for r, (name, vx, vy) in enumerate((("拆垛", self.var_feed_px, self.var_feed_py),
                                            ("码垛", self.var_stack_px, self.var_stack_py))):
            tk.Label(grid, text=name, bg=CARD, fg=TEXT, font=FONT_SMALL).grid(
                row=r + 1, column=0, sticky="w")
            tk.Entry(grid, textvariable=vx, width=5, font=FONT_SMALL, relief="flat",
                     bg="#F3F5F8").grid(row=r + 1, column=1, padx=2, pady=1)
            tk.Entry(grid, textvariable=vy, width=5, font=FONT_SMALL, relief="flat",
                     bg="#F3F5F8").grid(row=r + 1, column=2, padx=2, pady=1)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=3)

        self.var_arm_speed = tk.StringVar(value="150")
        self.var_belt_speed = tk.StringVar(value="100")
        self.var_belt_sec = tk.StringVar(value="7.0")
        self.var_target = tk.StringVar(value="18")
        self._entry_row(box, "臂速度", self.var_arm_speed, "0~200")
        self._entry_row(box, "带速度", self.var_belt_speed, "0~100")
        self._entry_row(box, "带运行 s", self.var_belt_sec, "24V→7 / 12V→5")
        self._entry_row(box, "目标块数", self.var_target, "1~18")

        self.var_home = tk.BooleanVar(value=True)
        self.var_dry = tk.BooleanVar(value=False)
        for text, var, tip in (("开始前先回零", self.var_home, ""),
                               ("演练模式（不发指令）", self.var_dry, "")):
            tk.Checkbutton(box, text=text, variable=var, bg=CARD, fg=TEXT,
                           font=FONT_SMALL, anchor="w", selectcolor=CARD,
                           activebackground=CARD, pady=0).pack(fill="x", padx=10)

    def _spin_row(self, box, label, var, lo, hi):
        line = tk.Frame(box, bg=CARD)
        line.pack(fill="x", padx=12, pady=1)
        tk.Label(line, text=label, bg=CARD, fg=TEXT, font=FONT_SMALL, width=6,
                 anchor="w").pack(side="left")
        tk.Spinbox(line, from_=lo, to=hi, textvariable=var, width=5, font=FONT_SMALL,
                   relief="flat", bg="#F3F5F8").pack(side="left", padx=2)

    def _entry_row(self, box, label, var, tip=""):
        line = tk.Frame(box, bg=CARD)
        line.pack(fill="x", padx=12)
        tk.Label(line, text=label, bg=CARD, fg=TEXT, font=FONT_SMALL, width=7,
                 anchor="w").pack(side="left")
        tk.Entry(line, textvariable=var, width=6, font=FONT_SMALL, relief="flat",
                 bg="#F3F5F8").pack(side="left", padx=2)
        if tip:
            tk.Label(line, text=tip, bg=CARD, fg=MUTED, font=FONT_TINY).pack(side="left")

    def _build_control(self, box):
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=0, column=0, sticky="ew")
        btn_row = tk.Frame(card, bg=CARD)
        btn_row.pack(fill="x", padx=10, pady=(7, 3))
        self.start_btn = tk.Button(btn_row, text="开始分拣", command=self.start,
                                   font=FONT_UI_B, bg="#2563EB", fg="white",
                                   relief="flat", padx=14, pady=4)
        self.start_btn.pack(side="left")
        self.stop_btn = tk.Button(btn_row, text="停止", command=self.stop, font=FONT_UI_B,
                                  bg="#E5E7EB", fg="white", relief="flat", padx=14, pady=4,
                                  disabledforeground="#9CA3AF", state="disabled")
        self.stop_btn.pack(side="left", padx=6)
        self.step_label = tk.Label(btn_row, text="当前：待机", bg=CARD, fg=MUTED,
                                   font=FONT_SMALL)
        self.step_label.pack(side="left", padx=10)

        self.progress = ttk.Progressbar(card, orient="horizontal", mode="determinate",
                                        maximum=18)
        self.progress.pack(fill="x", padx=10, pady=(0, 2))
        tk.Label(card, text="拆垛识别 6 块 → 吸放上带 → 开带 → 码垛识别位姿 → 抓取落槽",
                 bg=CARD, fg=MUTED, font=FONT_TINY, anchor="w").pack(
            fill="x", padx=10, pady=(0, 5))

    def _build_preview(self, box):
        """相机实时画面卡：画面 + 中心校准工具条。

        画面用 Canvas 承载（不是 Label），因为要在图上叠"画面中心 / 校准中心"两条
        十字线；点击画面任意位置即可把该点设为校准中心。
        """
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        card.grid_rowconfigure(1, weight=1)
        card.grid_columnconfigure(0, weight=1)

        head = tk.Frame(card, bg=CARD)
        head.grid(row=0, column=0, sticky="ew", padx=10, pady=(6, 2))
        tk.Label(head, text="相机画面", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(side="left")
        self.preview_btn = tk.Button(head, text="开画面", command=self.toggle_preview,
                                     font=FONT_TINY, bg="#EDF1F6", fg=TEXT, relief="flat",
                                     padx=8, pady=1)
        self.preview_btn.pack(side="left", padx=(8, 4))
        self.cam_src_var = tk.StringVar(value="拆垛相机")
        src = ttk.Combobox(head, textvariable=self.cam_src_var, width=8, state="readonly",
                           font=FONT_TINY, values=("拆垛相机", "码垛相机"))
        src.pack(side="left", padx=2)
        src.bind("<<ComboboxSelected>>", self._on_preview_src)
        self.cam_src_box = src
        self.preview_info = tk.Label(head, text="未开启", bg=CARD,
                                     fg=MUTED, font=FONT_TINY)
        self.preview_info.pack(side="right")

        self.canvas = tk.Canvas(card, bg="#0B1220", height=200, highlightthickness=0,
                                cursor="crosshair")
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=10)
        self.canvas.bind("<Button-1>", self._on_canvas_click)
        self.canvas.bind("<Configure>", lambda _e: self._redraw_frame())
        self._canvas_hint()

        foot = tk.Frame(card, bg=CARD)
        foot.grid(row=2, column=0, sticky="ew", padx=10, pady=(3, 5))
        self.calib_label = tk.Label(foot, text="校准中心：画面中心（未设）", bg=CARD, fg=MUTED,
                                    font=FONT_TINY, anchor="w")
        self.calib_label.pack(fill="x")
        self.coords0_label = tk.Label(foot, text="coords0：未校准（读臂坐标 → 算中心）",
                                      bg=CARD, fg=MUTED, font=FONT_TINY, anchor="w")
        self.coords0_label.pack(fill="x")
        btns = tk.Frame(foot, bg=CARD)
        btns.pack(fill="x", pady=(2, 0))
        for text, cmd in (("读臂坐标", self._read_arm_coords),
                          ("算 coords0", self._calib_solve_coords0),
                          ("清除", self._calib_clear),
                          ("设为中心", self._calib_frame_center)):
            tk.Button(btns, text=text, command=cmd, font=FONT_TINY, bg="#EDF1F6", fg=TEXT,
                      relief="flat", padx=5, pady=1).pack(side="left", padx=(0, 3))

    def _canvas_hint(self):
        self.canvas.delete("hint")
        cw, ch = max(self.canvas.winfo_width(), 320), max(self.canvas.winfo_height(), 150)
        self.canvas.create_text(cw // 2, ch // 2, text="点「开画面」显示相机实时图像",
                                fill="#475569", font=FONT_SMALL, tags="hint")

    def _build_log(self, box):
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        head = tk.Frame(card, bg=CARD)
        head.pack(fill="x", padx=10, pady=(6, 2))
        tk.Label(head, text="运行日志", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(side="left")
        tk.Button(head, text="清空", command=self._clear_log, font=FONT_TINY, relief="flat",
                  bg="#EDF1F6", fg=TEXT, padx=6).pack(side="right")
        wrap = tk.Frame(card, bg=CARD)
        wrap.pack(fill="x", padx=10, pady=(0, 6))
        self.log_text = tk.Text(wrap, height=3, width=40, bg="#0F172A", fg="#E2E8F0",
                                insertbackground="#E2E8F0", font=FONT_MONO,
                                relief="flat", wrap="word", state="disabled",
                                padx=3, pady=0, borderwidth=0, highlightthickness=0)
        vsb = ttk.Scrollbar(wrap, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        self.log_text.pack(side="left", fill="both", expand=True)

    def _build_manual(self, box):
        tk.Label(box, text="手动调试", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            anchor="w", padx=12, pady=(10, 2))
        tk.Label(box, text="运行中自动禁用，避免抢串口", bg=CARD, fg=MUTED,
                 font=FONT_TINY).pack(anchor="w", padx=12, pady=(0, 6))

        self.belt_speed_var = tk.StringVar(value="60")
        line = tk.Frame(box, bg=CARD)
        line.pack(fill="x", padx=12, pady=2)
        tk.Label(line, text="带速", bg=CARD, fg=TEXT, font=FONT_SMALL).pack(side="left")
        tk.Entry(line, textvariable=self.belt_speed_var, width=5, font=FONT_SMALL,
                 relief="flat", bg="#F3F5F8").pack(side="left", padx=4)

        btns = tk.Frame(box, bg=CARD)
        btns.pack(fill="x", padx=10, pady=2)
        self.btn_belt_on = tk.Button(btns, text="传送带开", command=self._belt_on,
                                     font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                     padx=8, pady=2)
        self.btn_belt_on.grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        self.btn_belt_off = tk.Button(btns, text="传送带关", command=self._belt_off,
                                      font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                      padx=8, pady=2)
        self.btn_belt_off.grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        btns.grid_columnconfigure(0, weight=1)
        btns.grid_columnconfigure(1, weight=1)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=3)

        self.btn_dbg = tk.Button(box, text="连接两臂（调试）", command=self._toggle_debug,
                                 font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                 padx=8, pady=3)
        self.btn_dbg.pack(fill="x", padx=12, pady=2)
        self.btn_home = tk.Button(box, text="两臂回零 G28", command=self._debug_home,
                                  font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                  padx=8, pady=3, state="disabled")
        self.btn_home.pack(fill="x", padx=12, pady=2)
        self.btn_pump = tk.Button(box, text="码垛臂吸泵 开/关", command=self._toggle_pump,
                                  font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                  padx=8, pady=3, state="disabled")
        self.btn_pump.pack(fill="x", padx=12, pady=2)
        self.btn_detect = tk.Button(box, text="单帧识别（相机自检）", command=self._detect_once,
                                    font=FONT_SMALL, bg="#EDF1F6", fg=TEXT, relief="flat",
                                    padx=8, pady=3)
        self.btn_detect.pack(fill="x", padx=12, pady=2)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=3)
        tk.Label(box, text="标定提示", bg=CARD, fg=TEXT, font=FONT_SMALL).pack(
            anchor="w", padx=12)
        tk.Label(box, text="抓取基准点 = 中列「算 coords0」的结果；未校准\n"
                           "时回落官方示教值。相机内参在 p340_sorting/vision.py。",
                 bg=CARD, fg=MUTED, font=FONT_TINY, justify="left").pack(
            anchor="w", padx=12, pady=(0, 10))

    # ---------------------------------------------------------------- 实时画面
    def _calib_path(self):
        base = os.path.join(os.path.expanduser("~"), ".mycobot")
        try:
            os.makedirs(base, exist_ok=True)
        except Exception:
            return os.path.join(os.path.expanduser("~"), ".mycobot_sorting_calib.json")
        return os.path.join(base, "sorting_calib.json")

    def _load_calib(self):
        """读取校准中心与 coords0；文件坏了就当没有，绝不让它拦住启动。

        兼容旧版格式（顶层就是 {相机序号: [u, v]}）。
        """
        empty = ({}, {})
        try:
            with open(self._calib_path(), "r", encoding="utf-8") as fh:
                raw = json.load(fh)
        except Exception:
            return empty
        if not isinstance(raw, dict):
            return empty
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

    def _save_calib(self):
        payload = {"version": 2,
                   "centers": {str(k): v for k, v in self.calib.items()},
                   "coords0": self.coords0}
        try:
            with open(self._calib_path(), "w", encoding="utf-8") as fh:
                json.dump(payload, fh, ensure_ascii=False, indent=1)
        except Exception as exc:
            self._log("校准值保存失败：{}".format(exc))

    def _cam_index(self):
        src = self.cam_src_var.get()
        var = self.var_stack_cam if src == "码垛相机" else self.var_feed_cam
        return self._num(var, 0, int)

    def _pump_vars(self):
        """当前预览相机对应的吸盘补偿输入框。"""
        if self.cam_src_var.get() == "码垛相机":
            return self.var_stack_px, self.var_stack_py
        return self.var_feed_px, self.var_feed_py

    def _on_preview_src(self, _evt=None):
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._stop_preview()
            self.after(300, self._start_preview)      # 换相机 = 重开一次
        self._update_calib_label()
        self._redraw_frame(force=True)

    def toggle_preview(self):
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._stop_preview()
        else:
            self._start_preview()

    def _start_preview(self):
        ok, msg = vision.deps_ready()
        if not ok:
            self._log(msg)
            self.on_status("画面未开启：缺 opencv")
            return
        if not PIL_OK:
            self._log("未安装 Pillow，无法在界面内显示画面：pip install pillow")
            return
        idx = self._cam_index()
        # 上一轮线程可能还在 release 相机，等它退出再开，避免两个线程抢同一个设备
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self.preview_evt.set()
            self._preview_thread.join(0.8)
        self.preview_evt = threading.Event()
        self._preview_thread = threading.Thread(
            target=self._preview_loop, args=(idx, self.preview_evt), daemon=True)
        self._preview_thread.start()
        self.preview_btn.configure(text="关画面", bg="#FEE2E2", fg="#991B1B")
        self.preview_info.configure(text="相机 {} 启动中…".format(idx))
        self._log("打开相机 {} 实时画面".format(idx))
        self.on_status("相机画面：相机 {}".format(idx))

    def pause_preview(self):
        """切到别的板块时暂停取图（省 CPU、放相机），切回来自动恢复。"""
        alive = self._preview_thread is not None and self._preview_thread.is_alive()
        self._preview_was_on = alive
        if alive:
            self._stop_preview()

    def resume_preview(self):
        if getattr(self, "_preview_was_on", False):
            self._preview_was_on = False
            self._start_preview()

    def _stop_preview(self):
        self.preview_evt.set()
        self.preview_btn.configure(text="开画面", bg="#EDF1F6", fg=TEXT)
        self.preview_info.configure(text="已关闭")
        self._photo = None
        self.canvas.delete("frame")
        self._canvas_hint()

    def _preview_loop(self, idx, evt):
        """后台读帧线程：取图 → 每 5 帧识别一次 → 叠加 → 交主线程显示。"""
        cam = None
        try:
            cam = vision.ArucoCamera(idx, preview=False).open()
            n = 0
            while not evt.is_set() and not self._closing:
                img = cam.read_frame()
                n += 1
                if n == 1 or n % 5 == 0:
                    rows, corners, ids = cam.analyze(img)
                    if corners is not None and len(corners) > 0:
                        cam._cv.aruco.drawDetectedMarkers(img, corners, ids)
                    self._marks = rows
                    self.ui_q.put(("marks", len(rows)))
                self._img_size = (img.shape[1], img.shape[0])
                vision.overlay(img, self._marks, self.calib.get(int(idx)))
                rgb = vision.to_rgb(img)
                with self._frame_lock:
                    self._frame_buf = (rgb, rgb.shape[1], rgb.shape[0])
                evt.wait(0.055)                       # ≈18 fps，别把 CPU 吃满
        except Exception as exc:
            self.ui_q.put(("preview_err", "{}: {}".format(type(exc).__name__, exc)))
        finally:
            if cam is not None:
                cam.close()
            self.ui_q.put(("preview_stop", None))

    def _pump_frames(self):
        """主线程渲染 tick（~18 fps）：只在有新帧或画布尺寸变了才重绘。"""
        try:
            self._draw_frame()
            if not self._closing and self.winfo_exists():
                self.after(55, self._pump_frames)
        except tk.TclError:
            return

    def _draw_frame(self):
        if not PIL_OK:
            return
        with self._frame_lock:
            buf, self._frame_buf = self._frame_buf, None
        had_new = buf is not None
        if had_new:
            self._last_rgb = buf
        buf = getattr(self, "_last_rgb", None)
        if buf is None:
            return
        cw, ch = self.canvas.winfo_width(), self.canvas.winfo_height()
        if cw < 40 or ch < 40:
            return
        if not had_new and (cw, ch) == getattr(self, "_draw_size", None):
            return                                    # 无新帧且尺寸未变，跳过重绘
        rgb, w, h = buf
        scale = min(cw / float(w), ch / float(h))
        dw, dh = max(1, int(w * scale)), max(1, int(h * scale))
        ox, oy = (cw - dw) // 2, (ch - dh) // 2
        try:
            resample = getattr(getattr(Image, "Resampling", Image), "BILINEAR")
            pil = Image.fromarray(rgb).resize((dw, dh), resample)
            photo = ImageTk.PhotoImage(pil)
        except Exception as exc:
            self.preview_info.configure(text="画面渲染失败：{}".format(exc))
            return
        self.canvas.delete("hint")
        self.canvas.delete("frame")
        self.canvas.create_image(ox, oy, anchor="nw", image=photo, tags="frame")
        self._photo = photo                           # 保住引用，否则图会消失
        self._img_box = (ox, oy, dw, dh)
        self._draw_size = (cw, ch)
        # 帧率统计（1 秒窗口）
        now = time.time()
        self._fps_n = getattr(self, "_fps_n", 0) + 1
        if now - getattr(self, "_fps_t0", 0) >= 1.0:
            self._fps = self._fps_n / (now - getattr(self, "_fps_t0", now - 1))
            self._fps_n, self._fps_t0 = 0, now
            self.preview_info.configure(
                text="相机 {} · {:.0f} fps · 识别 {} 个码".format(
                    self._cam_index(), self._fps, len(self._marks)))

    def _redraw_frame(self, force=False):
        if force:
            self._draw_size = None
            self._last_rgb = getattr(self, "_last_rgb", None)
        self._draw_frame()

    # ---------------------------------------------------------------- 中心校准
    def _on_canvas_click(self, evt):
        """点画面任意处 = 把该点设为校准中心（像素坐标，按原图换算）。"""
        ox, oy, dw, dh = self._img_box
        if dw <= 1 or dh <= 1:
            return
        if not (ox <= evt.x <= ox + dw and oy <= evt.y <= oy + dh):
            return
        u = (evt.x - ox) / float(dw) * self._img_size[0]
        v = (evt.y - oy) / float(dh) * self._img_size[1]
        self._set_calib(u, v)

    def _set_calib(self, u, v):
        idx = int(self._cam_index())
        self.calib[idx] = [round(float(u), 1), round(float(v), 1)]
        self._save_calib()
        self._log("相机 {} 校准中心 → ({:.0f}, {:.0f}) px".format(idx, u, v))
        self._update_calib_label()
        self._redraw_frame(force=True)

    def _calib_frame_center(self):
        w, h = self._img_size
        self._set_calib(w / 2.0, h / 2.0)

    def _calib_clear(self):
        idx = int(self._cam_index())
        which = self._which_arm()
        changed = False
        if idx in self.calib:
            self.calib.pop(idx)
            changed = True
            self._log("相机 {} 校准中心已清除（回到画面中心）".format(idx))
        if which in self.coords0:
            self.coords0.pop(which)
            changed = True
            self._log("{}臂 coords0 已清除（回落原版示教值）".format(self._arm_name()))
        if changed:
            self._save_calib()
        self._update_calib_label()
        self._redraw_frame(force=True)

    def _arm_name(self):
        return "码垛" if self._which_arm() == "stack" else "拆垛"

    def _which_arm(self):
        """预览哪台相机，就用哪条臂做校准（拆垛相机 ↔ 拆垛臂）。"""
        return "stack" if self.cam_src_var.get() == "码垛相机" else "feed"

    def _arm_port(self):
        key = "stack" if self._which_arm() == "stack" else "feed"
        return self.port_vars[key].get().strip()

    def _read_arm_coords(self):
        """读对应臂的 M114 绝对坐标。

        优先用「连接两臂（调试）」已经打开的串口；没连就临时开一次、读完立刻关，
        避免和分拣流程抢串口。读之前必须已 G28 回零，否则坐标是上次的残值。
        """
        if self.flow is not None and self.flow.running:
            self._log("分拣运行中串口被流程占用，先停止再读坐标")
            return None
        which = self._which_arm()
        name = self._arm_name()
        arm = self.dbg_stack if which == "stack" else self.dbg_feed
        robot = getattr(arm, "robot", None) if arm is not None else None
        tmp = None
        try:
            if robot is None:
                port = self._arm_port()
                if not port:
                    self._log("请先在左列选择{}臂串口".format(name))
                    return None
                import bootstrap  # noqa: F401  venv 优先，回退 vendor
                from pymycobot.ultraArm import ultraArm
                tmp = ultraArm(port)
                robot = tmp
            import p340_motion
            coords = p340_motion.read_coords(robot, timeout=1.2)
        except Exception as exc:
            self._log("读{}臂坐标失败：{}: {}".format(name, type(exc).__name__, exc))
            return None
        finally:
            if tmp is not None:
                try:
                    tmp._serial_port.close()
                except Exception:
                    pass
        if not coords or len(coords) < 3:
            self._log("{}臂读坐标无应答：确认已 G28 回零、串口正确、波特率 115200".format(name))
            return None
        self._arm_xyz = [round(float(v), 2) for v in coords[:4]]
        self._arm_from = which
        self._log("{}臂 M114 读数 = {}".format(name, calibration.fmt_coords(self._arm_xyz)))
        self._log("  前提：吸盘已贴住码面、第 4 轴已到抓取姿态；否则 coords0 会带上这个偏差")
        self._update_calib_label()
        self.on_status("{}臂坐标 {}".format(name, calibration.fmt_coords(self._arm_xyz)))
        return self._arm_xyz

    def _calib_solve_coords0(self):
        """视觉相对偏移 + 臂绝对坐标 → coords0（画面中心对应的臂坐标）。

        木块在画面里偏 (Δu, Δv)，臂已移到该木块正上方读到 (X, Y, Z)，
        则画面中心那一点 = (X − 世界Δx, Y − 世界Δy)。世界偏移的轴与符号由
        calibration.AXIS_MAP 给出，必须与 actions 里 `bx + x, by - y` /
        `grab[0] + x, grab[1] + y` 的写法一致。
        """
        which = self._which_arm()
        name = self._arm_name()
        idx = int(self._cam_index())
        off = vision.center_offset(self._marks, self.calib.get(idx), self._img_size)
        if not off:
            self._log("画面里没有识别到 ArUco 码：把木块摆进视野、开画面看清码再算")
            return None
        if self._arm_xyz is None or self._arm_from != which:
            if not self._read_arm_coords():       # 没读过或读的是另一条臂，补读一次
                return None
        try:
            c0 = calibration.solve_coords0(which, self._arm_xyz, off["du_mm"], off["dv_mm"])
        except ValueError as exc:
            self._log("算 coords0 失败：{}".format(exc))
            return None
        self.coords0[which] = c0
        self._save_calib()
        # coords0 已经把「相机轴心 ↔ 吸盘」的系统偏差吸收掉了；pump 补偿再叠一次
        # 等于重复平移，会让抓取点偏掉，所以校准成功就把该臂补偿归零。
        vx, vy = ((self.var_stack_px, self.var_stack_py) if which == "stack"
                  else (self.var_feed_px, self.var_feed_py))
        old = (self._num(vx, 0.0), self._num(vy, 0.0))
        if abs(old[0]) > 1e-6 or abs(old[1]) > 1e-6:
            vx.set("0")
            vy.set("0")
            self._log("  吸盘补偿由 ({:g}, {:g}) 归零：偏差已由 coords0 吸收".format(*old))
        self._log("中心校准（{}臂）码 #{}：".format(name, off["id"]))
        self._log("  视觉偏差 Δu={:+.1f}px Δv={:+.1f}px ≈ ({:+.2f}, {:+.2f})mm（z={:.0f}mm）"
                  .format(off["du_px"], off["dv_px"], off["du_mm"], off["dv_mm"], off["z"]))
        self._log("  映射：{}".format(calibration.AXIS_HINT.get(which, "")))
        self._log("  coords0 = {}（已保存，开始分拣时作为抓取基准）"
                  .format(calibration.fmt_coords(c0)))
        self._log("  校验：该块目标 = {}".format(
            calibration.fmt_coords(calibration.target_coords(which, c0, off["du_mm"], off["dv_mm"]))))
        self._update_calib_label()
        self.on_status("coords0 已写入：" + calibration.fmt_coords(c0))
        return c0

    def _update_calib_label(self):
        idx = int(self._cam_index())
        c = self.calib.get(idx)
        if c:
            text = "校准中心：({:.0f}, {:.0f}) px".format(c[0], c[1])
        else:
            text = "校准中心：画面中心（未设）"
        off = vision.center_offset(self._marks, c, self._img_size)
        if off:
            text += "   #{} Δu={:+.1f}px Δv={:+.1f}px ≈ ({:+.2f}, {:+.2f})mm".format(
                off["id"], off["du_px"], off["dv_px"], off["du_mm"], off["dv_mm"])
        self.calib_label.configure(text=text, fg=TEXT if c else MUTED)

        which = self._which_arm()
        c0 = self.coords0.get(which)
        if c0:
            extra = ""
            if self._arm_xyz is not None and self._arm_from == which:
                extra = "   臂读数 {}".format(calibration.fmt_coords(self._arm_xyz))
            self.coords0_label.configure(
                text="coords0（{}臂）= {}{}".format(self._arm_name(),
                                                   calibration.fmt_coords(c0), extra),
                fg=TEXT)
        else:
            self.coords0_label.configure(
                text="coords0（{}臂）：未校准 — 移臂到木块正上方 → 读臂坐标 → 算 coords0"
                     .format(self._arm_name()), fg=MUTED)

    # ---------------------------------------------------------------- 日志
    def _log(self, text):
        """线程安全：任何线程都能调，统一入队由主线程写控件。"""
        self.ui_q.put(("log", str(text)))

    def _poll(self):
        try:
            while True:
                kind, payload = self.ui_q.get_nowait()
                if kind == "log":
                    self._append(payload)
                elif kind == "stats":
                    self._apply_stats(payload)
                elif kind == "debug_ok":
                    self._debug_btn_state()
                elif kind == "marks":
                    self._update_calib_label()
                elif kind == "preview_err":
                    self._log("画面错误：" + str(payload))
                    self._stop_preview()
                elif kind == "preview_stop":
                    if str(self.preview_btn["text"]) == "关画面":
                        self.preview_btn.configure(text="开画面", bg="#EDF1F6", fg=TEXT)
                    self.preview_info.configure(text="已停止")
        except queue.Empty:
            pass
        try:                                # 窗口已销毁时别再挂 after，否则 Tcl 报错
            if self._closing or not self.winfo_exists():
                return
            self.after(120, self._poll)
        except tk.TclError:
            return

    def _append(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", "[{}] {}\n".format(stamp, text))
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > LOG_MAX:
            self.log_text.delete("1.0", "{}.0".format(lines - LOG_MAX))
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _clear_log(self):
        self.log_text.configure(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.configure(state="disabled")

    # ---------------------------------------------------------------- 参数
    def _scan_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except Exception as exc:
            self._log("扫描串口失败：{}".format(exc))
            return
        for key in ("feed", "stack", "belt"):
            self.__dict__["port_box_" + key]["values"] = ports
        # 按顺序预填，减少手工选择；用户仍可下拉改
        for key, port in zip(("feed", "stack", "belt"), ports[:3]):
            if not self.port_vars[key].get():
                self.port_vars[key].set(port)
        self._log("扫描到 {} 个串口：{}".format(len(ports), ", ".join(ports) or "无"))
        self.on_status("串口已刷新，共 {} 个".format(len(ports)))

    def _num(self, var, default, cast=float):
        try:
            return cast(str(var.get()).strip())
        except (TypeError, ValueError):
            return default

    def _collect(self):
        return flow_mod.SortingConfig(
            feed_port=self.port_vars["feed"].get().strip(),
            stack_port=self.port_vars["stack"].get().strip(),
            belt_port=self.port_vars["belt"].get().strip(),
            feed_cam=self._num(self.var_feed_cam, 2, int),
            stack_cam=self._num(self.var_stack_cam, 1, int),
            feed_pump_x=self._num(self.var_feed_px, -20.0),
            feed_pump_y=self._num(self.var_feed_py, -10.0),
            stack_pump_x=self._num(self.var_stack_px, 0.0),
            stack_pump_y=self._num(self.var_stack_py, 0.0),
            feed_coords0=tuple(self.coords0.get("feed") or ()),
            stack_coords0=tuple(self.coords0.get("stack") or ()),
            arm_speed=self._num(self.var_arm_speed, 150, int),
            belt_speed=self._num(self.var_belt_speed, 100, int),
            belt_run_sec=self._num(self.var_belt_sec, 7.0),
            target_blocks=self._num(self.var_target, 18, int),
            stack_x_shift=10.0,
            stack_y_shift=10.0,
            home_on_start=bool(self.var_home.get()),
            dry_run=bool(self.var_dry.get()),
            preview=False)          # 画面已内嵌，不再弹 cv2 窗口

    # ---------------------------------------------------------------- 启停
    def start(self):
        if self.flow is not None and self.flow.running:
            self._log("分拣已在运行，先停止再重新开始")
            return
        self._release_manual()          # 手动连接占用的串口先放开
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._stop_preview()        # 相机要被流程独占，先关画面
            self._log("分拣运行需独占相机，已关闭实时画面")
        cfg = self._collect()
        err = cfg.validate()
        if err:
            self._log("无法开始：" + err)
            self.on_status("分拣未开始：" + err)
            return
        missing = [name for key, name in (("feed", "拆垛"), ("stack", "码垛"))
                   if not getattr(cfg, key + "_coords0", ())]
        if missing and not cfg.dry_run:
            self._log("提示：{}臂未做中心校准，抓取点仍用原版示教值；"
                      "换过工位请先「读臂坐标 → 算 coords0」".format("、".join(missing)))
        self.flow = flow_mod.SortingFlow(cfg, log=self._log, stats=self._stats)
        if not self.flow.start():
            self._log("流程启动失败，检查参数与设备")
            return
        self.progress.configure(maximum=max(1, cfg.target_blocks))
        self.progress["value"] = 0
        self.start_btn.configure(state="disabled", bg="#E5E7EB",
                                disabledforeground="#9CA3AF")
        self.stop_btn.configure(state="normal", bg="#DC2626")
        self._set_manual_enabled(False)
        self._set_badge("运行中", RUN_BG, RUN_FG, "● 运行中")
        self._log("开始分拣：目标 {} 块{}".format(
            cfg.target_blocks, "（演练模式，不发真实指令）" if cfg.dry_run else ""))
        self.on_status("分拣运行中")

    def stop(self):
        if self.flow is None:
            return
        if not self.flow.running:
            self._log("当前没有运行中的作业")
            return
        self._log("收到停止请求，等待当前动作收尾（关泵、停带）…")
        self.flow.stop()
        self._set_badge("停止中", BAD_BG, BAD_FG, "● 停止中")
        self.on_status("分拣停止中")

    def _stats(self, data):
        self.ui_q.put(("stats", data))

    def _apply_stats(self, data):
        placed, fed = data.get("placed", 0), data.get("fed", 0)
        total = self._num(self.var_target, 18, int)
        self.progress.configure(maximum=max(1, total), value=min(placed, total))
        self.count_label.configure(text="已码放 {} / {}   已上料 {}   异常 {}".format(
            placed, total, fed, data.get("errors", 0)))
        state = data.get("state", "")
        self.step_label.configure(text="当前：" + (state or "待机"))
        if data.get("running"):
            self.start_btn.configure(state="disabled", bg="#E5E7EB",
                                    disabledforeground="#9CA3AF")
            self.stop_btn.configure(state="normal", bg="#DC2626")
            self._set_badge("运行中", RUN_BG, RUN_FG, "● 运行中")
            return
        self.start_btn.configure(state="normal", bg="#2563EB")
        self.stop_btn.configure(state="disabled", bg="#E5E7EB")
        self._set_manual_enabled(True)
        if state == "已完成":
            self._set_badge("已完成", OK_BG, OK_FG, "● 已完成")
            self.on_status("分拣完成，共码放 {} 块".format(placed))
        elif state in ("异常停止", "已停止"):
            self._set_badge(state, BAD_BG, BAD_FG, "● " + state)
            self.on_status("分拣{}".format(state))

    def _set_badge(self, _key, bg, fg, text):
        self.state_badge.configure(text=text, bg=bg, fg=fg)

    # ---------------------------------------------------------------- 手动调试
    def _set_manual_enabled(self, enabled):
        state = "normal" if enabled else "disabled"
        for btn in (self.btn_belt_on, self.btn_belt_off, self.btn_detect, self.btn_dbg,
                    self.preview_btn):
            btn.configure(state=state)
        self.cam_src_box.configure(state="readonly" if enabled else "disabled")
        if not enabled:
            self.btn_home.configure(state="disabled")
            self.btn_pump.configure(state="disabled")
        elif self.dbg_stack is not None:
            self.btn_home.configure(state="normal")
            self.btn_pump.configure(state="normal")

    def _busy(self):
        return self.flow is not None and self.flow.running

    def _belt_on(self):
        if self._busy():
            self._log("分拣运行中，先停止再手动开带")
            return
        port = self.port_vars["belt"].get().strip()
        if not port:
            self._log("请先选择传送带串口")
            return
        speed = max(0, min(100, self._num(self.belt_speed_var, 60, int)))
        try:
            if self.belt is None or not self.belt.is_open:
                self.belt = protocol.ConveyorBelt(port).open()
            self.belt.open_belt(speed)
            self._log("手动开带：{} 速度 {}".format(port, speed))
        except Exception as exc:
            self._log("开带失败：{}: {}".format(type(exc).__name__, exc))

    def _belt_off(self):
        try:
            if self.belt is not None and self.belt.is_open:
                self.belt.close_belt()
                self._log("手动停带")
            else:
                self._log("传送带未连接")
        except Exception as exc:
            self._log("停带失败：{}".format(exc))

    def _toggle_debug(self):
        if self.dbg_stack is not None or self.dbg_feed is not None:
            self._release_manual()
            self._log("已断开调试连接")
            return
        feed_port = self.port_vars["feed"].get().strip()
        stack_port = self.port_vars["stack"].get().strip()
        if not feed_port or not stack_port:
            self._log("请先选择拆垛臂与码垛臂串口")
            return
        self._log("连接两臂（调试）…")
        self.btn_dbg.configure(state="disabled")

        def work():
            try:
                self.dbg_feed = arms_mod.FeedArm(feed_port, speed=self._num(
                    self.var_arm_speed, 150, int), pump_wait=1.0, log=self._log).connect()
                self.dbg_stack = arms_mod.StackArm(stack_port, speed=self._num(
                    self.var_arm_speed, 150, int), pump_wait=1.0, log=self._log).connect()
                self.ui_q.put(("debug_ok", True))
                self._log("两臂已连接，回零后才能下发运动指令")
            except Exception as exc:
                self.ui_q.put(("debug_ok", False))
                self._log("连接失败：{}: {}".format(type(exc).__name__, exc))

        threading.Thread(target=work, daemon=True).start()

    def _debug_btn_state(self):
        if self.dbg_stack is None:
            self.btn_dbg.configure(state="normal", text="连接两臂（调试）")
            return
        self.btn_dbg.configure(state="normal", text="断开两臂（调试）")
        self.btn_home.configure(state="normal")
        self.btn_pump.configure(state="normal")

    def _release_manual(self):
        for arm in (self.dbg_feed, self.dbg_stack):
            try:
                if arm is not None:
                    arm.close()
            except Exception:
                pass
        self.dbg_feed = self.dbg_stack = None
        try:
            if self.belt is not None:
                if self.belt.on:
                    self.belt.close_belt()
                self.belt.close()
        except Exception:
            pass
        self.belt = None
        if hasattr(self, "btn_home"):
            self.btn_home.configure(state="disabled")
            self.btn_pump.configure(state="disabled")
            self.btn_dbg.configure(text="连接两臂（调试）")

    def _debug_home(self):
        if self.dbg_feed is None:
            self._log("先点「连接两臂（调试）」")
            return
        self.btn_home.configure(state="disabled")
        self._log("两臂回零中（每臂最多 30s）…")

        def work():
            try:
                self.dbg_feed.zero()
                self.dbg_stack.zero()
                self._log("两臂回零完成")
            except Exception as exc:
                self._log("回零失败：{}".format(exc))
            finally:
                self.ui_q.put(("home_done", True))

        threading.Thread(target=work, daemon=True).start()
        self.after(500, lambda: self.btn_home.configure(state="normal"))

    def _toggle_pump(self):
        if self.dbg_stack is None:
            self._log("先连接两臂（调试）")
            return
        on = not getattr(self, "_pump_on", False)
        try:
            self.dbg_stack.pump(on)
            self._pump_on = on
            self._log("码垛臂吸泵：" + ("开" if on else "关"))
        except Exception as exc:
            self._log("吸泵切换失败：{}".format(exc))

    def _detect_once(self):
        if self._busy():
            self._log("分拣运行中，先停止再做单帧识别")
            return
        ok, msg = vision.deps_ready()
        if not ok:
            self._log(msg)
            return
        idx = self._num(self.var_feed_cam, 2, int)
        self._log("单帧识别：相机 {}…".format(idx))

        def work():
            cam = None
            try:
                cam = vision.ArucoCamera(
                    idx, pump_x=self._num(self.var_feed_px, -20.0),
                    pump_y=self._num(self.var_feed_py, -10.0),
                    preview=False,
                    settle=10).open()
                rows = cam.grab()
                if not rows:
                    self._log("画面中未识别到 ArUco 码")
                    return
                for r in rows[:8]:
                    self._log("  码 {}  x={:.1f}  y={:.1f}  z={:.1f}".format(
                        r[0], r[1], r[2], r[3]))
                self._log("共识别到 {} 个码".format(len(rows)))
            except Exception as exc:
                self._log("识别失败：{}: {}".format(type(exc).__name__, exc))
            finally:
                if cam is not None:
                    cam.close()

        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- 关闭
    def close(self):
        self._closing = True
        try:
            self.preview_evt.set()                    # 先停取图线程，别让相机占着
            if self._preview_thread is not None and self._preview_thread.is_alive():
                self._preview_thread.join(0.8)
        except Exception:
            pass
        try:
            if self.flow is not None:
                self.flow.stop(wait=3.0)
        except Exception:
            pass
        self._release_manual()


def panel_selftest():
    """创建真实窗口验证板块构建与状态刷新（不需要任何设备）。"""
    root = tk.Tk()
    root.withdraw()
    panel = SortingPanel(root)
    panel.pack(fill="both", expand=True)
    root.update()

    assert str(panel.start_btn["state"]) == "normal", "开始按钮初始应为可用"
    assert str(panel.stop_btn["state"]) == "disabled", "停止按钮初始应禁用"
    assert "待机" in panel.state_badge["text"]

    # 统计回调 → 主线程刷新（直接调用，绕过 queue 的时序）
    panel._apply_stats({"placed": 5, "fed": 6, "errors": 0, "state": "分拣中",
                        "running": True})
    assert panel.progress["value"] == 5
    assert "已码放 5" in panel.count_label["text"]
    assert str(panel.stop_btn["state"]) == "normal"

    panel._apply_stats({"placed": 18, "fed": 18, "errors": 0, "state": "已完成",
                        "running": False})
    assert str(panel.start_btn["state"]) == "normal", "结束后开始按钮应恢复"
    assert "已完成" in panel.state_badge["text"]

    # 参数收集：默认值应能通过校验（演练模式绕过串口检查）
    panel.var_dry.set(True)
    cfg = panel._collect()
    assert cfg.dry_run and cfg.validate() is None, "演练参数校验失败"
    assert cfg.feed_pump_x == -20.0 and cfg.stack_cam == 1, "默认补偿/相机号错误"

    # 中心校准：视觉偏移 + 臂绝对坐标 → coords0，且往返能还原臂读数
    import tempfile
    tmpdir = tempfile.mkdtemp(prefix="mcb_calib_")
    panel._calib_path = lambda: os.path.join(tmpdir, "calib.json")
    panel._img_size = (1280, 720)
    panel.cam_src_var.set("拆垛相机")
    panel.calib = {2: [640.0, 360.0]}
    panel._marks = [[3, 700.0, 400.0, 0.0, 0.0, 300.0, None]]
    panel._arm_xyz = [210.0, 40.0, 60.0, 5.0]
    panel._arm_from = "feed"
    c0 = panel._calib_solve_coords0()
    assert c0 is not None, "coords0 计算失败（画面有码、有臂读数时应成功）"
    off = vision.center_offset(panel._marks, panel.calib[2], panel._img_size)
    back = calibration.target_coords("feed", c0, off["du_mm"], off["dv_mm"])
    assert back[:2] == [210.0, 40.0], "coords0 往返不一致: {}".format(back)
    cfg = panel._collect()
    assert tuple(cfg.feed_coords0) == tuple(c0), "coords0 未写入流程参数"
    assert cfg.stack_coords0 == (), "未校准的码垛臂不应有 coords0"
    # 清掉临时校准文件，别污染真机配置
    for name in os.listdir(tmpdir):
        try:
            os.remove(os.path.join(tmpdir, name))
        except OSError:
            pass
    try:
        os.rmdir(tmpdir)
    except OSError:
        pass
    panel.calib, panel.coords0 = {}, {}
    panel._arm_xyz = None

    # 日志写入
    panel._append("自检日志")
    assert "自检日志" in panel.log_text.get("1.0", "end")

    panel.close()
    root.destroy()
    return True


__all__ = ["SortingPanel", "panel_selftest"]
