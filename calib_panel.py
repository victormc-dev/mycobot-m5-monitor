# coding=utf-8
"""「相机校准」板块：相机实时画面 + 中心坐标校准（coords0）。

分拣板块只负责跑作业，不再放摄像头；标定这一步拆到这里单独做，理由很直接：
标定时要一边看画面一边手动挪臂，画面越大越好；而分拣运行时相机被流程独占，
两块挤在一个面板里互相打架。

三列布局：

    左列 —— 设备（两臂串口 / 两台相机序号 / 刷新扫描）
    中列 —— 相机实时画面（绿十字=画面中心，黄十字=校准中心，红点=识别到的码）
            + 读数行（像素/毫米偏差）+ 四个标定按钮 + 操作日志
    右列 —— 校准结果（两臂 coords0 / 最近一次臂读数）+ 操作步骤 + 轴映射说明

校准逻辑（coords0）：

    木块任意摆放 → 画面给出相对校准中心的偏移 (Δu, Δv)
    → 手动把臂移到该木块正上方 → 读 M114 绝对坐标 (X, Y, Z, yaw)
    → coords0 = 臂坐标 − 视觉偏移 = 「画面中心那一点对应的臂绝对坐标」
    → 分拣时每块目标 = coords0 + 视觉偏移

轴映射由 `p340_sorting/calibration.AXIS_MAP` 给出，与 arms.py 的动作写法严格一致。

数据写在 `p340_sorting/calib_store.py`（~/.mycobot/sorting_calib.json），分拣板块启动
作业前重新读一次，所以这里改完回去直接生效，不用重启程序。

与 p340_view / sorting_panel 一样，本模块不反向 import joint_monitor。
"""

from __future__ import annotations

import os
import queue
import threading
import time

import tkinter as tk
from tkinter import ttk

from p340_sorting import arms as arms_mod
from p340_sorting import calib_store, calibration, vision

try:                                    # 画面依赖 Pillow；缺了只关画面，不拖垮板块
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
FONT_UI = ("Microsoft YaHei UI", 10)
FONT_UI_B = ("Microsoft YaHei UI", 10, "bold")
FONT_SMALL = ("Microsoft YaHei UI", 9)
FONT_TINY = ("Microsoft YaHei UI", 8)
FONT_MONO = ("Consolas", 8)

LOG_MAX = 200


class CalibPanel(tk.Frame):
    """相机校准板块。对外接口：close / pause_preview / resume_preview。"""

    def __init__(self, parent, on_status=None, busy_provider=None):
        super().__init__(parent, bg=BG)
        self.on_status = on_status or (lambda _t: None)
        # 分拣运行中由主程序注入：返回 True 表示相机/串口被作业独占
        self.busy_provider = busy_provider or (lambda: False)

        self.calib, self.coords0 = calib_store.load()
        self._calib_path_override = None        # 自检用临时文件
        self._arm_xyz = None                    # 最近一次「读臂坐标」的结果
        self._arm_from = ""                     # 读的是哪条臂（feed / stack）
        self._closing = False

        # 实时画面
        self.preview_evt = threading.Event()
        self._preview_thread = None
        self._preview_was_on = False
        self._photo = None
        self._frame_buf = None
        self._frame_lock = threading.Lock()
        self._last_rgb = None
        self._marks = []                        # 最近一次识别结果
        self._img_box = (0, 0, 1, 1)
        self._img_size = (1280, 720)
        self._fps = 0.0
        self.ui_q = queue.Queue()

        # 臂点动（JOG）：常驻一条串口，滑块拖动 = 坐标增量下发
        self.jog = None                 # arms.UltraArmBase 实例，None = 未连接
        self.jog_which = None           # 连的是哪条臂（feed / stack）
        self._jog_sync = False          # 程序回写滑块时置位，避免自触发运动
        self._jog_cond = threading.Condition()
        self._jog_target = None         # 待执行的最新目标（只保留最后一帧）
        self._jog_thread = None
        self._jog_stop = False
        self._jog_xyzr = None           # 最近一次读到的坐标
        self._jog_hinted = False        # 「先连接」提示只说一次
        self._jog_homing = False        # G28 期间冻结滑块，避免两路指令抢串口

        self._build()
        self._refresh_labels()          # 带出上次保存的校准中心 / coords0
        self.after(120, self._poll)
        self.after(60, self._pump_frames)
        ok, msg = vision.deps_ready()
        self._log("依赖检查：" + msg)
        self._log("步骤：木块放进视野 → 开画面 → 挪臂到木块正上方 → 读臂坐标 → 算 coords0")

    # ---------------------------------------------------------------- 布局
    def _build(self):
        head = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        head.pack(fill="x", padx=10, pady=(10, 6))
        tk.Label(head, text="相机中心校准 · 视觉偏移 + 臂绝对坐标 → coords0", bg=CARD,
                 fg=TEXT, font=FONT_UI_B).pack(side="left", padx=10, pady=(8, 2))
        tk.Label(head, text="校准值供分拣板块直接使用，改完回去即生效", bg=CARD,
                 fg=MUTED, font=FONT_SMALL).pack(side="left", padx=4, pady=(8, 2))
        self.state_badge = tk.Label(head, text="● 未连接相机", bg="#F1F5F9", fg=MUTED,
                                    font=FONT_SMALL, padx=8, pady=2)
        self.state_badge.pack(side="right", padx=10, pady=(8, 2))

        body = tk.Frame(self, bg=BG)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        body.grid_columnconfigure(0, weight=0, minsize=268)
        body.grid_columnconfigure(1, weight=1, minsize=430)
        body.grid_columnconfigure(2, weight=0, minsize=246)
        body.grid_rowconfigure(0, weight=1)
        self.body = body

        left = tk.Frame(body, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self._build_device(left)

        center = tk.Frame(body, bg=BG)
        center.grid(row=0, column=1, sticky="nsew")
        center.grid_rowconfigure(0, weight=1)
        center.grid_columnconfigure(0, weight=1)
        self._build_preview(center)
        self._build_log(center)

        right = tk.Frame(body, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        right.grid(row=0, column=2, sticky="nsew", padx=(8, 0))
        self._build_result(right)

    def _build_device(self, box):
        tk.Label(box, text="设备与相机", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            anchor="w", padx=12, pady=(10, 2))
        tk.Label(box, text="可读坐标、可点动，不改分拣参数", bg=CARD, fg=MUTED,
                 font=FONT_TINY).pack(anchor="w", padx=12, pady=(0, 6))

        row = tk.Frame(box, bg=CARD)
        row.pack(fill="x", padx=12, pady=(0, 2))
        tk.Label(row, text="臂串口", bg=CARD, fg=MUTED, font=FONT_TINY).pack(side="left")
        tk.Button(row, text="刷新", command=self._scan_ports, font=FONT_TINY, relief="flat",
                  bg="#EDF1F6", fg=TEXT, padx=6).pack(side="right", pady=2)

        self.port_vars = {}
        for key, label in (("feed", "拆垛臂"), ("stack", "码垛臂")):
            line = tk.Frame(box, bg=CARD)
            line.pack(fill="x", padx=12, pady=1)
            tk.Label(line, text=label, bg=CARD, fg=TEXT, font=FONT_SMALL, width=6,
                     anchor="w").pack(side="left")
            var = tk.StringVar()
            self.port_vars[key] = var
            cb = ttk.Combobox(line, textvariable=var, width=12, state="readonly",
                              font=FONT_SMALL, values=())
            cb.pack(side="left", padx=2)
            self.__dict__["port_box_" + key] = cb

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=6)

        tk.Label(box, text="相机序号（USB 摄像头编号）", bg=CARD, fg=MUTED,
                 font=FONT_TINY).pack(anchor="w", padx=12)
        self.var_feed_cam = tk.IntVar(value=2)
        self.var_stack_cam = tk.IntVar(value=1)
        self._spin_row(box, "拆垛相机", self.var_feed_cam)
        self._spin_row(box, "码垛相机", self.var_stack_cam)

        self._build_jog(box)

    def _build_jog(self, box):
        """臂点动：滑块直接下发绝对坐标，不用手推 / 不用回分拣板块。"""
        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=(6, 4))
        head = tk.Frame(box, bg=CARD)
        head.pack(fill="x", padx=12)
        tk.Label(head, text="臂点动（JOG）", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(side="left")
        self.jog_badge = tk.Label(head, text="● 未连接", bg="#F1F5F9", fg=MUTED,
                                  font=FONT_TINY, padx=5, pady=1)
        self.jog_badge.pack(side="right")

        line = tk.Frame(box, bg=CARD)
        line.pack(fill="x", padx=12, pady=1)
        self.jog_btn = tk.Button(line, text="连接臂", command=self._toggle_jog,
                                 font=FONT_TINY, bg="#EDF1F6", fg=TEXT, relief="flat",
                                 padx=8, pady=2)
        self.jog_btn.pack(side="left")
        self.jog_read_btn = tk.Button(line, text="回读", command=self._jog_read,
                                      font=FONT_TINY, bg="#EDF1F6", fg=TEXT, relief="flat",
                                      padx=8, pady=2, state="disabled")
        self.jog_read_btn.pack(side="left", padx=4)
        self.jog_home_btn = tk.Button(line, text="G28 回零", command=self._jog_home,
                                      font=FONT_TINY, bg="#EDF1F6", fg=TEXT, relief="flat",
                                      padx=8, pady=2, state="disabled")
        self.jog_home_btn.pack(side="left")

        srow = tk.Frame(box, bg=CARD)
        srow.pack(fill="x", padx=12, pady=(3, 2))
        tk.Label(srow, text="点动速度", bg=CARD, fg=MUTED, font=FONT_TINY).pack(side="left")
        self.var_jog_speed = tk.StringVar(value="35")
        self._jog_speed_val = 35
        self.var_jog_speed.trace_add("write", lambda *_: self._jog_capture_speed())
        tk.Spinbox(srow, from_=5, to=100, increment=5, textvariable=self.var_jog_speed,
                   width=4, font=FONT_TINY, relief="flat", bg="#F3F5F8").pack(
            side="left", padx=4)
        tk.Label(srow, text="5~100", bg=CARD, fg=MUTED, font=FONT_TINY).pack(side="left")

        self.jog_scales, self.jog_val_labels, self.jog_vars = {}, {}, {}
        for key, label, lo, hi in (("x", "X", -90.0, 260.0), ("y", "Y", -300.0, 300.0),
                                   ("z", "Z", -20.0, 170.0), ("r", "R", -180.0, 180.0)):
            row = tk.Frame(box, bg=CARD)
            row.pack(fill="x", padx=(10, 10), pady=0)
            tk.Label(row, text=label, bg=CARD, fg=MUTED, font=FONT_TINY, width=2,
                     anchor="w").pack(side="left")
            val = tk.Label(row, text="--", bg=CARD, fg=TEXT, font=FONT_MONO, width=6,
                           anchor="e")
            val.pack(side="right")
            var = tk.DoubleVar(value=lo)
            sc = ttk.Scale(row, variable=var, from_=lo, to=hi, orient="horizontal",
                           length=150,
                           command=lambda v, k=key: self._on_jog_slide(k, v))
            sc.state(["disabled"])
            sc.pack(side="left", padx=4)
            self.jog_scales[key] = sc
            self.jog_val_labels[key] = val
            self.jog_vars[key] = var

        self.jog_live_label = tk.Label(box, text="未连接（连上后拖滑块点动）", bg=CARD,
                                       fg=MUTED, font=FONT_TINY, anchor="w",
                                       justify="left", wraplength=238)
        self.jog_live_label.pack(fill="x", padx=12, pady=(3, 0))

    def _spin_row(self, box, label, var):
        line = tk.Frame(box, bg=CARD)
        line.pack(fill="x", padx=12, pady=1)
        tk.Label(line, text=label, bg=CARD, fg=TEXT, font=FONT_SMALL, width=6,
                 anchor="w").pack(side="left")
        tk.Spinbox(line, from_=0, to=5, textvariable=var, width=5, font=FONT_SMALL,
                   relief="flat", bg="#F3F5F8").pack(side="left", padx=2)

    def _build_preview(self, box):
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=0, column=0, sticky="nsew")
        card.grid_rowconfigure(1, weight=1)
        card.grid_columnconfigure(0, weight=1)
        self.preview_card = card

        head = tk.Frame(card, bg=CARD)
        head.grid(row=0, column=0, sticky="ew", padx=10, pady=(7, 3))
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
        self.preview_info = tk.Label(head, text="未开启", bg=CARD, fg=MUTED, font=FONT_TINY)
        self.preview_info.pack(side="right")

        self.canvas = tk.Canvas(card, bg="#0B1220", height=260, highlightthickness=0,
                                cursor="crosshair")
        self.canvas.grid(row=1, column=0, sticky="nsew", padx=10)
        self.canvas.bind("<Button-1>", self._on_canvas_click)
        self.canvas.bind("<Configure>", lambda _e: self._redraw_frame())
        self._canvas_hint()

        foot = tk.Frame(card, bg=CARD)
        foot.grid(row=2, column=0, sticky="ew", padx=10, pady=(4, 6))
        self.calib_label = tk.Label(foot, text="校准中心：画面中心（未设）", bg=CARD, fg=MUTED,
                                    font=FONT_TINY, anchor="w")
        self.calib_label.pack(fill="x")
        self.coords0_label = tk.Label(foot, text="coords0：未校准 — 读臂坐标 → 算 coords0",
                                      bg=CARD, fg=MUTED, font=FONT_TINY, anchor="w")
        self.coords0_label.pack(fill="x")
        btns = tk.Frame(foot, bg=CARD)
        btns.pack(fill="x", pady=(3, 0))
        self.btn_read = tk.Button(btns, text="读臂坐标", command=self._read_arm_coords,
                                  font=FONT_TINY, bg="#EDF1F6", fg=TEXT, relief="flat",
                                  padx=6, pady=2)
        self.btn_read.pack(side="left", padx=(0, 3))
        self.btn_solve = tk.Button(btns, text="算 coords0", command=self._solve_coords0,
                                   font=FONT_UI_B, bg="#2563EB", fg="white", relief="flat",
                                   padx=8, pady=2)
        self.btn_solve.pack(side="left", padx=(0, 3))
        for text, cmd in (("设为中心", self._calib_frame_center),
                          ("清除", self._calib_clear)):
            tk.Button(btns, text=text, command=cmd, font=FONT_TINY, bg="#EDF1F6", fg=TEXT,
                      relief="flat", padx=6, pady=2).pack(side="left", padx=(0, 3))

    def _canvas_hint(self):
        self.canvas.delete("hint")
        cw, ch = max(self.canvas.winfo_width(), 360), max(self.canvas.winfo_height(), 180)
        self.canvas.create_text(cw // 2, ch // 2 - 10,
                                text="点「开画面」显示相机实时图像",
                                fill="#475569", font=FONT_SMALL, tags="hint")
        self.canvas.create_text(cw // 2, ch // 2 + 12,
                                text="点画面任意处 = 把该点设为校准中心",
                                fill="#334155", font=FONT_TINY, tags="hint")

    def _build_log(self, box):
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        head = tk.Frame(card, bg=CARD)
        head.pack(fill="x", padx=10, pady=(6, 2))
        tk.Label(head, text="操作日志", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(side="left")
        tk.Button(head, text="清空", command=self._clear_log, font=FONT_TINY, relief="flat",
                  bg="#EDF1F6", fg=TEXT, padx=6).pack(side="right")
        wrap = tk.Frame(card, bg=CARD)
        wrap.pack(fill="x", padx=10, pady=(0, 6))
        self.log_text = tk.Text(wrap, height=5, width=40, bg="#0F172A", fg="#E2E8F0",
                                insertbackground="#E2E8F0", font=FONT_MONO,
                                relief="flat", wrap="word", state="disabled",
                                padx=3, pady=0, borderwidth=0, highlightthickness=0)
        vsb = ttk.Scrollbar(wrap, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=vsb.set)
        vsb.pack(side="right", fill="y")
        self.log_text.pack(side="left", fill="both", expand=True)

    def _build_result(self, box):
        tk.Label(box, text="校准结果", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(
            anchor="w", padx=12, pady=(10, 2))
        self.feed_c0_label = tk.Label(box, text="", bg=CARD, fg=MUTED, font=FONT_TINY,
                                      anchor="w", justify="left", wraplength=216)
        self.feed_c0_label.pack(fill="x", padx=12, pady=1)
        self.stack_c0_label = tk.Label(box, text="", bg=CARD, fg=MUTED, font=FONT_TINY,
                                       anchor="w", justify="left", wraplength=216)
        self.stack_c0_label.pack(fill="x", padx=12, pady=1)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=6)

        tk.Label(box, text="最近臂读数", bg=CARD, fg=TEXT, font=FONT_SMALL).pack(
            anchor="w", padx=12)
        self.arm_label = tk.Label(box, text="未读取", bg=CARD, fg=MUTED, font=FONT_TINY,
                                  anchor="w", justify="left", wraplength=216)
        self.arm_label.pack(fill="x", padx=12)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=6)

        tk.Label(box, text="操作步骤", bg=CARD, fg=TEXT, font=FONT_SMALL).pack(
            anchor="w", padx=12)
        for i, text in enumerate((
                "贴码木块摆进视野，开画面看绿十字与码心",
                "用左列滑块点动，让吸盘压住码面中心",
                "读臂坐标 → 算 coords0（自动写盘）",
                "回分拣板块开始作业"), 1):
            tk.Label(box, text="{}. {}".format(i, text), bg=CARD, fg=MUTED, font=FONT_TINY,
                     justify="left", wraplength=222, anchor="w").pack(anchor="w", padx=12)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=5)
        tk.Label(box, text="标定前提", bg=CARD, fg=TEXT, font=FONT_SMALL).pack(
            anchor="w", padx=12)
        for text in ("· 两臂先 G28；第 4 轴停在抓取姿态（yaw 一起记）",
                     "· 吸盘贴住码面时读数最准",
                     "· 换相机 / 改分辨率 / 动支架 → 重标内参"):
            tk.Label(box, text=text, bg=CARD, fg=MUTED, font=FONT_TINY, justify="left",
                     wraplength=222, anchor="w").pack(anchor="w", padx=12)

        tk.Frame(box, bg=GRID, height=1).pack(fill="x", padx=12, pady=5)
        tk.Label(box, text="轴映射（与动作代码一致）", bg=CARD, fg=TEXT,
                 font=FONT_SMALL).pack(anchor="w", padx=12)
        tk.Label(box, text="拆垛  X=X0+Δv，Y=Y0−Δu\n码垛  X=X0+Δu，Y=Y0+Δv",
                 bg=CARD, fg=MUTED, font=FONT_TINY, justify="left").pack(
            anchor="w", padx=12, pady=(0, 8))

    # ---------------------------------------------------------------- 存储
    def _calib_path(self):
        return self._calib_path_override or calib_store.path()

    def _save_calib(self):
        err = calib_store.save(self.calib, self.coords0, self._calib_path())
        if err:
            self._log("校准值保存失败：" + err)
        self._refresh_result()

    def _cam_index(self):
        src = self.cam_src_var.get()
        var = self.var_stack_cam if src == "码垛相机" else self.var_feed_cam
        return self._num(var, 0, int)

    def _which_arm(self):
        """看哪台相机就用哪条臂做校准（拆垛相机 ↔ 拆垛臂）。"""
        return "stack" if self.cam_src_var.get() == "码垛相机" else "feed"

    def _arm_name(self):
        return "码垛" if self._which_arm() == "stack" else "拆垛"

    def _arm_port(self):
        return self.port_vars[self._which_arm()].get().strip()

    def _num(self, var, default, cast=float):
        try:
            return cast(str(var.get()).strip())
        except (TypeError, ValueError):
            return default

    def _scan_ports(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
        except Exception as exc:
            self._log("扫描串口失败：{}".format(exc))
            return
        for key in ("feed", "stack"):
            self.__dict__["port_box_" + key]["values"] = ports
        for key, port in zip(("feed", "stack"), ports[:2]):
            if not self.port_vars[key].get():
                self.port_vars[key].set(port)
        self._log("扫描到 {} 个串口：{}".format(len(ports), ", ".join(ports) or "无"))
        self.on_status("串口已刷新，共 {} 个".format(len(ports)))

    # ---------------------------------------------------------------- 画面
    def _on_preview_src(self, _evt=None):
        if self.jog is not None and self.jog_which != self._which_arm():
            self._log("换了臂，已断开原臂点动连接")
            self._disconnect_jog()
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._stop_preview()
            self.after(300, self._start_preview)      # 换相机 = 重开一次
        self._refresh_labels()
        self._redraw_frame(force=True)

    def toggle_preview(self):
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self._stop_preview()
        else:
            self._start_preview()

    def _start_preview(self):
        if self.busy_provider():
            self._log("分拣作业运行中，相机被流程独占；先停止作业再看画面")
            self.on_status("画面未开启：分拣运行中")
            return
        ok, msg = vision.deps_ready()
        if not ok:
            self._log(msg)
            self.on_status("画面未开启：缺 opencv")
            return
        if not PIL_OK:
            self._log("未安装 Pillow，无法在界面内显示画面：pip install pillow")
            return
        idx = self._cam_index()
        # 上一轮线程可能还在 release 相机，等它退出再开，避免两个线程抢同一设备
        if self._preview_thread is not None and self._preview_thread.is_alive():
            self.preview_evt.set()
            self._preview_thread.join(0.8)
        self.preview_evt = threading.Event()
        self._preview_thread = threading.Thread(
            target=self._preview_loop, args=(idx, self.preview_evt), daemon=True)
        self._preview_thread.start()
        self.preview_btn.configure(text="关画面", bg="#FEE2E2", fg="#991B1B")
        self.preview_info.configure(text="相机 {} 启动中…".format(idx))
        self.state_badge.configure(text="● 相机 {}".format(idx), bg="#EFF6FF", fg="#1D4ED8")
        self._log("打开相机 {} 实时画面".format(idx))
        self.on_status("相机画面：相机 {}".format(idx))

    def pause_preview(self):
        """切到别的板块时暂停取图（省 CPU、放相机），切回来自动恢复。

        同时断开臂点动：分拣板块要用同一条串口，不能一直攥在手里。
        """
        alive = self._preview_thread is not None and self._preview_thread.is_alive()
        self._preview_was_on = alive
        if alive:
            self._stop_preview()
        if self.jog is not None:
            self._disconnect_jog()

    def resume_preview(self):
        if self._preview_was_on:
            self._preview_was_on = False
            if not self.busy_provider():          # 作业在跑就别抢相机
                self._start_preview()

    def _stop_preview(self):
        self.preview_evt.set()
        self.preview_btn.configure(text="开画面", bg="#EDF1F6", fg=TEXT)
        self.preview_info.configure(text="已关闭")
        self.state_badge.configure(text="● 未连接相机", bg="#F1F5F9", fg=MUTED)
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
        buf = self._last_rgb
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
        self._draw_frame()

    # ---------------------------------------------------------------- 校准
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
        self._refresh_labels()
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
        self._refresh_labels()
        self._redraw_frame(force=True)

    # ---------------------------------------------------------------- 臂点动
    def _jog_capture_speed(self):
        """把速度从 Tk 变量抄成普通数值：工作线程不能碰 Tk 控件。"""
        try:
            self._jog_speed_val = max(5, min(100, int(float(str(self.var_jog_speed.get())))))
        except (TypeError, ValueError):
            pass

    def _jog_speed(self):
        return max(5, min(100, int(self._jog_speed_val)))

    def _jog_set_enabled(self, on):
        """只管滑块与「回读 / G28」的可用性；「连接臂」按钮文字由连接状态决定。"""
        for sc in self.jog_scales.values():
            sc.state(["!disabled"] if on else ["disabled"])
        self.jog_read_btn.configure(state="normal" if on else "disabled")
        self.jog_home_btn.configure(state="normal" if on else "disabled")

    def _toggle_jog(self):
        if self.jog is not None:
            self._disconnect_jog()
        else:
            self._connect_jog()

    def _connect_jog(self):
        """常驻打开一条臂串口，供滑块点动；读不到 M114 就拒绝连接（怕盲动撞机）。"""
        if self.busy_provider():
            self._log("分拣作业运行中，先停止作业再连臂点动")
            return
        name = self._arm_name()
        port = self._arm_port()
        if not port:
            self._log("先在左列选{}臂串口，再连接".format(name))
            return
        arm = arms_mod.UltraArmBase(port, speed=self._jog_speed(), log=self._log)
        self._log("连接{}臂 {}（点动速度 {}）…".format(name, port, self._jog_speed()))
        try:
            arm.connect()
        except Exception as exc:
            self._log("连接失败：{}: {}".format(type(exc).__name__, exc))
            return
        coords = self._read_live_coords(arm)
        if not coords:
            arm.close()
            self._log("读不到 M114：先 G28 回零、确认串口与波特率 115200，再连点动")
            return
        self.jog, self.jog_which = arm, self._which_arm()
        self._jog_hinted = False
        self._jog_stop = False
        with self._jog_cond:
            self._jog_target = None
        self._jog_thread = threading.Thread(target=self._jog_loop, daemon=True)
        self._jog_thread.start()
        self._sync_jog_sliders(coords)
        self._jog_set_enabled(True)
        self.jog_btn.configure(text="断开臂")
        self.jog_badge.configure(text="● {}臂已连接".format(name), bg=OK_BG, fg=OK_FG)
        self._log("{}臂可点动：拖滑块发绝对坐标，R 为第 4 轴姿态角".format(name))
        self.on_status("{}臂点动已连接".format(name))

    def _disconnect_jog(self):
        arm, self.jog = self.jog, None
        self.jog_which = None
        with self._jog_cond:
            self._jog_stop = True
            self._jog_target = None
            self._jog_cond.notify_all()
        if self._jog_thread is not None:
            try:
                self._jog_thread.join(1.0)
            except Exception:
                pass
        self._jog_thread = None
        if arm is not None:
            try:
                arm.close()
            except Exception:
                pass
        self._jog_set_enabled(False)
        self.jog_btn.configure(text="连接臂")
        self.jog_badge.configure(text="● 未连接", bg="#F1F5F9", fg=MUTED)
        self.jog_live_label.configure(text="未连接（连上后拖滑块点动）")
        self._log("臂点动已断开，串口释放")

    def _read_live_coords(self, arm, quiet=False):
        """读 M114 并把结果丢回主线程刷新（Tk 控件只能主线程改）。"""
        try:
            import p340_motion
            coords = p340_motion.read_coords(arm.robot, timeout=1.2)
        except Exception as exc:
            if not quiet:
                self._log("读坐标失败：{}: {}".format(type(exc).__name__, exc))
            return None
        if not coords or len(coords) < 3:
            if not quiet:
                self._log("读坐标无应答（是否已 G28 回零？）")
            return None
        vals = [round(float(v), 2) for v in coords[:4]]
        while len(vals) < 4:
            vals.append(0.0)
        self._jog_xyzr = vals
        self.ui_q.put(("jog_coords", vals))
        return vals

    def _apply_jog_coords(self, vals):
        self.jog_live_label.configure(
            text="当前 X={:.1f}  Y={:.1f}  Z={:.1f}  R={:.1f}".format(*vals))
        # 用户还在拖 / 队列里还有目标时不回写滑块，免得跟手抢位置
        with self._jog_cond:
            pending = self._jog_target is not None
        if self.jog is not None and not pending:
            self._sync_jog_sliders(vals)

    def _sync_jog_sliders(self, vals):
        self._jog_sync = True
        try:
            for key, v in zip(("x", "y", "z", "r"), vals):
                self.jog_vars[key].set(round(float(v) * 2) / 2)
                self.jog_val_labels[key].configure(text="{:.1f}".format(float(v)))
        finally:
            self._jog_sync = False

    def _on_jog_slide(self, key, raw):
        if self._jog_sync:
            return
        try:
            value = float(raw)
        except (TypeError, ValueError):
            return
        self.jog_val_labels[key].configure(text="{:.1f}".format(value))
        if self.jog is None:
            if not self._jog_hinted:
                self._jog_hinted = True
                self._log("先点「连接臂」，滑块才会真的动")
            return
        if self.busy_provider():
            return
        if self._jog_homing:
            return                              # 回零中不接受点动
        target = [round(self.jog_vars[k].get() * 2) / 2 for k in ("x", "y", "z", "r")]
        with self._jog_cond:
            self._jog_target = target        # 只保留最后一帧，拖动不堆积指令
            self._jog_cond.notify()

    def _jog_loop(self):
        """工作线程：取最新目标 → set_coords（自带到位等待）→ 空闲时回读一次。"""
        while True:
            with self._jog_cond:
                while not self._jog_stop and self._jog_target is None:
                    self._jog_cond.wait(0.5)
                if self._jog_stop:
                    return
                target = self._jog_target
                self._jog_target = None
            arm = self.jog
            if arm is None:
                return
            try:
                arm.set_coords(target, speed=self._jog_speed())
            except Exception as exc:
                self._log("点动失败：{}: {}".format(type(exc).__name__, exc))
                continue
            with self._jog_cond:
                idle = self._jog_target is None
            if idle:                          # 到位后校准一次真实坐标（可能被限位截断）
                self._read_live_coords(arm, quiet=True)

    def _jog_read(self):
        if self.jog is None:
            self._log("先连接臂")
            return
        arm = self.jog
        threading.Thread(target=lambda: self._read_live_coords(arm), daemon=True).start()

    def _jog_home(self):
        if self.jog is None:
            self._log("先连接臂")
            return
        if self.busy_provider():
            self._log("分拣作业运行中，不能回零")
            return
        arm = self.jog
        self._jog_homing = True
        self._jog_set_enabled(False)
        with self._jog_cond:
            self._jog_target = None

        def work():
            self._log("G28 回零中，等限位开关到位…")
            try:
                arm.zero()
            except Exception as exc:
                self._log("回零失败：{}: {}".format(type(exc).__name__, exc))
                self.ui_q.put(("jog_homed", None))
                return
            self._read_live_coords(arm)
            self.ui_q.put(("jog_homed", None))

        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- 读臂坐标
    def _read_arm_coords(self):
        """读对应臂的 M114 绝对坐标。

        点动已连着同一臂就直接复用那条串口；没连则临时开一次、读完立刻关，
        避免和分拣作业抢设备。读之前必须已 G28 回零，否则读到的是上次残值。
        """
        if self.busy_provider():
            self._log("分拣运行中串口被流程占用，先停止再读坐标")
            return None
        which = self._which_arm()
        name = self._arm_name()
        if self.jog is not None and self.jog_which == which:
            coords = self._read_live_coords(self.jog)
            return self._store_arm_coords(coords, which, name)
        arm = None
        try:
            port = self._arm_port()
            if not port:
                self._log("请先在左列选择{}臂串口".format(name))
                return None
            import bootstrap  # noqa: F401  venv 优先，回退 vendor
            from pymycobot.ultraArm import ultraArm
            arm = ultraArm(port)
            import p340_motion
            coords = p340_motion.read_coords(arm, timeout=1.2)
        except Exception as exc:
            self._log("读{}臂坐标失败：{}: {}".format(name, type(exc).__name__, exc))
            return None
        finally:
            if arm is not None:
                try:
                    arm._serial_port.close()
                except Exception:
                    pass
        return self._store_arm_coords(coords, which, name)

    def _store_arm_coords(self, coords, which, name):
        if not coords or len(coords) < 3:
            self._log("{}臂读坐标无应答：确认已 G28 回零、串口正确、波特率 115200".format(name))
            return None
        self._arm_xyz = [round(float(v), 2) for v in coords[:4]]
        self._arm_from = which
        self._log("{}臂 M114 读数 = {}".format(name, calibration.fmt_coords(self._arm_xyz)))
        self._log("  前提：吸盘已贴住码面、第 4 轴已到抓取姿态")
        self._refresh_labels()
        self.on_status("{}臂坐标 {}".format(name, calibration.fmt_coords(self._arm_xyz)))
        return self._arm_xyz

    def _solve_coords0(self):
        """视觉相对偏移 + 臂绝对坐标 → coords0（画面中心对应的臂坐标）。

        木块在画面里偏 (Δu, Δv)，臂已移到该木块正上方读到 (X, Y, Z)，
        则画面中心那一点 = (X − 世界Δx, Y − 世界Δy)。世界偏移的轴与符号由
        calibration.AXIS_MAP 给出，必须与 arms.py 里 `bx + x, by - y` /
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
        self._log("中心校准（{}臂）码 #{}：".format(name, off["id"]))
        self._log("  视觉偏差 Δu={:+.1f}px Δv={:+.1f}px ≈ ({:+.2f}, {:+.2f})mm（z={:.0f}mm）"
                  .format(off["du_px"], off["dv_px"], off["du_mm"], off["dv_mm"], off["z"]))
        self._log("  映射：{}".format(calibration.AXIS_HINT.get(which, "")))
        self._log("  coords0 = {}（已保存，分拣板块直接使用）"
                  .format(calibration.fmt_coords(c0)))
        self._log("  校验：该块目标 = {}".format(
            calibration.fmt_coords(
                calibration.target_coords(which, c0, off["du_mm"], off["dv_mm"]))))
        self._refresh_labels()
        self.on_status("coords0 已写入：" + calibration.fmt_coords(c0))
        return c0

    def _refresh_labels(self):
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
        self._refresh_result()

    def _refresh_result(self):
        for key, label, name in (("feed", self.feed_c0_label, "拆垛"),
                                 ("stack", self.stack_c0_label, "码垛")):
            c0 = self.coords0.get(key)
            if c0:
                label.configure(text="{}臂 coords0\n{}".format(
                    name, calibration.fmt_coords(c0)), fg=TEXT)
            else:
                label.configure(text="{}臂 coords0：未校准（回落原版示教值）".format(name),
                                fg=MUTED)
        if self._arm_xyz is not None:
            self.arm_label.configure(
                text="{}臂  {}\n{}".format(
                    "码垛" if self._arm_from == "stack" else "拆垛",
                    calibration.fmt_coords(self._arm_xyz),
                    time.strftime("%H:%M:%S")), fg=TEXT)
        else:
            self.arm_label.configure(text="未读取", fg=MUTED)

    # ---------------------------------------------------------------- 日志
    def _log(self, text):
        self.ui_q.put(("log", str(text)))

    def _poll(self):
        try:
            while True:
                kind, payload = self.ui_q.get_nowait()
                if kind == "log":
                    self._append(payload)
                elif kind == "marks":
                    self._refresh_labels()
                elif kind == "jog_coords":
                    self._apply_jog_coords(payload)
                elif kind == "jog_homed":
                    self._jog_homing = False
                    self._jog_set_enabled(self.jog is not None)
                elif kind == "preview_err":
                    self._log("画面错误：" + str(payload))
                    self._stop_preview()
                elif kind == "preview_stop":
                    if str(self.preview_btn["text"]) == "关画面":
                        self.preview_btn.configure(text="开画面", bg="#EDF1F6", fg=TEXT)
                    self.preview_info.configure(text="已停止")
        except queue.Empty:
            pass
        try:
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

    # ---------------------------------------------------------------- 关闭
    def close(self):
        self._closing = True
        if self.jog is not None:
            self._disconnect_jog()
        try:
            self.preview_evt.set()
            if self._preview_thread is not None and self._preview_thread.is_alive():
                self._preview_thread.join(0.8)
        except Exception:
            pass


def panel_selftest():
    """创建真实窗口验证板块构建与校准链路（无需设备、无需相机）。"""
    import tempfile

    root = tk.Tk()
    root.withdraw()
    panel = CalibPanel(root)
    panel.pack(fill="both", expand=True)
    root.update()

    assert str(panel.preview_btn["text"]) == "开画面", "画面按钮初始应为「开画面」"
    assert "未连接" in panel.state_badge["text"]
    assert panel.calib == {} or isinstance(panel.calib, dict)

    # 校准链路：视觉偏移 + 臂读数 → coords0，往返能还原臂读数
    tmpdir = tempfile.mkdtemp(prefix="mcb_calib_panel_")
    panel._calib_path_override = os.path.join(tmpdir, "calib.json")
    panel._img_size = (1280, 720)
    panel.cam_src_var.set("拆垛相机")
    panel.calib = {2: [640.0, 360.0]}
    panel._marks = [[3, 700.0, 400.0, 0.0, 0.0, 300.0, None]]
    panel._arm_xyz = [210.0, 40.0, 60.0, 5.0]
    panel._arm_from = "feed"
    c0 = panel._solve_coords0()
    assert c0 is not None, "coords0 计算失败（画面有码、有臂读数时应成功）"
    off = vision.center_offset(panel._marks, panel.calib[2], panel._img_size)
    back = calibration.target_coords("feed", c0, off["du_mm"], off["dv_mm"])
    assert back[:2] == [210.0, 40.0], "coords0 往返不一致: {}".format(back)

    # 落盘 → 另一个面板（分拣板块）能读到
    saved_c, saved_c0 = calib_store.load(panel._calib_path())
    assert saved_c == {2: [640.0, 360.0]}, "校准中心未落盘: {}".format(saved_c)
    assert saved_c0.get("feed") == c0, "coords0 未落盘: {}".format(saved_c0)

    # 读臂失败降级：串口空 → 返回 None、不抛异常
    panel.port_vars["feed"].set("")
    assert panel._read_arm_coords() is None, "空串口应返回 None"

    # 臂点动：未连接时滑块禁用，拖动不运动也不抛异常
    assert panel.jog is None, "初始不应连着臂"
    assert panel.jog_scales["x"].instate(["disabled"]), "未连接时点动滑块应禁用"
    assert str(panel.jog_home_btn["state"]) == "disabled", "未连接时 G28 应禁用"
    panel._on_jog_slide("x", "12.5")
    assert panel.jog_scales["x"].instate(["disabled"])
    panel._sync_jog_sliders([100.0, -50.0, 60.0, 5.0])
    assert abs(panel.jog_vars["x"].get() - 100.0) < 0.01, "滑块回写失败"

    # 点动链路：假臂验证「拖滑块 → set_coords」，不下发串口也能跑
    class _FakeJog:
        def __init__(self):
            self.sent = []
            self.robot = object()

        def set_coords(self, coords, speed=None):
            self.sent.append(([round(float(v), 1) for v in coords], speed))

        def close(self):
            pass

    fake = _FakeJog()
    panel.jog, panel.jog_which = fake, "feed"
    panel._jog_stop = False
    panel._jog_thread = threading.Thread(target=panel._jog_loop, daemon=True)
    panel._jog_thread.start()
    for key, val in (("x", "120"), ("y", "-40"), ("z", "55"), ("r", "0")):
        panel.jog_vars[key].set(float(val))
    panel._on_jog_slide("x", "120")
    deadline = time.time() + 2.0
    while time.time() < deadline and not fake.sent:
        time.sleep(0.02)
    assert fake.sent, "拖滑块没有下发坐标"
    assert fake.sent[-1][0] == [120.0, -40.0, 55.0, 0.0], \
        "点动目标不对: {}".format(fake.sent[-1])
    panel._disconnect_jog()

    panel._append("自检日志")
    assert "自检日志" in panel.log_text.get("1.0", "end")

    panel.close()
    time.sleep(0.2)          # 让 _poll / _pump_frames 走完最后一次并自行退出
    root.update()
    root.destroy()
    for name in os.listdir(tmpdir):
        try:
            os.remove(os.path.join(tmpdir, name))
        except OSError:
            pass
    try:
        os.rmdir(tmpdir)
    except OSError:
        pass
    return True


__all__ = ["CalibPanel", "panel_selftest"]
