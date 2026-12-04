# coding=utf-8
"""「传送带分拣」板块（新板块，整合 Desktop/P340Sorting_Completed 的整套流程）。

在主程序顶部板块条里与「关节监控」并列切换。三列布局：

    左列 —— 设备与工艺参数（3 个串口 / 2 个相机 / 吸盘补偿 / 速度 / 目标块数）
    中列 —— 启停控制 + 进度 + 实时日志（原版只 print 到控制台，这里全收进界面）
    右列 —— 手动调试（传送带正反转、两臂回零、吸泵、单帧识别）

所有阻塞操作（回零、识别、整套流程）都在后台线程执行，界面只通过 queue 收消息，
不出现「点一下按钮窗口白掉」的情况；分拣运行中禁用会抢串口的手动按钮。

与 p340_view 一样，本模块不反向 import joint_monitor，颜色字体独立定义。
"""

from __future__ import annotations

import queue
import threading
import time

import tkinter as tk
from tkinter import ttk

from p340_sorting import arms as arms_mod
from p340_sorting import flow as flow_mod
from p340_sorting import protocol, vision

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
FONT_MONO = ("Consolas", 9)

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
        self._build()
        self.after(120, self._poll)
        ok, msg = vision.deps_ready()
        self._log("依赖检查：" + msg)
        self._log("三台设备分别接 USB：拆垛臂 / 码垛臂 / 传送带，串口不可重复。")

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
        center.grid_rowconfigure(1, weight=1)
        center.grid_columnconfigure(0, weight=1)
        self._build_control(center)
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
        self.var_preview = tk.BooleanVar(value=False)
        for text, var, tip in (("开始前先回零", self.var_home, ""),
                               ("演练模式（不发指令）", self.var_dry, ""),
                               ("相机预览窗口", self.var_preview, "")):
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
        btn_row.pack(fill="x", padx=10, pady=(10, 4))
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
        self.progress.pack(fill="x", padx=10, pady=(0, 4))
        tk.Label(card, text="流程：拆垛相机识别 6 块 → 吸放到传送带 → 传送带运行 → "
                            "码垛相机识别位姿 → 抓取并按块号落入托盘槽位",
                 bg=CARD, fg=MUTED, font=FONT_TINY, wraplength=420, justify="left").pack(
            anchor="w", padx=10, pady=(0, 8))

    def _build_log(self, box):
        card = tk.Frame(box, bg=CARD, highlightthickness=1, highlightbackground=GRID)
        card.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        head = tk.Frame(card, bg=CARD)
        head.pack(fill="x", padx=10, pady=(8, 2))
        tk.Label(head, text="运行日志", bg=CARD, fg=TEXT, font=FONT_UI_B).pack(side="left")
        tk.Button(head, text="清空", command=self._clear_log, font=FONT_TINY, relief="flat",
                  bg="#EDF1F6", fg=TEXT, padx=6).pack(side="right")
        wrap = tk.Frame(card, bg=CARD)
        wrap.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        self.log_text = tk.Text(wrap, height=6, width=40, bg="#0F172A", fg="#E2E8F0",
                                insertbackground="#E2E8F0", font=FONT_MONO,
                                relief="flat", wrap="word", state="disabled")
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
        tk.Label(box, text="角度/坐标沿用官方套装示教值，换工位必须重新示教；\n"
                           "相机内参在 p340_sorting/vision.py。",
                 bg=CARD, fg=MUTED, font=FONT_TINY, justify="left").pack(
            anchor="w", padx=12, pady=(0, 10))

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
        except queue.Empty:
            pass
        if self._closing:
            return
        self.after(120, self._poll)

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
            arm_speed=self._num(self.var_arm_speed, 150, int),
            belt_speed=self._num(self.var_belt_speed, 100, int),
            belt_run_sec=self._num(self.var_belt_sec, 7.0),
            target_blocks=self._num(self.var_target, 18, int),
            stack_x_shift=10.0,
            stack_y_shift=10.0,
            home_on_start=bool(self.var_home.get()),
            dry_run=bool(self.var_dry.get()),
            preview=bool(self.var_preview.get()))

    # ---------------------------------------------------------------- 启停
    def start(self):
        if self.flow is not None and self.flow.running:
            self._log("分拣已在运行，先停止再重新开始")
            return
        self._release_manual()          # 手动连接占用的串口先放开
        cfg = self._collect()
        err = cfg.validate()
        if err:
            self._log("无法开始：" + err)
            self.on_status("分拣未开始：" + err)
            return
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
        for btn in (self.btn_belt_on, self.btn_belt_off, self.btn_detect, self.btn_dbg):
            btn.configure(state=state)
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
                    preview=bool(self.var_preview.get()),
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

    # 日志写入
    panel._append("自检日志")
    assert "自检日志" in panel.log_text.get("1.0", "end")

    panel.close()
    root.destroy()
    return True


__all__ = ["SortingPanel", "panel_selftest"]
