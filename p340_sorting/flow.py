# coding=utf-8
"""分拣流程状态机（整合自 demo.py 的 while 循环）。

原版主循环（18 块上限、7 秒传送带、三次重试）在这里变成可停止、可观测的后台线程：

    for 每个 6 块批次:
        拆垛臂抓一块 → 开传送带 7s → 关带
        码垛相机识别 → 码垛臂抓取 → 按块号放到托盘槽位

与原版的差异：
  * 每个耗时步骤前后检查停止标志，停止时先关泵再停带；
  * 相机漏识别最多重试 3 次，仍失败则用拆垛相机兜底抓取（原版 exception_handling）；
  * 传送带在异常/停止时一定被关闭（finally 里兜底），不会出现「人走了带还在转」；
  * 全程通过 log / stats 回调把状态送回界面，不再只 print 到控制台。

线程模型：本类只在工作线程里跑，不碰 tkinter；界面通过回调拿数据后自行转主线程。
"""

from __future__ import annotations

import threading
import time
import traceback
from dataclasses import dataclass, field

from p340_sorting import arms as arms_mod
from p340_sorting import calibration, protocol, vision
from p340_sorting.arms import SortingError, SortingStopped


@dataclass
class SortingConfig:
    """一次分拣作业的全部参数。界面直接改它，改完点开始。"""

    feed_port: str = ""            # 拆垛臂串口
    stack_port: str = ""           # 码垛臂串口
    belt_port: str = ""            # 传送带串口
    feed_cam: int = 2              # 拆垛相机序号（原版 demo cap_num=2）
    stack_cam: int = 1             # 码垛相机序号（原版 demo cap_num=1）
    feed_pump_x: float = -20.0     # 拆垛吸盘补偿（原版 pump_x=-20）
    feed_pump_y: float = -10.0
    stack_pump_x: float = 0.0      # 码垛吸盘补偿（原版 0/0）
    stack_pump_y: float = 0.0
    feed_coords0: tuple = ()       # 中心校准结果（拆垛）：画面中心对应的臂坐标 [x,y,z,yaw]
    stack_coords0: tuple = ()      # 中心校准结果（码垛）
    arm_speed: int = 150           # 原版 robot_speed=150
    belt_speed: int = 100          # 原版 open_conveyor(100)
    belt_run_sec: float = 7.0      # 24V 电源 7s；12V 改 5s（原版注释）
    pump_wait: float = 1.0
    target_blocks: int = 18        # 原版 while robot2.count < 18
    max_retry: int = 3
    stack_x_shift: float = 10.0    # 原版 x_shift=10 / y_shift=10
    stack_y_shift: float = 10.0
    home_on_start: bool = True     # 开始前先回零（步进臂必须）
    dry_run: bool = False          # 演练：不发串口指令，只走流程
    preview: bool = False          # 弹 cv2 预览窗口（调试）

    def validate(self):
        """返回错误文本；None 表示参数可用。"""
        if self.dry_run:
            pass
        elif not (self.feed_port and self.stack_port and self.belt_port):
            return "请先选择拆垛臂 / 码垛臂 / 传送带三个串口"
        elif len({self.feed_port, self.stack_port, self.belt_port}) < 3:
            return "三个串口不能重复，请分别选择"
        if self.target_blocks <= 0 or self.target_blocks > 18:
            return "目标块数应在 1~18 之间"
        if not 0 <= self.belt_speed <= 100:
            return "传送带速度应在 0~100 之间"
        if self.belt_run_sec <= 0:
            return "传送带运行时间应大于 0"
        if not self.dry_run:
            ok, msg = vision.deps_ready()
            if not ok:
                return msg
        return None


class SortingFlow:
    """分拣作业的后台线程。start() 后由 stats/log 回调向界面汇报。"""

    def __init__(self, cfg: SortingConfig, log=None, stats=None,
                 feed=None, stack=None, belt=None, feed_cam=None, stack_cam=None):
        self.cfg = cfg
        self.log = log or (lambda _t: None)
        self.stats = stats or (lambda _d: None)
        # 可注入替身（自检 / 演练用）；None 表示按配置真实创建
        self.feed = feed
        self.stack = stack
        self.belt = belt
        self.feed_cam = feed_cam
        self.stack_cam = stack_cam
        self.stop_evt = threading.Event()
        self.thread = None
        self.placed = 0
        self.fed = 0
        self.errors = 0
        self.state = "待机"
        self._owns_devices = False

    # ---- 生命周期
    @property
    def running(self):
        return bool(self.thread is not None and self.thread.is_alive())

    def start(self):
        if self.running:
            return False
        err = self.cfg.validate()
        if err:
            self.log("参数有误：" + err)
            return False
        self.stop_evt.clear()
        self.placed = self.fed = self.errors = 0
        self.state = "启动中"
        self._report()
        self.thread = threading.Thread(target=self._run, name="sorting-flow", daemon=True)
        self.thread.start()
        return True

    def stop(self, wait=0.0):
        self.stop_evt.set()
        if wait and self.thread is not None:
            self.thread.join(timeout=wait)
        self.state = "停止中"
        self._report()

    def should_stop(self):
        return self.stop_evt.is_set()

    # ---- 内部
    def _report(self):
        self.stats({"placed": self.placed, "fed": self.fed, "errors": self.errors,
                    "state": self.state, "running": self.running})

    def _sleep(self, sec):
        """可被停止打断的等待。"""
        end = time.time() + max(0.0, float(sec))
        while time.time() < end:
            if self.should_stop():
                raise SortingStopped()
            time.sleep(0.05)

    def _build(self):
        cfg = self.cfg
        if self.belt is None:
            self.belt = (_NullBelt() if cfg.dry_run
                         else protocol.ConveyorBelt(cfg.belt_port).open())
        if self.feed is None:
            self.feed = arms_mod.FeedArm(cfg.feed_port, speed=cfg.arm_speed,
                                        pump_wait=cfg.pump_wait, dry_run=cfg.dry_run,
                                        log=self.log, should_stop=self.should_stop,
                                        coords0=cfg.feed_coords0 or None)
            self.log("拆垛抓取基准：" + (
                "coords0 " + calibration.fmt_coords(cfg.feed_coords0)
                if cfg.feed_coords0 else "原版示教值 pick（未做中心校准）"))
        if self.stack is None:
            self.stack = arms_mod.StackArm(cfg.stack_port, speed=cfg.arm_speed,
                                           pump_wait=cfg.pump_wait, dry_run=cfg.dry_run,
                                           log=self.log, should_stop=self.should_stop,
                                           x_shift=cfg.stack_x_shift,
                                           y_shift=cfg.stack_y_shift,
                                           coords0=cfg.stack_coords0 or None)
            self.log("码垛抓取基准：" + (
                "coords0 " + calibration.fmt_coords(cfg.stack_coords0)
                if cfg.stack_coords0 else "原版示教值 grab（未做中心校准）"))
        self._owns_devices = True
        if self.feed_cam is None:
            if cfg.dry_run:
                self.feed_cam = _NullCamera("拆垛")
            else:
                self.feed_cam = vision.ArucoCamera(
                    cfg.feed_cam, pump_x=cfg.feed_pump_x, pump_y=cfg.feed_pump_y,
                    preview=cfg.preview).open()
        if self.stack_cam is None:
            if cfg.dry_run:
                self.stack_cam = _NullCamera("码垛")
            else:
                self.stack_cam = vision.ArucoCamera(
                    cfg.stack_cam, pump_x=cfg.stack_pump_x, pump_y=cfg.stack_pump_y,
                    preview=cfg.preview).open()

    def _home(self):
        if not self.cfg.home_on_start:
            self.log("跳过回零（沿用上次零点，仅在已知已回零时使用）")
            return
        self.log("两臂回零中…")
        if self.feed.robot is not None or self.cfg.dry_run:
            self.feed.zero()
        if self.stack.robot is not None or self.cfg.dry_run:
            self.stack.zero()
        self.log("回零完成")

    def _run(self):
        try:
            self._build()
            if not self.cfg.dry_run:
                connect_feed = getattr(self.feed, "connect", None)
                connect_stack = getattr(self.stack, "connect", None)
                if connect_feed:
                    connect_feed()
                if connect_stack:
                    connect_stack()
            self._home()
            self.state = "分拣中"
            self._report()
            self._loop()
            self.state = "已完成" if not self.should_stop() else "已停止"
        except SortingStopped:
            self.state = "已停止"
            self.log("已按停止键中断")
        except SortingError as exc:
            self.errors += 1
            self.state = "异常停止"
            self.log("分拣异常：{}".format(exc))
        except Exception as exc:                       # 相机/串口等未预期异常
            self.errors += 1
            self.state = "异常停止"
            self.log("未预期异常：{}: {}".format(type(exc).__name__, exc))
            self.log(traceback.format_exc(limit=2).strip())
        finally:
            self._cleanup()
            self.stop_evt.set()
            self._report()

    def _cleanup(self):
        """无论如何先关泵、停带、放相机，再关串口。"""
        try:
            if self.stack is not None:
                self.stack.pump(False)
        except Exception:
            pass
        try:
            if self.feed is not None:
                self.feed.pump(False)
        except Exception:
            pass
        try:
            if self.belt is not None:
                if getattr(self.belt, "on", False):
                    self.belt.close_belt()
                    self.log("已关闭传送带")
                self.belt.close()
        except Exception:
            pass
        for cam in (self.feed_cam, self.stack_cam):
            try:
                if cam is not None:
                    cam.close()
            except Exception:
                pass
        for arm in (self.feed, self.stack):
            try:
                if arm is not None:
                    arm.close()
            except Exception:
                pass

    def _loop(self):
        cfg = self.cfg
        while self.placed < cfg.target_blocks:
            if self.should_stop():
                raise SortingStopped()
            self.state = "识别料仓"
            self._report()
            blocks = self.feed_cam.detect_blocks()
            if not blocks:
                raise SortingError("拆垛相机未识别到木块")
            self.log("识别到 {} 块，开始上料".format(len(blocks)))
            for block in blocks[:6]:
                if self.should_stop():
                    raise SortingStopped()
                if self.placed >= cfg.target_blocks:
                    break
                # 原版调用顺序：move(data[2], data[1])，即识别结果的 y 传给 x
                self.feed.pick_to_belt(block[2], block[1])
                self.fed = self.feed.count
                self.state = "传送中"
                self._report()

                self.belt.open_belt(cfg.belt_speed)
                try:
                    self._sleep(cfg.belt_run_sec)
                finally:
                    self.belt.close_belt()

                pose = self._detect_stack()
                self.state = "码垛"
                self._report()
                self.stack.pick(pose[0], pose[1], pose[2])
                self.stack.place(pose[3])
                self.placed = self.stack.count
                self._report()
                self.log("第 {} 块已码放（块号 {}）".format(self.placed, pose[3]))
        self.log("达到目标 {} 块，作业结束".format(cfg.target_blocks))

    def _detect_stack(self):
        """码垛识别，最多重试 max_retry 次；仍失败则用拆垛相机兜底再送一块。"""
        cfg = self.cfg
        last = None
        for i in range(cfg.max_retry):
            if self.should_stop():
                raise SortingStopped()
            try:
                pose = self.stack_cam.detect_single()
                if pose:
                    return pose
            except Exception as exc:
                last = exc
                self.log("码垛识别失败（第 {} 次）：{}".format(i + 1, exc))
        # 原版兜底：从料仓直接补一块，再送一次带
        try:
            data = self.feed_cam.detect_blocks()
            if data:
                self.feed.retry_to_belt(data[0][2], data[0][1], data[0][3])
                self.fed = self.feed.count
                self.belt.open_belt(cfg.belt_speed)
                try:
                    self._sleep(cfg.belt_run_sec)
                finally:
                    self.belt.close_belt()
                pose = self.stack_cam.detect_single()
                if pose:
                    return pose
        except SortingStopped:
            raise
        except Exception as exc:
            last = exc
        raise SortingError("码垛连续 {} 次识别失败：{}".format(cfg.max_retry, last))


class _NullBelt:
    """演练用假传送带：只记录开关状态，不碰串口。"""

    def __init__(self):
        self.on = False
        self.speed = 0
        self.writes = []

    def open_belt(self, speed=100):
        self.on, self.speed = True, speed
        self.writes.append(("open", speed))

    def close_belt(self):
        self.on, self.speed = False, 0
        self.writes.append(("close", 0))

    def close(self):
        self.on = False


class _NullCamera:
    """演练用假相机：不碰硬件，直接返回固定的 6 块与固定位姿。"""

    def __init__(self, name="cam"):
        self.name = name
        self.closed = False

    def detect_blocks(self, timeout=0):
        return [[1, 10.0, 60.0, 320.0], [2, 30.0, 120.0, 320.0], [3, 50.0, 90.0, 320.0],
                [4, 10.0, 60.0, 350.0], [5, 30.0, 120.0, 350.0], [6, 50.0, 90.0, 350.0]]

    def detect_single(self, timeout=0):
        return (1.0, 2.0, 38.0, 1)

    def close(self):
        self.closed = True


# ---------------------------------------------------------------- 自检
def flow_selftest():
    """用替身跑一遍流程：计数、目标达成、停止、清理。"""
    cfg = SortingConfig(dry_run=True, target_blocks=3, belt_run_sec=0.01,
                        pump_wait=0.0, home_on_start=True)
    assert cfg.validate() is None, "演练配置不应报参数错误"

    logs = []
    seen = []
    flow = SortingFlow(cfg, log=logs.append, stats=seen.append)
    assert flow.start() is True
    flow.thread.join(timeout=10.0)
    assert not flow.running, "流程未在 10 秒内结束"
    assert flow.placed == 3 and flow.fed >= 3, "计数错误 placed={} fed={}".format(
        flow.placed, flow.fed)
    assert flow.state == "已完成", "状态应为已完成，实际 {}".format(flow.state)
    assert seen and seen[-1]["placed"] == 3
    assert any("演练" in t for t in logs), "演练模式应记录指令"

    # 停止：把目标设大，启动后立刻停，必须能退出且状态为已停止
    cfg2 = SortingConfig(dry_run=True, target_blocks=18, belt_run_sec=0.5, pump_wait=0.0)
    flow2 = SortingFlow(cfg2, log=lambda _t: None)
    flow2.start()
    time.sleep(0.15)
    flow2.stop(wait=5.0)
    assert not flow2.running, "停止后线程仍在运行"
    assert flow2.state in ("已停止", "停止中"), "状态应为已停止，实际 {}".format(flow2.state)

    # 参数校验：三个串口重复 / 目标块数越界
    bad = SortingConfig(feed_port="COM3", stack_port="COM3", belt_port="COM4")
    assert "不能重复" in (bad.validate() or ""), "未拦截重复串口"
    bad2 = SortingConfig(dry_run=True, target_blocks=99)
    assert "目标块数" in (bad2.validate() or "")

    # 码垛槽位表：18 个块号都能落位，且每槽 3 层
    arm = arms_mod.StackArm("FAKE", dry_run=True)
    slots = [arm.slot_of(i)[0] for i in range(1, 19)]
    assert sorted(set(slots)) == list(range(6)), "槽位覆盖错误"
    assert slots[:6] == [0, 0, 0, 1, 1, 1], "块号与槽位映射错误: {}".format(slots[:6])
    return True


__all__ = ["SortingConfig", "SortingFlow", "flow_selftest"]
