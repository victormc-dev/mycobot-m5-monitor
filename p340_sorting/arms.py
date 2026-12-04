# coding=utf-8
"""ultraArm 动作封装（整合自 Vision_Unstacking_Robot / Palletizing_Robot）。

原版两个类各自把「过渡点 → 抬升 → 下降 → 吸 → 抬升 → 投放」写死在方法里，
用的是 `self.ua.sync()` 死等，且没有任何中断手段：相机丢了、串口断了或者用户
想停，机械臂都在原地卡着。这里保留全部动作序列与标定数值，只补三件事：

1. **sync 换成带 deadline 的 wait_done()**：直接发 M9 读「是否停止」，超时即返回
   False 并由上层报错，不再 `while True` 卡死后台线程。
2. **每步之间检查停止标志**：`should_stop()` 为真时立刻抛 SortingStopped，
   上层负责关泵、停带，机械臂停在当前点（不会带着吸盘乱走）。
3. **dry_run 演练模式**：只记录指令不碰串口，用于无设备时验证流程与界面。

标定数据默认沿用原版实测值（见 FEED_POINTS / STACK_POINTS）；换成界面里算出的
``coords0`` 后，抓取基准点由「视觉偏移 + 画面中心绝对坐标」推出，换工位只需重做
一次中心校准，不必逐点示教。没校准就回落到原版数值，行为与旧版一致。
"""

from __future__ import annotations

import time
from dataclasses import dataclass

HOMING_TIMEOUT = 30.0
MOVE_TIMEOUT = 25.0          # 单段运动等待上限（秒）
PUMP_ON_CMD = "M22"
PUMP_OFF_CMD = "M23"
STOP_QUERY = "M9"


class SortingError(RuntimeError):
    """分拣流程异常（相机丢失、串口无应答、动作超时）。"""


class SortingStopped(Exception):
    """用户主动停止。继承 Exception 而非 Error，调用方需单独捕获。"""


@dataclass
class FeedPoints:
    """拆垛臂（料仓 → 传送带）标定值，取自原版 Vision_Unstacking_Robot。"""

    trans_magazine: tuple = (-66.49, 13.12, -2.23, -25.3)   # 料仓过渡点
    trans_belt: tuple = (-16.23, -11.9, -1.75, -25.3)       # 传送带过渡点
    pick: tuple = (85.92, -247.08, 60.0, 0.0)               # 料仓抓取点
    place: tuple = (219.52, -24.68, 60.0, 5.0)              # 传送带放置点
    z_lift: float = 134.0                                   # 抬升高度
    layer_z: float = 31.0                                   # 每层高度差（Z_flag）


@dataclass
class StackPoints:
    """码垛臂（传送带 → 托盘）标定值，取自原版 Palletizing_Robot。"""

    trans_pass: tuple = (15.53, 3.83, -1.75, 0.0)           # 过渡点
    trans_pallet: tuple = (56.53, 4.83, -1.75, -25.3)       # 托盘区抬高过渡
    home: tuple = (-18.0, 0.0, 0.0, -38.0)                  # 待机姿态
    grab: tuple = (218.15, 107.76, 66.8, -16.85)            # 传送带抓取基准点
    pallet: tuple = (-13.13, 277.26, 0.0, 38.0)             # 托盘首个落点
    z_lift: float = 134.0
    layer_z: float = 29.0                                   # 每层下降量（原 Z_flag=29）
    yaw_flip: float = -142.0                                # 第二排的翻转姿态角


# 码垛槽位表：(id 起, id 止, 列 0~2, 排 0~1, 姿态角)
# 原版 6 个 elif 分支，等价改写为表驱动；每槽叠 3 层（layer_z 递降）。
STACK_SLOTS = (
    (1, 3, 0, 0, 38.0),
    (4, 6, 1, 0, 38.0),
    (7, 9, 2, 0, 38.0),
    (10, 12, 0, 1, -142.0),
    (13, 15, 1, 1, -142.0),
    (16, 18, 2, 1, -142.0),
)

# 默认标定实例（换工位时在界面里改不了的部分，需改这里或传入自定义 points）
FEED_POINTS = FeedPoints()
STACK_POINTS = StackPoints()


class UltraArmBase:
    """ultraArm 通用动作：连接、回零、吸泵、按角度/坐标运动并等待到位。"""

    def __init__(self, port, speed=100, pump_wait=1.0, dry_run=False,
                 log=None, should_stop=None):
        self.port = port
        self.speed = int(speed)
        self.speed_lift = 50
        self.pump_wait = float(pump_wait)
        self.dry_run = bool(dry_run)
        self.log = log or (lambda _t: None)
        self.should_stop = should_stop or (lambda: False)
        self.robot = None
        self.moves = 0
        self.last_error = ""

    # ---- 生命周期
    def connect(self):
        if self.dry_run:
            self.log("[演练] 跳过连接 {}".format(self.port))
            return self
        import bootstrap  # noqa: F401  venv 优先，回退 vendor
        try:
            from pymycobot.ultraArm import ultraArm
        except Exception as exc:
            raise SortingError("无法加载 ultraArm 驱动（{}: {}）".format(
                type(exc).__name__, exc)) from exc
        try:
            self.robot = ultraArm(self.port)
            self.robot.set_mode(0)          # G90 绝对坐标，原版同款
        except Exception as exc:
            raise SortingError("打开 {} 失败：{}".format(self.port, exc)) from exc
        self.pump(False)
        return self

    def close(self):
        try:
            if self.robot is not None:
                self.pump(False)
        except Exception:
            pass
        try:
            if self.robot is not None and getattr(self.robot, "_serial_port", None):
                self.robot._serial_port.close()
        except Exception:
            pass
        self.robot = None

    def zero(self, timeout=HOMING_TIMEOUT):
        """G28 回零。步进臂上电必须回零，否则坐标不可信。"""
        if self.dry_run:
            self.log("[演练] 回零 {}".format(self.port))
            return True
        import p340_motion
        ok = p340_motion.g28(self.robot, timeout=timeout)
        if not ok:
            raise SortingError("{} 回零超时（检查限位开关与供电）".format(self.port))
        self.log("{} 回零完成".format(self.port))
        return True

    # ---- 外设
    def pump(self, on):
        if self.dry_run:
            self.log("[演练] 吸泵 {}".format("开" if on else "关"))
            return True
        import p340_motion
        p340_motion.set_pump(self.robot, bool(on))
        return True

    # ---- 到位等待
    def wait_done(self, timeout=MOVE_TIMEOUT):
        """等待运动结束：发 M9 读 isStop，带 deadline。

        不用驱动自带的 sync()：它是 `while is_moving_end() != 1: pass`，
        而 is_moving_end() 内部的 _request() 在没数据时是无上限忙等，
        串口一断就把线程永久挂住。
        """
        if self.dry_run or self.robot is None:
            return True
        ser = getattr(self.robot, "_serial_port", None)
        if ser is None:
            try:
                self.robot.sync()
                return True
            except Exception:
                return False
        try:
            ser.reset_input_buffer()
            ser.write((STOP_QUERY + "\r").encode("ascii"))
            ser.flush()
        except Exception as exc:
            self.last_error = "{}: {}".format(type(exc).__name__, exc)
            return False
        buf = ""
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                pending = ser.inWaiting()
                if pending:
                    buf += ser.read(pending).decode("utf-8", "ignore")
                    low = buf.lower()
                    if "isstop" in low:
                        tail = low[low.find("isstop") + 6:]
                        if "1" in tail:
                            return True
                        if "0" in tail:        # 仍在运动，继续等
                            buf = ""
            except Exception as exc:
                self.last_error = "{}: {}".format(type(exc).__name__, exc)
                return False
            time.sleep(0.05)
        self.last_error = "等待到位超时（{:.0f}s）".format(timeout)
        return False

    def _check_stop(self):
        if self.should_stop():
            raise SortingStopped()

    def _run(self, what, fn):
        self._check_stop()
        fn()
        self._check_stop()
        if not self.wait_done():
            raise SortingError("{} 超时：{}".format(self.port, self.last_error or what))
        self.moves += 1

    # ---- 运动原语
    def set_angles(self, angles, speed=None):
        def go():
            if self.dry_run:
                self.log("[演练] {} 角度 {}".format(self.port, list(angles)))
                return
            self.robot.set_angles(list(angles), self.speed if speed is None else speed)
        self._run("set_angles", go)

    def set_coords(self, coords, speed=None):
        def go():
            if self.dry_run:
                self.log("[演练] {} 坐标 {}".format(self.port, [round(v, 1) for v in coords]))
                return
            self.robot.set_coords(list(coords), self.speed if speed is None else speed)
        self._run("set_coords", go)

    def set_z(self, z, speed=None):
        def go():
            if self.dry_run:
                self.log("[演练] {} Z={}".format(self.port, z))
                return
            self.robot.set_coord("Z", z, self.speed_lift if speed is None else speed)
        self._run("set_z", go)


class FeedArm(UltraArmBase):
    """拆垛臂：从料仓抓一块，经过渡点放到传送带起点。"""

    def __init__(self, port, points=None, coords0=None, **kw):
        super().__init__(port, **kw)
        self.p = points or FeedPoints()
        self.coords0 = list(coords0) if coords0 else None   # 校准后：画面中心对应的臂坐标
        self.count = 0          # 已上料块数，用于判断当前在第几层

    def _base(self):
        """抓取基准点：校准过用 coords0，否则回落到原版示教值 pick。"""
        if self.coords0:
            c = self.coords0
            return c[0], c[1], c[2], c[3]
        p = self.p
        return p.pick[0], p.pick[1], p.pick[2], p.pick[3]

    def _layer(self):
        return min(2, max(0, self.count // 6))

    def pick_to_belt(self, x, y):
        """抓取并放到传送带。x/y 为相机相对抓取基准点的偏移（mm）。

        注意：原版 demo 调用的是 `robot.move(data[i][2], data[i][1])`，
        即把识别结果的 y 传给了形参 x、x 传给了形参 y。为保持标定一致的
        坐标映射，这里沿用同名形参与原版调用顺序，改由 flow 负责传参顺序。
        """
        p = self.p
        bx, by, bz, byaw = self._base()
        layer = self._layer()
        self.set_angles(p.trans_magazine)
        self.set_coords([bx + x, by - y, p.z_lift, byaw])
        self.set_coords([bx + x, by - y, bz - p.layer_z * layer, byaw])
        self.pump(True)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.set_angles(p.trans_belt)
        self.set_coords([p.place[0], p.place[1], p.z_lift, p.place[3]])
        self.set_coords([p.place[0], p.place[1], p.place[2], p.place[3]])
        self.pump(False)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.set_angles(p.trans_belt)
        self.count += 1
        return self.count

    def retry_to_belt(self, x, y, z):
        """相机漏识别时的兜底：按测得的 z 高度判断层数再抓（原版 Special_handling）。"""
        p = self.p
        bx, by, bz, byaw = self._base()
        if 300 < z < 315:
            layer = 0
        elif 330 < z < 350:
            layer = 1
        elif 365 < z < 385:
            layer = 2
        else:
            layer = self._layer()
        self.set_angles(p.trans_magazine)
        self.set_coords([bx + x, by - y, p.z_lift, byaw])
        self.set_coords([bx + x, by - y, bz - p.layer_z * layer, byaw])
        self.pump(True)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.set_angles(p.trans_belt)
        self.set_coords([p.place[0], p.place[1], p.z_lift, p.place[3]])
        self.set_coords([p.place[0], p.place[1], p.place[2], p.place[3]])
        self.pump(False)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.set_angles(p.trans_belt)
        self.count += 1
        return self.count


class StackArm(UltraArmBase):
    """码垛臂：从传送带抓取，按块号落到托盘的 6 槽 × 3 层。"""

    def __init__(self, port, points=None, x_shift=10.0, y_shift=10.0,
                 coords0=None, **kw):
        super().__init__(port, **kw)
        self.p = points or StackPoints()
        self.coords0 = list(coords0) if coords0 else None   # 校准后：画面中心对应的臂坐标
        self.x_shift = 30.0 + float(x_shift)     # 原版 30 + x_shift
        self.y_shift = -(30.0 + float(y_shift))
        self.layers = [0] * len(STACK_SLOTS)     # 每槽已叠层数（原版 a~f_flag）
        self.count = 0

    def _base(self):
        """传送带抓取基准点：校准过用 coords0，否则回落到原版示教值 grab。"""
        if self.coords0:
            c = self.coords0
            return c[0], c[1], c[2], c[3]
        p = self.p
        return p.grab[0], p.grab[1], p.grab[2], p.grab[3]

    def pick(self, x, y, yaw):
        """到传送带上方抓取（原版 move：先抬到 134，再下降到抓取高度）。"""
        p = self.p
        bx, by, bz, byaw = self._base()
        gx, gy = bx + x, by + y
        self.set_angles(p.home)
        self.set_coords([gx, gy, p.z_lift, yaw], self.speed_lift)
        self.set_coords([gx, gy, bz, yaw], self.speed_lift)
        self.pump(True)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.set_coords([gx, gy, p.z_lift, byaw], self.speed_lift)
        return True

    def slot_of(self, block_id):
        """块号 → (槽位索引, 列, 排, 姿态角)。块号超出 1~18 视为满盘。"""
        for idx, (lo, hi, col, row, yaw) in enumerate(STACK_SLOTS):
            if lo <= int(block_id) <= hi:
                return idx, col, row, yaw
        raise SortingError("块号 {} 超出 18 个槽位".format(block_id))

    def place(self, block_id):
        """把吸住的块放到对应槽位并放开（原版 judge）。"""
        p = self.p
        idx, col, row, yaw = self.slot_of(block_id)
        tx = p.pallet[0] + self.x_shift * col
        ty = p.pallet[1] + self.y_shift * row
        tz = p.pallet[2] + p.layer_z * self.layers[idx]
        self.set_angles(p.trans_pallet)
        self.set_coords([tx, ty, p.z_lift, yaw])
        self.set_coords([tx, ty, tz, yaw], self.speed_lift)
        self.pump(False)
        time.sleep(self.pump_wait)
        self.set_z(p.z_lift, self.speed_lift)
        self.layers[idx] += 1
        self.count += 1
        self.set_angles(p.trans_pallet)
        self.set_angles(p.home)
        return self.count

    def reset(self):
        self.layers = [0] * len(STACK_SLOTS)
        self.count = 0


__all__ = ["FEED_POINTS", "STACK_POINTS", "FeedArm", "STACK_SLOTS", "StackArm",
           "SortingError", "SortingStopped", "UltraArmBase"]
