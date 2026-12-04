# coding=utf-8
"""传送带串口协议（整合自官方 ConveyorMain.py，行为与固件一致）。

固件帧格式（原厂 ultraArm 分拣套装，命令字见 common.py 的 Command 枚举）：

    0xFF 0xFF | 地址 | 内容长度 | 内容... | 指令 | 校验
    校验 = (指令 + 内容各项之和) & 0xFF

与原版的三处差异，都是实测踩出来的：

1. **必须发 bytes**：pyserial 3.x 的 ``Serial.write()`` 只收 bytes/bytearray，
   原版直接写 list 会抛 ``TypeError: unicode strings are not supported``，
   表现就是「程序在跑、传送带一动不动」。这里统一 ``bytes(frame)``。
2. **读写都要有异常保护**：USB 转串口被拔掉时 inWaiting/read 会抛 OSError，
   原版没有 try，异常会一路冒到界面线程。
3. 不再复刻 control_command() 里按地址/指令 pop 字节的分支（那是原版为兼容
   不同固件长度做的裁剪），这里直接把内容按低字节拼好，数值 >255 自动截断。

只依赖 pyserial，不含 tkinter / 相机依赖，可在无界面环境下自检。
"""

from __future__ import annotations

import struct
import time

# ---- 设备地址 / 指令（取自原版 common.py，勿改）
ADDR_IR = 0x21              # 红外 TOF 测距板
ADDR_MOTOR_42 = 0x30        # 42 步进电机（推料/转盘）
ADDR_MOTOR_57 = 0x31        # 57 步进电机（传送带）

CMD_GET_TOF = 0x51
CMD_SET_DIR = 0xA0
CMD_SET_SPEED = 0xA1
CMD_GET_DIR = 0xA2
CMD_GET_SPEED = 0xA3
CMD_GET_DISTANCE = 0xA4
CMD_WRITE_STEPS_BY_SWITCH = 0xA5
CMD_WRITE_ANGLE = 0xA6
CMD_WRITE_STEPS = 0xA7
CMD_WRITE_DISTANCE_ZERO = 0xA8
CMD_WRITE_DISTANCE = 0xA9

HEADER = 0xFF
DEFAULT_BAUD = 115200
INVALID = -1


def build_frame(addr, command, content=()):
    """构造一帧：双包头 + 地址 + 长度 + 内容 + 指令 + 校验（低字节）。"""
    body = [int(b) & 0xFF for b in content]
    checksum = (int(command) + sum(body)) & 0xFF
    return bytes([HEADER, HEADER, int(addr) & 0xFF, len(body)] + body
                 + [int(command) & 0xFF, checksum])


def frame_checksum(command, content=()):
    return (int(command) + sum(int(b) & 0xFF for b in content)) & 0xFF


class ConveyorBelt:
    """传送带控制器。open_belt / close_belt 为幂等开关，重复调用无害。"""

    def __init__(self, port, baudrate=DEFAULT_BAUD, timeout=0.1, debug=False):
        self.port = port
        self.baudrate = int(baudrate)
        self.timeout = timeout
        self.debug = debug
        self.ser = None
        self.on = False            # 软件侧记录传送带状态，供 UI 显示
        self.speed = 0
        self.last_error = ""

    # ---- 生命周期
    def open(self):
        import serial  # 延迟导入：无串口环境（自检）也能 import 本模块
        self.ser = serial.Serial()
        self.ser.port = self.port
        self.ser.baudrate = self.baudrate
        self.ser.timeout = self.timeout
        self.ser.rts = True
        self.ser.dtr = True
        self.ser.open()
        return self

    def close(self):
        """断开前先停带，避免串口一断传送带还在转。"""
        try:
            if self.ser is not None and self.ser.is_open:
                if self.on:
                    self._send(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (0, 0))
        except Exception:
            pass
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.on = False
        self.speed = 0

    @property
    def is_open(self):
        return bool(self.ser is not None and getattr(self.ser, "is_open", True))

    # ---- 底层收发
    def _send(self, addr, command, content=()):
        if self.ser is None:
            raise RuntimeError("传送带串口未打开")
        frame = build_frame(addr, command, content)
        if self.debug:
            print("conveyor ->", list(frame))
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        self.ser.write(frame)          # bytes：pyserial 3.x 不接受 list
        try:
            self.ser.flush()
        except Exception:
            pass
        return True

    def _read(self, wait=0.15):
        """读一帧内容，返回内容列表；无数据 / 校验失败返回 []。"""
        if self.ser is None:
            return []
        time.sleep(min(wait, 0.3))
        try:
            pending = self.ser.inWaiting()
            if pending <= 0:
                return []
            buf = self.ser.read(pending)
        except Exception as exc:
            self.last_error = "{}: {}".format(type(exc).__name__, exc)
            return []
        if len(buf) < 6 or buf[0] != HEADER or buf[1] != HEADER:
            return []
        length = buf[3]
        begin = 4
        content = list(buf[begin:begin + length])
        cmd = buf[begin + length]
        check = buf[begin + length + 1]
        if frame_checksum(cmd, content) != check:
            self.last_error = "校验和不匹配"
            return []
        return content

    # ---- 业务指令
    def open_belt(self, speed=100):
        """开传送带。speed 0~100（原厂 100 对应最快）。"""
        speed = max(0, min(100, int(speed)))
        self._send(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (1, speed))
        self.on, self.speed = True, speed
        return True

    def close_belt(self):
        self._send(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (0, 0))
        self.on, self.speed = False, 0
        return True

    def set_speed(self, motor_id, speed):
        """motor_id: 1=42 步进 / 2=57 步进；speed 0~100。"""
        addr = ADDR_MOTOR_42 if int(motor_id) == 1 else ADDR_MOTOR_57
        return self._send(addr, CMD_SET_SPEED, (int(speed) & 0xFF,))

    def set_dir(self, motor_id, direction):
        """direction: 0=顺时针 / 1=逆时针（原版 MotorDirection）。"""
        addr = ADDR_MOTOR_42 if int(motor_id) == 1 else ADDR_MOTOR_57
        return self._send(addr, CMD_SET_DIR, (int(direction) & 0xFF,))

    def tof_distance(self, wait=0.2):
        """红外测距（mm），<20mm 或读不到返回 -1（原版判定即如此）。"""
        self._send(ADDR_IR, CMD_GET_TOF)
        data = self._read(wait)
        if len(data) == 1:
            dist = data[0]
        elif len(data) == 2:
            dist = (data[0] << 8) | data[1]
        else:
            return INVALID
        return dist if dist >= 20 else INVALID

    def distance_step(self, distance, speed=50, tray_diameter=6):
        """42 步进按「格」推进：distance 1~10 格。"""
        distance = max(1, min(10, int(distance)))
        return self._send(ADDR_MOTOR_42, CMD_WRITE_DISTANCE,
                          (int(distance), int(speed), int(tray_diameter)))

    def zero_distance(self, speed=50):
        return self._send(ADDR_MOTOR_42, CMD_WRITE_DISTANCE_ZERO, (int(speed),))

    def write_angle(self, motor_id, angle, speed):
        addr = ADDR_MOTOR_42 if int(motor_id) == 1 else ADDR_MOTOR_57
        return self._send(addr, CMD_WRITE_ANGLE,
                          struct.unpack(">BB", struct.pack(">h", int(angle)))[1:] + (int(speed),))

    def write_steps(self, motor_id, steps, speed=50, direction=0):
        addr = ADDR_MOTOR_42 if int(motor_id) == 1 else ADDR_MOTOR_57
        pair = struct.pack(">h", int(steps))
        return self._send(addr, CMD_WRITE_STEPS,
                          (pair[0], pair[1], int(speed), int(direction)))


# ---------------------------------------------------------------- 自检
class _FakeSerial:
    """最小串口替身：记录写入帧，可注入一帧应答验证解析。"""

    def __init__(self, reply=b"", is_open=True):
        self.reply = bytearray(reply)
        self.is_open = is_open
        self.writes = []

    def write(self, data):
        # 真机 pyserial 3.x 只收 bytes，收到 str/list 直接抛 TypeError；
        # 这里同样断言，防止回归成「发了指令没反应」。
        assert isinstance(data, (bytes, bytearray)), \
            "串口写入必须是 bytes/bytearray，收到: {!r}".format(data)
        self.writes.append(bytes(data))
        return len(data)

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass

    def inWaiting(self):
        return len(self.reply)

    def read(self, n):
        chunk = bytes(self.reply[:n])
        del self.reply[:n]
        return chunk

    def close(self):
        self.is_open = False


def protocol_selftest():
    """帧格式 / 校验 / bytes 写入 / 应答解析。"""
    frame = build_frame(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (1, 100))
    assert frame == bytes([0xFF, 0xFF, 0x31, 2, 1, 100, 0xA5,
                           (0xA5 + 101) & 0xFF]), "开传送带帧错误: {}".format(list(frame))
    assert frame_checksum(CMD_WRITE_STEPS_BY_SWITCH, (1, 100)) == (0xA5 + 101) & 0xFF
    assert build_frame(ADDR_IR, CMD_GET_TOF)[3] == 0, "空内容长度应为 0"

    belt = ConveyorBelt("FAKE")
    belt.ser = _FakeSerial()
    belt.open_belt(60)
    belt.close_belt()
    assert belt.ser.writes[0] == build_frame(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (1, 60))
    assert belt.ser.writes[1] == build_frame(ADDR_MOTOR_57, CMD_WRITE_STEPS_BY_SWITCH, (0, 0))
    assert belt.on is False and belt.speed == 0, "关带后状态未复位"

    # 应答解析：TOF 返回 2 字节大端 0x01 0x2C = 300mm
    belt.ser = _FakeSerial(bytes([0xFF, 0xFF, ADDR_IR, 2, 0x01, 0x2C, CMD_GET_TOF,
                                  frame_checksum(CMD_GET_TOF, (1, 44))]))
    assert belt.tof_distance(wait=0.01) == 300, "TOF 解析错误"

    # 校验和错误必须丢弃，不能让噪声被当成距离
    belt.ser = _FakeSerial(bytes([0xFF, 0xFF, ADDR_IR, 2, 0x01, 0x2C, CMD_GET_TOF, 0x00]))
    assert belt.tof_distance(wait=0.01) == INVALID, "校验失败未丢弃"

    # 断线读串口不应抛异常，只返回 -1
    class _Broken(_FakeSerial):
        def inWaiting(self):
            raise OSError("device unplugged")
    belt.ser = _Broken()
    assert belt.tof_distance(wait=0.01) == INVALID
    assert "unplugged" in belt.last_error
    return True


__all__ = ["ADDR_IR", "ADDR_MOTOR_42", "ADDR_MOTOR_57", "CMD_WRITE_STEPS_BY_SWITCH",
           "ConveyorBelt", "DEFAULT_BAUD", "INVALID", "build_frame", "frame_checksum",
           "protocol_selftest"]
