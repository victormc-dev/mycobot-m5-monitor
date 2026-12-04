# coding=utf-8
"""动作记忆模块（myCobot 280 M5 记忆功能）。

把机械臂「之前进行过的特定步骤」保存为命名的记忆项，通过选择栏选出后
可循环执行。步骤复用 joint_monitor.py 的操作记录结构（kind / joint_id /
before / after），记忆项本身是这些步骤的有序序列。

数据来源（二者皆可，见 joint_monitor.py 界面）：
  1. 从「操作记录」列表勾选若干步骤 → 保存为命名记忆项；
  2. 「开始录制」后手动拖动角度条 / 夹爪 → 「停止录制」自动存为记忆项。

记忆项持久化到本地 JSON（项目目录下的 memory_data.json），重启不丢失。

本模块不依赖 tkinter，可独立单元测试。
"""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path

# 记忆项持久化文件（放在程序所在目录，随项目走）
MEMORY_FILE = Path(__file__).resolve().parent / "memory_data.json"

# 单个记忆项内步骤数上限，防止文件无限膨胀
MAX_STEPS_PER_MEMORY = 500


class MemoryStep:
    """记忆中的一步操作。字段与 joint_monitor 的 op_history 记录一致。

    kind='angle'：joint_id 为关节号 1~6，before/after 为角度（度）；
    kind='gripper'：before/after 为夹爪目标值，method 区分发送方式：
        method='value'（默认）→ set_gripper_value(0~100) 精细开度；
        method='state'          → set_gripper_state(0 张 / 1 合 / 254 释放)。
    自适应夹爪的「张开/闭合」必须走 state 接口，普通夹爪走 value 接口。
    """

    __slots__ = ("kind", "joint_id", "before", "after", "method")

    def __init__(self, kind, before, after, joint_id=None, method=None):
        self.kind = kind
        self.joint_id = joint_id
        self.before = float(before)
        self.after = float(after)
        self.method = method if method else ("value" if kind == "gripper" else None)

    @classmethod
    def from_op(cls, rec):
        """从 joint_monitor 的操作记录 dict 构造一步。"""
        return cls(rec["kind"], rec["before"], rec["after"],
                   rec.get("joint_id"), rec.get("method"))

    def to_dict(self):
        return {
            "kind": self.kind,
            "joint_id": self.joint_id,
            "before": self.before,
            "after": self.after,
            "method": self.method,
        }

    @classmethod
    def from_dict(cls, d):
        return cls(d["kind"], d["before"], d["after"], d.get("joint_id"), d.get("method"))


class Memory:
    """一个命名记忆项：名称 + 有序步骤序列。"""

    __slots__ = ("name", "steps")

    def __init__(self, name, steps=None):
        self.name = name
        self.steps = list(steps) if steps else []

    def to_dict(self):
        return {"name": self.name, "steps": [s.to_dict() for s in self.steps]}

    @classmethod
    def from_dict(cls, d):
        return cls(d["name"], [MemoryStep.from_dict(s) for s in d.get("steps", [])])


class MemoryStore:
    """记忆项的集合与本地 JSON 持久化。线程安全（供 UI 线程与执行线程共用）。"""

    def __init__(self, path=MEMORY_FILE):
        self.path = Path(path)
        self._lock = threading.Lock()
        self.memories = {}          # name -> Memory
        self._load()

    def _load(self):
        if not self.path.exists():
            self.memories = {}
            return
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            items = data.get("memories", []) if isinstance(data, dict) else []
            self.memories = {}
            for d in items:
                try:
                    m = Memory.from_dict(d)
                    if m.name:
                        self.memories[m.name] = m
                except (KeyError, TypeError, ValueError):
                    continue
        except (OSError, json.JSONDecodeError):
            self.memories = {}

    def save(self):
        """把当前所有记忆项写回磁盘。"""
        with self._lock:
            data = {"memories": [m.to_dict() for m in self.memories.values()]}
        tmp = self.path.with_suffix(".tmp")
        try:
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2),
                           encoding="utf-8")
            os.replace(tmp, self.path)
        except OSError:
            try:
                tmp.unlink(missing_ok=True)
            except OSError:
                pass

    def names(self):
        with self._lock:
            return list(self.memories.keys())

    def get(self, name):
        with self._lock:
            m = self.memories.get(name)
            return Memory(m.name, m.steps) if m else None

    def has(self, name):
        with self._lock:
            return name in self.memories

    def upsert(self, name, steps):
        """新增或覆盖名为 name 的记忆项。返回实际保存的步数。"""
        steps = list(steps)
        if len(steps) > MAX_STEPS_PER_MEMORY:
            steps = steps[:MAX_STEPS_PER_MEMORY]
        with self._lock:
            self.memories[name] = Memory(name, steps)
            count = len(steps)
        self.save()
        return count

    def delete(self, name):
        with self._lock:
            existed = self.memories.pop(name, None) is not None
        if existed:
            self.save()
        return existed


class MemoryPlayer:
    """循环执行引擎：在后台线程里按每步间隔顺序执行一个记忆项。

    - 每执行一步调用 on_step(step, index) 回调（由调用方决定发真机指令还是本地演示）；
    - 每步之间 sleep(step_interval)；
    - 一轮结束后 sleep(loop_interval)，再从头开始，直到 stop() 被调用；
    - stop() 立即终止（在执行回调间隙检查停止事件）。
    """

    def __init__(self, on_step, step_interval=1.0, loop_interval=1.0):
        self.on_step = on_step
        self.step_interval = step_interval
        self.loop_interval = loop_interval
        self._stop_evt = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._running = False
        self._current_name = None

    @property
    def running(self):
        with self._lock:
            return self._running

    @property
    def current_name(self):
        with self._lock:
            return self._current_name

    def start(self, memory):
        """启动循环执行。若已在执行则先停止。"""
        self.stop()
        self._stop_evt.clear()
        with self._lock:
            self._running = True
            self._current_name = memory.name
        self._thread = threading.Thread(
            target=self._run, args=(memory,), daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_evt.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=1.0)
        with self._lock:
            self._running = False
            self._current_name = None
        self._thread = None

    def _run(self, memory):
        steps = memory.steps
        if not steps:
            return
        idx = 0
        while not self._stop_evt.is_set():
            try:
                self.on_step(steps[idx], idx)
            except Exception:
                # 单步异常不打断循环，继续后续步骤
                pass
            if self._stop_evt.wait(self.step_interval):
                break
            idx += 1
            if idx >= len(steps):
                idx = 0
                # 一轮结束，等待循环间隔后再开始下一轮
                if self._stop_evt.wait(self.loop_interval):
                    break


class PingPongPlayer:
    """往复循环执行引擎：正着走到末尾，再反着走回开头，如此往复。

    与 MemoryPlayer 的区别：
      MemoryPlayer 每次从第 0 步开始单向循环（0→1→…→n-1→0→…）；
      PingPongPlayer 是「乒乓球」式往复（0→1→…→n-1→n-2→…→0→…），
      每走一步执行 on_step(step, index, forward)：
        forward=True  表示这一步应「正向执行」（驱动到 step.after）；
        forward=False 表示这一步应「反向执行」（回退到 step.before）。
      这样机械臂可以在一段动作上来回往复，适合连续循环作业。

    - 每步之间 sleep(step_interval)；
    - 一个完整往复（到末尾再回到开头）结束后 sleep(loop_interval) 再开始；
    - stop() 在回调间隙检查停止事件，立即终止。
    """

    def __init__(self, on_step, step_interval=1.0, loop_interval=1.0):
        self.on_step = on_step
        self.step_interval = step_interval
        self.loop_interval = loop_interval
        self._stop_evt = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._running = False

    @property
    def running(self):
        with self._lock:
            return self._running

    def start(self, steps):
        """启动往复执行。steps 为有序步骤序列（非空）。若已在执行则先停止。"""
        self.stop()
        if not steps:
            return
        self._stop_evt.clear()
        with self._lock:
            self._running = True
        self._thread = threading.Thread(
            target=self._run, args=(list(steps),), daemon=True)
        self._thread.start()

    def stop(self):
        """停止往复执行（若在运行）。"""
        self._stop_evt.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=1.0)
        with self._lock:
            self._running = False
        self._thread = None

    def _run(self, steps):
        n = len(steps)
        if n == 0:
            return
        idx = 0
        direction = 1            # +1 正向（走向末尾），-1 反向（走回开头）
        while not self._stop_evt.is_set():
            # 正向：驱动到 after；反向：回退到 before
            forward = direction > 0
            try:
                self.on_step(steps[idx], idx, forward)
            except Exception:
                # 单步异常不打断循环，继续后续步骤
                pass
            if self._stop_evt.wait(self.step_interval):
                break
            idx += direction
            # 到达末尾 → 掉头反向；回到开头 → 掉头正向，并等待循环间隔
            if idx >= n:
                idx = n - 2
                direction = -1
            elif idx < 0:
                idx = 1
                direction = 1
                if self._stop_evt.wait(self.loop_interval):
                    break


def memory_selftest():
    """记忆模块的纯逻辑自检（不依赖 tkinter / 硬件）。"""
    store = MemoryStore(path=Path(__file__).resolve().parent / "_mem_test.json")
    # 基本 upsert / get / delete
    steps = [MemoryStep("angle", 0.0, 30.0, joint_id=1),
             MemoryStep("gripper", 0, 100),
             MemoryStep("angle", 30.0, -45.0, joint_id=3)]
    n = store.upsert("测试记忆", steps)
    assert n == 3, "upsert 应返回 3 步"
    assert store.has("测试记忆")
    got = store.get("测试记忆")
    assert got is not None and len(got.steps) == 3
    assert got.steps[0].joint_id == 1 and abs(got.steps[0].after - 30.0) < 1e-9
    assert got.steps[1].kind == "gripper" and got.steps[1].after == 100.0
    # 覆盖更新
    store.upsert("测试记忆", [MemoryStep("angle", 0.0, 10.0, joint_id=2)])
    assert len(store.get("测试记忆").steps) == 1
    # 从 op 记录 dict 构造
    s = MemoryStep.from_op({"kind": "angle", "joint_id": 4, "before": 0, "after": 55})
    assert s.joint_id == 4 and abs(s.after - 55.0) < 1e-9
    # 持久化重载
    store2 = MemoryStore(path=Path(__file__).resolve().parent / "_mem_test.json")
    assert store2.has("测试记忆") and len(store2.get("测试记忆").steps) == 1
    assert store2.delete("测试记忆")
    assert not store2.has("测试记忆")
    store2.delete("测试记忆")

    # 循环执行引擎：执行一次完整循环（2 步）+ 提前 stop
    executed = []
    player = MemoryPlayer(lambda s, i: executed.append((i, s.after)),
                          step_interval=0.0, loop_interval=0.05)
    mem = Memory("循环", [MemoryStep("angle", 0, 1, joint_id=1),
                          MemoryStep("angle", 0, 2, joint_id=2)])
    player.start(mem)
    time.sleep(0.25)
    player.stop()
    assert player.running is False
    # 至少跑完一整轮（2 步），且顺序正确
    assert len(executed) >= 2, "应至少执行完一轮"
    assert executed[0][0] == 0 and executed[1][0] == 1, "步骤顺序应为 0,1"
    assert executed[0][1] == 1 and executed[1][1] == 2, "after 值应正确"

    # 空记忆不执行
    executed.clear()
    player = MemoryPlayer(lambda s, i: executed.append(i), step_interval=0.0,
                          loop_interval=0.0)
    player.start(Memory("空", []))
    time.sleep(0.02)
    player.stop()
    assert not executed, "空记忆不应产生任何步骤回调"

    # 往复循环引擎：3 步应产生 0→1→2→1→0→… 的「乒乓球」顺序，且 forward 标志正确
    seq = []
    pp = PingPongPlayer(lambda s, i, f: seq.append((i, f)),
                        step_interval=0.0, loop_interval=0.0)
    steps3 = [MemoryStep("angle", 0, 1, joint_id=1),
              MemoryStep("angle", 0, 2, joint_id=2),
              MemoryStep("angle", 0, 3, joint_id=3)]
    pp.start(steps3)
    time.sleep(0.15)
    pp.stop()
    # 前 5 个回调应为 0(正)→1(正)→2(正)→1(反)→0(反)
    assert len(seq) >= 5, "往复执行应至少产生 5 个回调"
    assert [i for i, _ in seq[:5]] == [0, 1, 2, 1, 0], "往复顺序应为 0,1,2,1,0"
    assert [f for _, f in seq[:5]] == [True, True, True, False, False], \
        "正向标志应为 正正正反反"
    assert pp.running is False

    # 单步往复：仅一步时正反交替
    seq.clear()
    pp = PingPongPlayer(lambda s, i, f: seq.append(f), step_interval=0.0,
                        loop_interval=0.0)
    pp.start([MemoryStep("angle", 0, 1, joint_id=1)])
    time.sleep(0.06)
    pp.stop()
    assert len(seq) >= 2, "单步往复应至少产生 2 个回调"
    assert seq[0] is True and seq[1] is False, "单步应先正后反"

    # 清理测试文件
    try:
        Path(__file__).resolve().parent.joinpath("_mem_test.json").unlink(missing_ok=True)
        Path(__file__).resolve().parent.joinpath("_mem_test.json.tmp").unlink(missing_ok=True)
    except OSError:
        pass
    return True


__all__ = ["Memory", "MemoryStep", "MemoryStore", "MemoryPlayer", "PingPongPlayer",
           "MEMORY_FILE", "MAX_STEPS_PER_MEMORY", "memory_selftest"]


if __name__ == "__main__":
    memory_selftest()
    print("MEMORY_SELFTEST_OK")
