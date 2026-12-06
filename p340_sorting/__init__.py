# coding=utf-8
"""P340 传送带分拣套装（整合自 Desktop/P340Sorting_Completed）。

原版是 Elephant Robotics 官方分拣套装示例：两台上位机程序分别控制「拆垛臂」和
「码垛臂」，中间由传送带 + 两个 USB 相机（ArUco 码）串联，跑一个写死的 18 块循环。
原版全部逻辑塞在 demo.py 的一个 while 里，用 cv.imshow 阻塞取图、没有停止按钮、
没有任何超时，接到界面里会直接卡死。

本包把它拆成几层，供 joint_monitor.py 的「传送带分拣」「相机校准」两个板块复用：

    protocol.py  传送带串口协议（0xFF 0xFF 帧 + 校验和），只做收发
    vision.py    ArUco 识别（拆垛多块排序 / 码垛单块 yaw），可选无窗口
    arms.py      ultraArm 动作封装（拆垛臂 / 码垛臂），带 sync 超时保护
    calibration.py 中心坐标校准（视觉相对偏移 + 臂绝对坐标 → coords0）
    calib_store.py 校准结果落盘（centers + coords0），两个面板共用
    flow.py      分拣流程状态机（后台线程 + 停止事件 + 计数 + 日志回调）

设计原则与主程序一致：纯逻辑层不 import tkinter；tkinter 只在 sorting_panel.py
与 calib_panel.py；
所有阻塞动作都能被「停止」打断，不再出现关窗口时线程还在动机械臂的情况。

标定值（角度 / 坐标 / 相机内参）沿用原版 demo 的实测数据，见 arms.py 的 ArmPoints
与 vision.py 的 CAMERA_MATRIX；换工位必须重新标定，否则会撞机。
"""

from __future__ import annotations

__all__ = ["protocol", "vision", "arms", "calibration", "calib_store",
           "flow", "sorting_selftest"]


def sorting_selftest():
    """纯软件自检：协议帧 / 排序 / 中心校准 / 校准落盘 / 流程停止。无设备、无界面。"""
    from p340_sorting import protocol, vision, calibration, calib_store, flow

    protocol.protocol_selftest()
    vision.vision_selftest()
    calibration.calibration_selftest()
    calib_store.calib_store_selftest()
    flow.flow_selftest()
    return True
