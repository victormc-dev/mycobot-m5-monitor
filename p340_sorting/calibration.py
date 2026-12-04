# coding=utf-8
"""中心坐标校准：视觉相对偏移 + 机械臂绝对坐标 → coords0。

现场一次，四步：

1. 木块随便放在料仓里，开画面，看到它相对**校准中心**的偏移 Δu / Δv（像素，
   自动按 z/f 换算成毫米）；
2. 手动操作该臂（松轴拖动或示教器点动）移到**这块木块正上方**，吸盘贴住码面；
3. 读 M114 得绝对坐标 (X, Y, Z, yaw)；
4. coords0 = 臂坐标 − 视觉偏移，即「画面中心那一点对应的臂绝对坐标」。

之后运行时目标点 = coords0 + 视觉偏移，**不再依赖写死的 pick / grab 基准点**，
换工位只要重做这一步，不用再逐点示教。

轴映射必须与动作代码保持一致（否则和示教值脱钩）：

* 拆垛臂：``FeedArm.pick_to_belt(x, y)`` 里是 ``bx + x, by - y``，而 flow 传进来的
  是 ``(视觉 y, 视觉 x)``（复现原版 ``move(data[i][2], data[i][1])``），所以
  世界 X = X0 + Δv，世界 Y = Y0 − Δu。
* 码垛臂：``StackArm.pick(x, y)`` 里是 ``grab[0] + x, grab[1] + y``，所以
  世界 X = X0 + Δu，世界 Y = Y0 + Δv。

Z 取臂读数（吸盘贴住码面时的高度），用作首层抓取高度；后续层仍按 layer_z 递降。
"""

from __future__ import annotations

# (视觉分量, 符号) × 两轴：世界 X / 世界 Y 分别由哪个视觉分量、乘什么符号得到
AXIS_MAP = {
    "feed": ("v", 1.0, "u", -1.0),
    "stack": ("u", 1.0, "v", 1.0),
}

AXIS_HINT = {
    "feed": "X = X0 + Δv，Y = Y0 − Δu（相机 90° 安装，与原版一致）",
    "stack": "X = X0 + Δu，Y = Y0 + Δv",
}


def axis_offsets(which, du_mm, dv_mm):
    """视觉偏移 → 该臂的世界坐标偏移 (dx, dy)，单位 mm。"""
    ax, sx, ay, sy = AXIS_MAP.get(which, AXIS_MAP["stack"])
    comp = {"u": float(du_mm or 0.0), "v": float(dv_mm or 0.0)}
    return sx * comp[ax], sy * comp[ay]


def solve_coords0(which, arm_coords, du_mm, dv_mm):
    """由臂绝对坐标和视觉偏移反推画面中心对应的臂坐标 coords0。

    arm_coords: M114 读到的 [X, Y, Z, yaw]（不足 4 位时 yaw 记 0）。
    """
    if not arm_coords or len(arm_coords) < 3:
        raise ValueError("臂坐标不完整：{}".format(arm_coords))
    dx, dy = axis_offsets(which, du_mm, dv_mm)
    x0 = float(arm_coords[0]) - dx
    y0 = float(arm_coords[1]) - dy
    yaw = float(arm_coords[3]) if len(arm_coords) > 3 else 0.0
    return [round(x0, 2), round(y0, 2), round(float(arm_coords[2]), 2), round(yaw, 2)]


def target_coords(which, coords0, du_mm, dv_mm, z=None):
    """coords0 + 视觉偏移 → 该块的目标绝对坐标（z 缺省用 coords0 的 Z）。"""
    if not coords0:
        raise ValueError("尚未校准 coords0")
    dx, dy = axis_offsets(which, du_mm, dv_mm)
    zz = float(coords0[2]) if z is None else float(z)
    return [round(float(coords0[0]) + dx, 2), round(float(coords0[1]) + dy, 2),
            round(zz, 2), float(coords0[3])]


def fmt_coords(coords):
    if not coords:
        return "未校准"
    return "({:.2f}, {:.2f}, {:.2f}, {:.2f})".format(
        float(coords[0]), float(coords[1]), float(coords[2]),
        float(coords[3]) if len(coords) > 3 else 0.0)


def calibration_selftest():
    """纯逻辑自检：往返一致、轴映射与动作代码一致。"""
    # 拆垛：世界 X = X0 + Δv，世界 Y = Y0 − Δu
    c0 = solve_coords0("feed", [200.0, 50.0, 60.0, 5.0], du_mm=10.0, dv_mm=-20.0)
    assert c0 == [220.0, 60.0, 60.0, 5.0], "拆垛 coords0 错误: {}".format(c0)
    back = target_coords("feed", c0, 10.0, -20.0)
    assert back[:2] == [200.0, 50.0], "拆垛往返不一致: {}".format(back)

    # 码垛：世界 X = X0 + Δu，世界 Y = Y0 + Δv
    c1 = solve_coords0("stack", [200.0, 50.0, 66.8, -16.85], du_mm=10.0, dv_mm=-20.0)
    assert c1 == [190.0, 70.0, 66.8, -16.85], "码垛 coords0 错误: {}".format(c1)
    back1 = target_coords("stack", c1, 10.0, -20.0)
    assert back1[:2] == [200.0, 50.0], "码垛往返不一致: {}".format(back1)

    # 偏移为零时 coords0 就是臂读数本身（木块正好在画面中心）
    assert solve_coords0("feed", [1.0, 2.0, 3.0, 4.0], 0, 0) == [1.0, 2.0, 3.0, 4.0]
    # 缺项保护
    try:
        solve_coords0("feed", None, 0, 0)
    except ValueError:
        pass
    else:
        raise AssertionError("空臂坐标应抛 ValueError")

    assert fmt_coords([1.234, -5.6, 7.0, 0.0]) == "(1.23, -5.60, 7.00, 0.00)"
    return "CALIBRATION_SELFTEST_OK"
