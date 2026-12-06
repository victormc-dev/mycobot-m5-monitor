# myCobot M5 Monitor

**myCobot 280 / 320 M5 六轴关节监控 + ultraArm P340 四轴码垛臂监控 + 传送带分拣**。一套界面、一套代码，支持 **280 M5（默认）**、**320 M5**、**ultraArm P340** 三个型号；界面左列「机械臂型号」选择卡可随时切换。工具栏「板块」下拉另有**传送带分拣**（双 ultraArm + 传送带 + 双 ArUco 相机）与**相机校准**（视觉偏移 → coords0），见第三、四节。

> 仓库已由 `mycobot-280-m5-monitor` 更名为 **[mycobot-m5-monitor](https://github.com/victormc-dev/mycobot-m5-monitor)**。GitHub 自动重定向旧链接；已有本地克隆可执行
> `git remote set-url origin https://github.com/victormc-dev/mycobot-m5-monitor.git`
>
> 适配前的 280 M5 原版已发布为 [v1.0.0 Release](https://github.com/victormc-dev/mycobot-m5-monitor/releases/tag/v1.0.0)（快照 commit `77866ac`）。

---

## 一、支持型号

| 项目 | 280 M5（默认） | 320 M5 | ultraArm P340 |
|---|---|---|---|
| 类型 | 6 轴协作臂 | 6 轴协作臂 | **3~4 轴步进码垛臂** |
| Python 驱动 | `MyCobot280` | `MyCobot320` | `ultraArmP340` |
| 读数接口 | `get_angles()` | `get_angles()` | **`get_angles_info()`** |
| 串口波特率 | 115200 | 115200 | 115200 |
| 工作半径 / 负载 | 280 mm / 原项目未声明 | 350 mm / 1 kg | 340 mm / 650 g |
| 供电 | 12V / 3–5A，DC 5.5×2.1 | **DC 24V**（官网 120W / 文档 9.2A） | 12V 5A DC |
| 关节限位 | ±180 显示量程 | J1~J5 ±165°、J6 ±175° | J1 −150~+170°、J2 −20~+90°、J3 −5~+75° |
| 姿态视图 | 六轴 3D 球腕链 | 六轴 3D（连杆 ×1.25） | **独立四轴平面姿态面板** |
| 硬件流程 | Transponder / `Atom: OK` | 官方 320 首次使用流程 | 官方 ultraArm 文档，无 Transponder/Atom |

**不带 `--model` 运行即为 280 M5**，行为与 v1.0.0 逐行比对一致；320 与 P340 均为增量适配，**六轴渲染实现从未改写**。P340 因关节数与读数协议不同，使用 `p340_view.py` 独立面板。

## 二、快速开始

```bash
# 环境自检（不接硬件即可运行）
python check_env.py
python check_env.py --model 320
python check_env.py --model p340

# 启动监控界面（左列选择卡 / 状态栏下拉均可切换）
python joint_monitor.py

# 无界面自检：数据源校验 / 运动学矩阵 / 320 与 P340 适配层断言
python joint_monitor.py --selftest

# P340 面板交互自检：回零门禁 / 拖动入队 / 4 轴行号
python joint_monitor.py --p340-test

# 六轴示例（仅 280/320）
python examples/01_led_blink.py --model 320 --dry-run
python examples/02_read_angles.py --model 320 --port COM3

# P340 专属只读示例（--axes 3/4 对应官方 3-4 自由度）
python examples/04_p340_read_angles.py --port COM3
python examples/04_p340_read_angles.py --port COM3 --axes 4
```

Windows 下把 `python` 换成 `.\.venv\Scripts\python.exe`；一键建环境仍用原文的 `setup.ps1`。离线模式直接 `python` 即可——`vendor/` 已解包 `pymycobot 3.9.9` + `pyserial 3.5`，内含 `mycobot320.py` 与 `ultraArmP340.py`，**320 / P340 适配均零新增依赖**。前三个示例依赖六轴 API，不适用于 P340。

**macOS 一键启动**：双击 `start_monitor.command` 即可在「终端」启动界面（首次先执行 `chmod +x start_monitor.command`）。脚本自动挑选 Python（`.venv` → PATH → Homebrew/系统 → WorkBuddy 内置），没有 `.venv` 时由 `bootstrap.py` 回退到 `vendor/` 离线依赖，**零配置**；型号默认 280，启动后在界面左列「型号」选择卡随时切换。

```bash
./start_monitor.command                       # 双击等同
./start_monitor.command --check --model 320   # 只跑环境自检
./start_monitor.command --setup               # 一次性建 .venv（清华镜像）
./start_monitor.command --dry-run             # 只打印将执行的命令
```

> 运行失败时终端会保留错误信息并等待回车；`--check` / `--setup` 不需要图形界面。

### P340 操作逻辑（步进电机硬约束）

官方文档《关节控制》《坐标控制》的每个示例都写着同一句：**运动之前必须回零，
否则无法获取正确的角度/坐标**。P340 是开环步进电机、无编码器，所以本程序把这条
约束做成了强制执行的门禁，顺序不对就不动作：

| 步骤 | 界面操作 | 底层指令 | 门禁效果 |
|---|---|---|---|
| 1 | 主工具栏「连接机械臂」（选 COM 口） | 打开串口 + `set_speed_mode(0)` | 徽标 ● 未回零，角度显示 `--` |
| 2 | 面板「回零 G28」 | `G28` 并等 `ok`（自带 30 s 超时，不阻塞界面） | 成功 → 角度/坐标开始实时读串口 |
| 3 | 面板「运动」默认「绝对 G90」 | 每条指令前重申 `G90` | 拖动条下发的是**目标角**；可切「相对 G91」发增量 |
| 4 | 拖动角度条 | `set_angle(j, 目标, 速度)`，拖动中每 90 ms 节流下发 | 目标先按限位裁剪，回零前拖动被门禁拦截 |

**回零后角度/坐标实时读串口**：官方 `get_angles_info()`（M12）与
`get_coords_info()`（M114）在回零后可返回正确值。面板**每帧读角度、每 2 帧读坐标**
（均带 0.5 s 超时，绝不卡死采集线程）；角度条、数值、3D 姿态与坐标卡都按读回值
实时刷新。读回失败时数值显示 `--.--` 并回退到软件模型基准，状态栏标注读回失败
次数；未回零前一律显示 `--`。

门禁细节：

- 未回零时拖动角度条 → 状态栏提示，松手也不发指令，数值保持 `--.--`；
- 「阻尼锁定」关闭（`M17` 松轴）后位置失效 → 自动回到未回零，必须重新 G28；
- 断开机械臂 / 串口断开 → 同样回到未回零；
- 「相对 G91」为备用模式：拖动条改发相对增量（单次 ≤ ±45°）；
- 指令全部进采集线程的队列串行执行，UI 线程不碰串口，避免读写竞态。

### P340 外设与操作记录

| 控件 | 底层指令 | 说明 |
|---|---|---|
| 吸泵 | `M22` 开 / `M23` 关 | 对应官方 `set_gpio_state(0)=开、1=关`；不涉及运动，随时可切 |
| 阻尼锁定 开 | `M18` LOCK_SERVOS | 步进电机使能，保持力矩，手推不动 |
| 阻尼锁定 关 | `M17` RELEASE_SERVOS | 掉电松轴，可手推示教；位置随即失效需重新 G28，J2/J3 会因重力下落 |
| 操作记录 | — | 关节动作 / 吸泵 / 锁定全部留痕，可撤销与重做，上限 200 条 |
| 动作记忆 | — | 与 280 共用 `memory.py`：从操作记录勾选保存或现场录制，支持循环/往复执行、删除，持久化到 `memory_data.json`（四轴记忆回放自动过滤 J5/J6） |

撤销语义：绝对模式下关节记录按目标角与前值回退，相对模式按**相反增量**下发
（+12° → −12°，仍受 ±45°/次与限位约束）；
吸泵与锁定回到切换前的状态。松轴之后撤销关节会被回零门禁拦下并提示，需先 G28。
吸泵与锁轴指令同样走采集线程队列，并改成自己写串口 + 短超时读 `ok`——驱动
`set_gpio_state()` / `power_on()` 内部的 `_respone()` 在队列积压时会 `while True`
死等，会把采集线程卡死。

## 三、传送带分拣板块

工具栏最左侧的「板块」下拉里新增第二个板块：**传送带分拣**（整合官方 ultraArm 分拣套装，
原版留档在 `reference/P340Sorting_Completed/`）。板块切换与串口 / 波特率 / 采样同在一行，
不再单占一条顶栏；三个板块共用一个主区，切换不销毁对方状态——分拣跑到一半切回监控看读数，
回来作业还在跑。分拣 / 校准板块下工具栏的监控串口控件变灰，右上按钮变成「回到监控板块」。

```powershell
.\.venv\Scripts\python.exe joint_monitor.py --board sorting   # 直接进分拣板块
.\.venv\Scripts\python.exe joint_monitor.py --sorting-test    # 无设备自检
```

三列：**左**设备与参数（3 串口 / 2 相机 / 吸盘补偿 / 速度 / 目标块数）、
**中**启停 + 10 行滚动日志 + 本次作业统计（已码放 / 已上料 / 异常 / 用时）、**右**手动调试
（传送带开关 / 两臂回零 / 吸泵 / 单帧识别）。

**本板块不放相机画面**：看图与做中心校准都在「相机校准」板块，那里画面更大、不和作业抢相机；
抓取基准 `coords0` 由校准板块写盘、分拣主板每次「开始分拣」前重读，改完切回来直接生效。

| 要点 | 说明 |
|---|---|
| 流程 | 拆垛相机识别 6 块 → 逐块吸放到传送带 → 开带 7s（12V 电源改 5s）→ 码垛相机识别位姿 → 抓取并按块号落入托盘 6 槽 × 3 层 |
| 依赖 | 视觉需 `opencv-python` + `numpy`（**可选安装**，缺了只是分拣不可用，监控照常启动） |
| 停止 | 当前动作收尾后生效，`finally` 兜底关泵 + 停带，不留「人走了带还在转」 |
| 演练 | 勾「演练模式」不发任何串口指令，空跑全流程核对参数 |
| 标定 | 抓取基准点用「相机校准」板块算出的 `coords0`（一次校准）；过渡点、放置点、托盘槽位仍是原版示教值，换工位要核对；详见 `README_SORTING.md` |

相比原版 demo 修掉的坑：`Serial.write(list)` 在 pyserial 3.x 会抛 `TypeError`
（表现为**一条指令都发不出去**）、`ua.sync()` 无应答时永久卡死线程、没有停止按钮、
`cv.imshow` 阻塞取图、`pose` 为 `None` 时直接 IndexError。细节见 `README_SORTING.md` 第五节。

## 四、相机校准板块

工具栏「板块」下拉第三个值 **相机校准**（`calib_panel.py`），专做「视觉偏移 → 臂绝对坐标」
的换算，不再和分拣板块挤一个画面：

```powershell
.\.venv\Scripts\python.exe joint_monitor.py --board calib     # 直接进校准板块
.\.venv\Scripts\python.exe joint_monitor.py --calib-test      # 无设备自检
```

三列：**左**设备与相机 + **臂点动 JOG**（臂串口 / 两个相机序号 / 连接臂 / 回读 / G28 /
X·Y·Z·R 四个滑块 / 点动速度）、
**中**相机实时画面 + 读数两行 + 四个按钮（读臂坐标 / 算 coords0 / 设为中心 / 清除）+ 5 行日志、
**右**校准结果 / 最近臂读数 / 操作步骤 / 标定前提 / 轴映射。

**校准步骤**：木块任意摆放 → 点「开画面」看绿十字（画面中心）与红点（码）的偏差 →
**拖左列 X/Y/Z 滑块把吸盘压到木块正上方**（也可手推，滑块更稳）→ 「读臂坐标」读 M114 绝对坐标 → 「算 coords0」：
`coords0 = 臂坐标 − 视觉偏移`，结果自动写盘（`~/.mycobot/sorting_calib.json`，
v2 格式 `{version, centers, coords0}`）。画面里点空白处可把该点设为中心（人工修正光轴），
「清除」回到原版示教值。

| 要点 | 说明 |
|---|---|
| 前提 | 两臂先 `G28` 回零；第 4 轴在手抓姿态、yaw 一起记进 coords0；吸盘压住木块时读数最准 |
| 轴映射 | 拆垛 `X=X0+Δv, Y=Y0−Δu`；码垛 `X=X0+Δu, Y=Y0+Δv`（与动作代码一致，`p340_sorting/calibration.py`） |
| 点动 | 「连接臂」常驻串口后拖滑块即下发绝对坐标（默认速度 35，只保留最后一帧）；读不到 M114 会拒绝连接，防盲动撞机；离开板块 / 开始分拣自动断开，把 COM 让给分拣 |
| 生效 | 写盘后分拣板块下次「开始分拣」自动重读，不用重启程序 |

## 五、文件与文档

| 文件 | 说明 |
|---|---|
| `joint_monitor.py` | 主程序：**工具栏板块下拉**、三列界面、左列型号选择卡、六轴 3D 姿态、角度条 / 趋势、自检 |
| `robot_profiles.py` | **型号真源**：三型号规格、驱动工厂、关节限位、读数接口、几何缩放、文案 |
| `p340_view.py` | **P340 四轴面板**：角度条拖动发指令、回零门禁、吸泵 / 阻尼锁定开关、操作记录撤销重做、趋势 / 坐标 / 3D 姿态、3-4 轴切换 |
| `p340_motion.py` | **P340 运动层**：回零门禁、相对增量规划、限位裁剪、软件角度模型、吸泵 / 锁轴指令封装、纯逻辑自检 |
| `sorting_panel.py` | **传送带分拣板块界面**：三列配置 / 勾选启停 / 10 行日志 / 本次作业统计 / 手动调试、演练模式、单帧识别（不含相机画面） |
| `calib_panel.py` | **相机校准板块界面**：内嵌实时画面 + 码叠加 + 读臂坐标 / 算 coords0 / 设为中心 / 清除、coords0 结果与轴映射说明 |
| `p340_sorting/` | **分拣逻辑包**：`protocol.py` 传送带帧协议、`vision.py` ArUco + 画面叠加 + 中心偏差、`calibration.py` 中心校准 → coords0、`calib_store.py` 校准落盘、`arms.py` 两臂动作、`flow.py` 流程状态机 |
| `check_env.py` | 依赖检查、串口扫描、可选联机只读测试（按型号选读数接口） |
| `start_monitor.command` | **macOS 一键启动器**：双击启用 / `--model` / `--setup` / `--check` / `--dry-run` |
| `examples/01~03` | 六轴示例：LED / 读角度 / 回零摆动（仅 280/320） |
| `examples/04_p340_read_angles.py` | P340 专属只读角度 / 坐标示例 |
| `README_320.md` / `README_P340.md` / `README_SORTING.md` | 320 / P340 / 分拣板块说明：参数对照、官方来源、边界与回滚 |
| `backup_280_original/` / `backup_before_p340/` | 两轮适配前的文件备份 |
| `reference/P340Sorting_Completed/` | **分拣套装原版源码留档**（含 demo、相机、两臂类与测试工具），只作标定与行为对照 |
| `vendor/` | 离线依赖（含 `mycobot320.py` 与 `ultraArmP340.py`） |

## 六、版本

| 版本 | 内容 |
|---|---|
| `v1.0.0` | 280 M5 原版（适配前快照），已发布 Release |
| `v1.3.0` | 拖动角度条发指令 / 夹爪控制 / 操作记录撤销重做；四轴 P340 面板与 3D 姿态 |
| `v1.4.0` | **P340 完成版**：回零门禁 + 相对增量 + 软件角度模型 + 吸泵 / 阻尼锁定 / 操作记录撤销重做；修复串口 `bytes` 写入与回零按钮卡死；附 Setup / Portable 安装包 |
| `v2.0.0` | **动作记忆版**：280 新增动作记忆（勾选步骤保存 / 现场录制 / 循环与往复执行）+ 教学注释；含 P340 全部功能，附 Setup / Portable 安装包 |
| `v2.1.0` | **三板块版**：工具栏板块下拉并入串口栏（关节监控 / 传送带分拣 / 相机校准）；新增分拣板块（双 ultraArm + 传送带 + ArUco）；中心校准改为 coords0（视觉相对偏移 + 臂绝对坐标）；校准板块独立并内置**臂点动 JOG**（X/Y/Z/R 滑块 + G28 + 回读）；分拣日志精简为 10 行 + 「本次作业」统计；附 Setup / Portable 安装包 |
| `main` | 与 `v2.1.0` 同步 |

打包脚本在 `.wheels/`（已入库）：`python .wheels/build_all.py` 重建 Setup + Portable，
`python .wheels/verify_setup.py` 做安装 / 自检 / 卸载端到端验证。工具链固定
PyInstaller 6.11.1（清华源），载荷逐文件写入并断言 Tcl/Tk 与 P340 驱动齐全。
发布版本号只在 `.wheels/version.py` 一处维护，`build_all` / `installer` / `make_payload` / `verify_setup`
全部从它读；打包命令带 `--collect-submodules numpy cv2`——否则 numpy 2.5 的
`numpy._core._exceptions` 等纯 Python 子模块会被漏收，打包版 cv2 报「requires numpy」，
分拣 / 校准的视觉功能整个失效。

---

## 附录：myCobot 280 M5 原始环境文档（原文保留）

以下为适配前 `README.md` 的**全文，一字未改**，供 280 M5 的驱动安装、固件烧录、myStudio 使用与排错查阅。其中「Transponder / Atom 固件」等内容**仅适用于 280 M5**；320 M5 与 P340 请以上文表格及 `README_320.md` / `README_P340.md` 为准。

---

# myCobot 280 M5 本地运行环境

依据官方文档 [myCobot 280 M5 中文文档](https://docs.elephantrobotics.com/docs/mycobot_280_m5_cn/) 搭建，重点是 **6.1.1 环境搭建**、**5.2 myStudio 软件使用说明**、**4. 首次安装**。

---

## 一、当前状态

| 项目 | 状态 | 说明 |
|---|---|---|
| 本机 Python | ✅ 已存在 | `C:\Users\ThinkPad\AppData\Local\Programs\Python\Python313\python.exe`（3.13） |
| git / pip | ✅ 已存在 | git 位于 `C:\Program Files\Git\cmd\git.exe` |
| pymycobot | ✅ 离线包已就位 | `vendor/pymycobot` **3.9.9**，与 280 M5 2023 版文档配套，仅依赖 pyserial |
| pyserial | ✅ 离线包已就位 | `vendor/serial` **3.5** |
| `.venv` + pip 正式安装 | ✅ 已完成 | Python 3.13.7；`pymycobot 3.9.9` / `pyserial 3.5`（清华镜像） |
| 运行时验证 | ✅ 已通过 | `IMPORT_OK`、自检退出码 0、三个示例均可启动，详见下方验证记录 |
| 串口驱动 / 固件 / 机械臂联机 | ⏳ 需硬件侧操作 | 见「五、硬件前置条件」 |

> **说明**：离线包已解包到 `vendor/`，`bootstrap.py` 会自动把它加入 `sys.path`，因此**即使没有 `.venv`，用任意 Python 3 直接运行 `check_env.py` 和示例也能导入 `MyCobot280`**。
> **会话限制**：WorkBuddy 工具会话启动时会注入 4 个代理变量（`HTTP_PROXY`/`http_proxy`、`HTTPS_PROXY`/`https_proxy`，指向 `127.0.0.1:37860`）；注册表 HKCU/HKLM 中均无此项，**重启不会消除**。Windows 环境变量名不区分大小写，重复键使 .NET 环境块构建失败，会话内 `CreateProcess` 直接崩溃。已封装 `run_via_task.ps1` 按需绕过（见「八」）。**你自己开的终端 / PyCharm 完全不受影响**。

---

## 二、目录结构

```
MyCobot/
├─ README.md                 本说明
├─ requirements.txt          固定版本依赖（pymycobot==3.9.9 / pyserial==3.5）
├─ setup.ps1                 一键建立 .venv + 国内镜像安装 + 自检
├─ bootstrap.py              依赖引导：优先 venv，失败回退离线 vendor
├─ check_env.py              环境自检 + 串口扫描 + 可选联机测试
├─ examples/
│  ├─ 01_led_blink.py        官方 LED 闪烁示例（带参数、安全确认）
│  ├─ 02_read_angles.py      读取六个关节角与末端坐标（只读，最安全）
│  └─ 03_gohome.py           回零 + 单关节摆动（会动，需二次确认）
├─ vendor/                   离线依赖（wheel 解包，可直接 import）
└─ .wheels/                  下载的原始 wheel 与 4.0.7 备份（可删）
```

---

## 三、快速开始

### 1）环境已就绪，直接使用

```powershell
cd C:\Users\ThinkPad\Documents\MyCobot
.\.venv\Scripts\python.exe check_env.py
```

**验证记录（2026-11-04 实测）**

| 项目 | 结果 |
|---|---|
| Python | 3.13.7（`.venv`） |
| pip 安装 | `Successfully installed pymycobot-3.9.9 pyserial-3.5`，退出码 0 |
| 导入验证 | `IMPORT_OK pymycobot=3.9.9 pyserial=3.5`，`MyCobot280` 可用 |
| `check_env.py` | 结论「软件环境就绪 [OK]」，退出码 0，中文输出正常 |
| 三个示例 | 01 dry-run 退出码 0；02/03 未指定端口时正确提示并退出（不会误动作） |
| 串口扫描 | 未发现串口设备（机械臂尚未连接，属预期） |

安装与验证日志：`.wheels/setup_log.txt`、`.wheels/verify2_log.txt`。

### 2）重建环境（可选）

换 Python 版本或环境损坏时，在 **PowerShell** 中执行：

```powershell
cd C:\Users\ThinkPad\Documents\MyCobot
powershell -ExecutionPolicy Bypass -File .\setup.ps1
```

脚本会：创建 `.venv` → 用清华镜像 `pip install -r requirements.txt` → 自动运行 `check_env.py`。

### 3）离线模式（无需 `.venv`）

```powershell
python check_env.py
python examples\01_led_blink.py --dry-run
```

### 4）常用命令

```powershell
# 自检（含串口扫描）
.\.venv\Scripts\python.exe check_env.py

# 扫描到 COM3 后，联机测试（只读，不动作）
.\.venv\Scripts\python.exe check_env.py --port COM3

# LED 闪烁（官方示例，需 Transponder 已开启）
.\.venv\Scripts\python.exe examples\01_led_blink.py --port COM3 --loops 3

# 读取关节角 / 坐标
.\.venv\Scripts\python.exe examples\02_read_angles.py --port COM3
```

---

## 四、关键参数（务必核对）

| 项目 | 值 |
|---|---|
| Python 类 | `from pymycobot.mycobot280 import MyCobot280` |
| 串口 | 设备管理器 → 端口(COM 和 LPT) 查看，如 `COM3`；Linux 为 `/dev/ttyUSB0` |
| **波特率** | **115200**（M5 版本，写错会「程序正常但机械臂无反应」） |
| 供电 | **12V / 3–5A，DC 5.5×2.1**，必须外接官方电源；**仅插 Type-C 不足以驱动** |
| 底座 | 必须固定在平面吸盘底座 / G 型夹 / 牢固机座，否则运动会倾覆 |
| 屏幕功能 | 烧录后选择 **Transponder**，按 **A** 键，出现 `Atom: OK` 即转发通道就绪 |

---

## 五、硬件前置条件（官方流程）

### 1. 安装串口驱动

| 芯片 | 设备管理器显示 | Windows 驱动 |
|---|---|---|
| CP210X (CP2104) | `Silicon Labs CP210x USB to UART Bridge` | <https://download.elephantrobotics.com/software/drivers/CP210x_VCP_Windows.zip> |
| CP34X (CH9102) | `USB-Enhanced-SERIAL CH9102` | <https://download.elephantrobotics.com/software/drivers/CH9102_VCP_SER_Windows.exe> |
| 末端 Atom | — | <https://download.elephantrobotics.com/software/drivers/CDM21228_Setup.zip> |

> 不确定芯片时**两个都装**。装完重新插拔 USB，到设备管理器确认 COM 号。

### 2. 安装 myStudio 并烧录固件

- 下载：<https://www.elephantrobotics.com/download/> 或 <https://github.com/elephantrobotics/myStudio>（Windows 选 `.exe`，最新版 V3.5.8）
- **安装路径不能包含空格**
- 固件版本：

| 部位 | 固件 | 推荐版本 |
|---|---|---|
| M5Stack-Basic（底部） | miniRobot | **v2.1** |
| Atom（末端） | atomMain | 序列号 ≤ `ER28001202200415` 或无序列号 → **v4.1**；≥ `...0416` → **v5.1**（出厂默认已烧录，通常无需重烧） |

### 3. 上电与连接检测

1. 接 12V 电源 → 用 Type-C 连接 M5Stack-Basic 与 PC。
2. Basic 屏选择 **Information** → 按 **A**：查看 Atom 与六个电机连接状态；按 **B**：查看版本信息；按 **C**：退出。
3. 烧录完成后在 Basic 屏选择 **Transponder**，按 **A**，出现 `Atom: OK`。
4. 之后 PC 端 Python 才能通过串口控制机械臂。

---

## 六、常见问题

| 现象 | 处理 |
|---|---|
| `ModuleNotFoundError: No module named 'serial'` | 运行 `setup.ps1`；或确认 `vendor/serial` 存在、`bootstrap.py` 在同目录 |
| `SerialException: could not open port 'COM3'` | COM 号写错 / 被 myStudio 或串口助手占用，关闭占用程序 |
| 程序无报错但机械臂不动 | ① 检查波特率是否 115200；② Basic 是否处于 **Transponder** 且显示 `Atom: OK`；③ 是否接了 12V 电源 |
| 设备管理器看不到 COM 口 | 未装 CP210X / CP34X 驱动，或换一根支持数据的 Type-C 线 |
| PyCharm 里红色波浪线 | PyCharm → Settings → Project → Python Interpreter 指向 `.venv\Scripts\python.exe`，勾选 Inherit global site-packages |
| Python 3.13 下报兼容性错误 | 本机 3.13.7 已实测可用；若换环境后报错，按官方文档改装 **Python 3.10.7**（勾选 `Add Python to PATH`），再用 `setup.ps1 -PyExe <路径>` 重建 |
| WorkBuddy 会话内跑 python 报 `AccessViolationException` | 客户端注入的 4 个大小写重复代理变量所致，**注册表里没有、重启无效**；用 `.\run_via_task.ps1 -Command "..."` 代跑，或直接在自己的终端 / PyCharm 里运行。属 WorkBuddy 客户端问题，建议向官方反馈 |

---

## 七、版本说明

- 当前固定 **pymycobot 3.9.9 + pyserial 3.5**：与 280 M5（2023）文档配套，`MyCobot280` API 一致，顶层只依赖 pyserial，轻量且可复现。
- 官方 `pip install pymycobot --upgrade` 会装到 **4.0.7**，该版本顶层额外依赖 `numpy`、`bleak`，代码里 `from pymycobot.mycobot280 import MyCobot280` 仍然可用。如需升级：

```powershell
.\.venv\Scripts\python.exe -m pip install "pymycobot==4.0.7" -i https://pypi.tuna.tsinghua.edu.cn/simple
```

---

## 八、会话内执行器 `run_via_task.ps1`

仅当需要在 **WorkBuddy 工具会话内**代跑命令时使用（该会话无法直接创建子进程）：

```powershell
cd C:\Users\ThinkPad\Documents\MyCobot
.\run_via_task.ps1 -Command ".venv\Scripts\python.exe check_env.py --port COM3"
.\run_via_task.ps1 -Command ".venv\Scripts\python.exe examples\01_led_blink.py --port COM3" -TimeoutSec 120
```

原理：命令写入临时 `.cmd` → 按需注册 Windows 计划任务 → 由任务计划服务（环境干净，无注入代理变量）创建进程 → 输出重定向到 `.wheels/runner_log.txt` 并回显 → **自动注销任务**，系统不留常驻项。

实测（2026-11-04 重启后）：`.venv` 完好、Python 3.13.7、`check_env.py` 退出码 0、结论「软件环境就绪 [OK]」；`PORT_COUNT=0`，机械臂尚未连接。

---

## 九、关节角度实时监控软件 `joint_monitor.py`

**双击 `start_monitor.cmd`** 即可启动；选择 COM 口后点「连接机械臂」开始读取：

```powershell
cd C:\Users\ThinkPad\Documents\MyCobot
.\.venv\Scripts\python.exe joint_monitor.py          # 自动
```

| 功能 | 说明 |
|---|---|
| 六关节实时角度 | J1~J6 数值（`{:+.2f}`）+ 双向彩色条形，显示量程 ±180° |
| 角度趋势曲线 | 最近 120 帧、六色折线，便于观察运动过程 |
| **独立纵列 3D 几何演示** | **J1~J6 全部参与**：3x3 旋转矩阵串联运动链 + 正交投影线框；**独占中间纵列、高度铺满主区**，每个关节一个彩色轴环，深度排序绘制 |
| **动作记忆（记忆功能）** | 左列「动作记忆」卡片：选择栏列出已保存的记忆项，可**循环执行**；支持「保存勾选步骤」（从操作记录勾选）与「开始录制 / 停止录制」（现场录制拖动操作）两种来源，记忆持久化到 `memory_data.json` 重启不丢失 |
| 视角操作 | 左键拖动旋转、滚轮缩放、双击或「复位视角」按钮复位 |
| 流畅度 | 3D 独立于串口采样率以 **~30 FPS 插值重绘**（最小角差、±180° 规范），低速采样也不卡 |
| 末端坐标 | X/Y/Z/Rx/Ry/Rz，真机每 5 帧读取一次 `get_coords()` |
| 连接配置 | 串口下拉自动扫描、波特率默认 **115200**、采样间隔 100/200/500/1000 ms |
| 线程模型 | 后台线程读串口 + 队列投递，主线程 40 ms 轮询刷新，UI 不卡 |
| **三列布局** | 左：六关节数值 / 中：**3D 几何演示（主列，weight 6）** / 右：趋势 + 坐标；列权重 1:6:2，3D 列始终最宽 |
| **三列等高对齐** | 中列与右列画布高度都按 `宿主高度 - 各自固定开销` 计算，**三列底边对齐**（实测留白 8px，无裁切）；高趋势画布自动加密网格并加 ±180 刻度与时间轴 |
| **窗口自适应** | 启动时按屏幕工作区选初始尺寸并居中；缩放时所有画布按实际尺寸重绘，3D 按包围盒自动缩放居中，机械臂始终完整可见 |
| 窄/矮窗口兜底 | **工具栏保持单行**（紧凑控件 + 尾部弹性列，880 宽仍有 24px 余量）、说明文字矮窗口自动精简、主区过矮时自动出现纵向滚动条；`minsize` 880×600 |

**关节映射（按官方 URDF 的 Wrist Pitch / Roll / Yaw 球腕校准）**：

| 关节 | 名称 | 旋转轴（局部） |
|---|---|---|
| J1 | 基座回转 | 世界 Z |
| J2 / J3 | 肩俯仰 / 肘俯仰 | 局部 Y（共面，平面臂的正常特性） |
| J4 | 腕俯仰 Wrist Pitch | 局部 **X**，垂直于肩肘轴 |
| J5 | 腕翻滚 Wrist Roll | 局部 **Z**（连杆轴） |
| J6 | 腕偏摆 Wrist Yaw | 局部 **Y**，垂直于 J5 |

腕部 J4/J5/J6 三轴**两两垂直 90°**。J5 关节点处画横销、J6 末端画两片夹爪，让这两个关节的运动可见；底座另有随 J1 转动的指针与静止地面网格作参照。轴依据 `mycobot_ros` 的 `mycobot_280m5_with_gripper_parallel.urdf`（六个 revolute joint 的 `origin rpy` 为 ±90° 交替）。连杆长度为可视化取值、腕部已收紧为 30/18/16，**非精确 DH 参数解算**，不可用于碰撞检测或轨迹规划。

> 2026-11-04 修正记录：旧版把 J2/J3/J4 都画成绕局部 Y（J4 成了「第三个肘」），J5/J6 又同轴自转，6 自由度实际退化；且 J5 横销误画在 J6 关节点。已按上表重建，并把该几何约束写成 `--selftest` 回归断言 `AXIS_OK`。

**三列布局实现**：`body` 用 grid 三列（minsize 225/380/235，weight 1/6/2）。3D 卡片独占中列；`_on_host_configure` 令 `h_pose = 宿主高度 - POSE_CHROME(80)`、`h_trend = 宿主高度 - RIGHT_CHROME(212)`，两列**各自铺满、底边对齐**；`RIGHT_CHROME` 按实测裁切像素校准（初版 182 时右列超出 22px，调到 212 后留 8px 余量）。趋势画布拉高后，`_draw_trend()` 按高度自动加密网格（5/7/9 条）、补 ±180/±90/0 刻度与「-120 帧 / 现在」时间轴，避免中间空荡。坐标卡片改 3 行 2 列以适配窄右列。各画布的**初始请求宽度刻意调小**（bar 200 / trend 220 / pose 280），否则子控件请求宽度会撑住列、让 weight 失效；绘图一律按 `winfo_width()/winfo_height()` 动态取值，所以调小请求宽度不影响显示。左列说明文字固定 `wraplength=200` —— 动态加大 wraplength 会反向撑宽左列形成棘轮，压缩 3D 主列。

**窗口自适应实现**：主区放在可滚动的 Canvas 宿主里，`_after_resize` 防抖 80 ms 后重绘并按控件真实请求高度校正。`_fit_pose()` 把当前姿态全部 3D 点（含地面网格四角）单位投影求包围盒，据此算缩放与居中，系数平滑跟随、resize 时立即贴合；画布变大后机械臂随之放大，滚轮缩放作为用户主动覆盖。顶部关节指示条在窄画布自动只显示编号，底部提示自动精简。

> 效果对比：改三列前 3D 画布约 **535×305**（16.3 万 px²）；改后 1160×900 窗口为 **527×625**（32.9 万 px²，约 2 倍），1400×1000 为 **688×625**（43 万 px²）。

**真机使用**：装好驱动、接 12V 电源、Basic 屏进 **Transponder** 按 A 出 `Atom: OK` → 选 COM 口 → 点「连接机械臂」。读数一直为 `--` 时，检查 COM 口是否被 myStudio 占用、波特率是否 115200。

**自检**（供自动化验证）：

```powershell
.\.venv\Scripts\python.exe joint_monitor.py --selftest    # 无界面：预设、3D 数学、插值
.\.venv\Scripts\python.exe joint_monitor.py --pose-test   # 3D 绘制 + 多尺寸自适应 + 无裁切断言
```

实测 2026-11-04（日志 `.wheels/align_log2.txt`，三列等高对齐后）：`py_compile` 退出码 0；`PRESET_OK x4`、`LERP_OK`、`AXIS_OK wrist_orthogonal=True cross_bar_on_J5=True`、`POSE3D_OK segments=6 joints=6`、`SELFTEST_OK`；`--pose-test` 输出 `TK_OK POSE_DRAW_OK`、`FIT_OK cases=54 sizes=6 all_points_inside=True`、`SCROLL_OK`、`VERTICAL_OK distinct_heights=[380, 480, 625]`、`CLIP_OK no_overflow cases=5 worst_f3=-8 worst_tip=-13`、`TOOLBAR_OK single_row cases=5 min_slack=24`、`POSE_COLUMN_OK min_height=380 max_area=430000px2`、`ALIGN_OK cases=4 worst_gap=8px`。1160×900 下三列宽 `260/553/307`、3D 画布 `527×625`、趋势画布 `281×493`；1400×1000 下 `688×625` / `334×493`。同一日志 `AXIS_CHECK` 段复核 J3-J4 / J4-J5 / J5-J6 均 **90.0°**、J2-J3 0.0°、横销距 J5 关节 0.0。全部退出码 0。
