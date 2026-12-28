# H2 双手设备核验

**2026-12-25 18:27 PC2 实测通过。** [现场日志](../03_轨迹和日志/revo_info_20261225_182754.log)与历史硬件码、SKU、端口和固件均一致。左手原值 400 399 49 50 49 49，右手 400 400 49 49 50 50。每手各一次查询，未验证持续采样、触觉或控制。

PC2 上 2026-10-14 08:52 的 brainco_hand_server.log 记录了两只手成功绑定。2026-12-25 用户提供的实物照片和端口别名与该方案一致。历史日志不代表当前连通。

| 侧别 | 日志端口 | 当前链接 | Modbus 地址 | 硬件码 | SKU | 固件 |
|---|---|---|---|---|---|---|
| 左 | ttyUN0 | ttyACM0 | 126 | 6 | 2，中号左 | 1.0.22.U |
| 右 | ttyUN1 | ttyACM2 | 127 | 6 | 1，中号右 | 1.0.22.U |

[宇树 SDK 头文件](https://github.com/unitreerobotics/brainco_hand_service/blob/d71996b/include/stark-sdk.h#L156-L200) 将硬件码 6 定义为 Revo 2 Touch。PC2 服务使用 460800 波特率。历史日志中在 ttyUN1 尝试左手失败，之后在该口按右手地址成功。

## 只读复核

在 PC2 确认原厂服务、测试程序和其他串口程序均已停止，执行 `sudo fuser -v /dev/ttyACM0 /dev/ttyACM2` 检查占用。若显示占用，先确认已有程序用途。脚本自身以普通用户检查，不能保证发现其他用户的进程。

在本机 ann@Ann 新终端运行以下命令。

```bash
bash ~/Data/H2_O6_Teleop/06_设备检查/revo_info.sh
```

脚本使用已知 SSH 主机密钥连接 192.168.123.162，使用 PC2 自带头文件和库在临时目录编译。仅发送设备信息和电机状态查询，每侧一次。未设置单位模式，位置按原值打印。硬件码或 SKU 不符时跳过该侧状态查询。结果保存在 h2_o6_pilot/revo_info_*.log。编译、链接及五种模拟场景已在本地验证，实际运行以 PC2 回传为准。

## 后续数据接入

- 六通道顺序按 SDK 为拇指、拇指辅助、食指、中指、无名指、小指。O6 关节表仅用于独立离线测试。
- PC2 main.cpp 先写位置和速度再读，目标周期 10 ms。默认速度初始化为 1，无首帧等待。不要用原服务或 start_all.sh 做静态读数。
- 原服务发布的 q、dq、tau_est 分别取位置、速度、电流除以 1000。tau_est 不可作为关节力矩使用。该程序没有发布指尖触觉数据。
- 本机 DDS 接收器 capture_brainco.sh 仅读取已存在的 rt/brainco/{left,right}/state；串口检查工具不会创建这些话题。

## 连续监测与日志分析

本机终端运行以下两行。第一条需要交互式 SSH 密码，第二条读取最新 CSV。运行前确认串口空闲，避免与原厂服务、单次查询或其他串口工具并发。

```bash
bash ~/Data/H2_O6_Teleop/06_设备检查/revo_live.sh
/usr/bin/python3 -B ~/Data/H2_O6_Teleop/h2_o6_pilot/revo_report.py
```

脚本在 PC2 临时编译，核验两手后每轮依次读左、右电机状态。每 50 ms 一轮，共 600 轮，终端每四帧刷新一次。仅调用设备信息和电机状态查询，无 DDS 发布，不改单位或控制模式。普通用户的 fuser 可能看不到其他用户占用。Ctrl+C 可退出本地显示，PC2 采样进程有 40 秒超时上限。

CSV 位于 03_轨迹和日志/revo_*.csv。frame 从 0 开始。left_us 和 right_us 是 PC2 单调时钟相对采样起点的读完时间，两手并非同步触发。速度和电流保留 SDK 原值，不直接解释成物理单位。未读取指尖触觉。报告可传入特定 CSV 路径。实际采样间隔不等于网络延迟或传感器内部更新周期。

异常检查包括设备类型、左右 SKU、读取失败、帧号、时间顺序、500 ms 采样间隔和首帧后 2 秒传输停滞。中断时保留已写入的帧。复测时请先确认上次采样已结束。离线自检可在 h2_o6_pilot 下运行 `/usr/bin/python3 -B test_revo_view.py`。

## 2026-12-25 18:42 静止实测

[原始 CSV](../03_轨迹和日志/revo_20261225_184214_170561.csv) · [逐通道统计](../03_轨迹和日志/静态采样报告_184214.txt) · [离线键盘预览](../04_离线验证/Revo2键盘预览.html)

帧号 0–599 连续，双手各 19.96 Hz。左、右采样间隔 P95 分别为 50.25、50.32 ms，最大 50.37、50.53 ms。右手比左手晚读完的时间差中位数为 1.57 ms，最大 1.80 ms。这是 PC2 顺序查询的时间差，不能用于推断端到端运动延迟。

十二通道在全程的静止位置与单次查询相同，速度全零，电流原值随帧波动。没有测试动态方向、实际活动范围或电流物理单位。离线页面使用此静止基线，默认选择食指，键盘增减仅作用于本地显示。使用 /usr/bin/python3 -B h2_o6_pilot/revo_preview.py 重新生成页面。

## 单指小幅运动闭环验证（阶段一 · 左右手真机均已通过）

对应文件：[revo_nudge.sh](../06_设备检查/revo_nudge.sh) · [revo_nudge.cpp](../h2_o6_pilot/revo_nudge.cpp) · [revo_nudge_view.py](../h2_o6_pilot/revo_nudge_view.py) · [test_revo_nudge.cpp](../h2_o6_pilot/test_revo_nudge.cpp) · [test_revo_nudge_view.py](../h2_o6_pilot/test_revo_nudge_view.py)

**2026-12-25 19:00–19:18 PC2 左右手真机单指闭环均已实测通过。**
- 只读预检日志：[revo_nudge_dry_20261225_190039_183214.csv](../03_轨迹和日志/revo_nudge_dry_20261225_190039_183214.csv)（10 帧，实测确认双手默认处于 `FINGER_UNIT_MODE_NORMALIZED` 且 `turbo=false`）。
- 左手食指微动日志：[revo_nudge_execute_20261225_190132_262245.csv](../03_轨迹和日志/revo_nudge_execute_20261225_190132_262245.csv)（`49 → 98 → 48`，残差 `-1`，峰值电流 `162`，其余 11 通道漂移 `0`）与中高位微动 [revo_nudge_execute_20261225_191839_054563.csv](../03_轨迹和日志/revo_nudge_execute_20261225_191839_054563.csv)（`423 → 472 → 423`）。
- 右手食指微动日志：[revo_nudge_execute_20261225_191026_464456.csv](../03_轨迹和日志/revo_nudge_execute_20261225_191026_464456.csv)（60 帧，19.96 Hz：`49 → 98 → 49`，电流范围 `-72..343`，确认 `/dev/ttyUN1` ID 127 发送链路与左手闭合方向完全对称）。
- 停机释放特性：第 50 帧下发 `stark_set_finger_speed(..., 0)` 后手指保持当前位置，静态维持电流降至 `1..3`。

### 设计与安全约束

1. **默认只读预检（`dry` 模式，0 写入调用）**：不传 `--execute` 时，仅在 PC2 校验左右手端口/硬件码/SKU、`stark_get_finger_unit_mode == NORMALIZED (0)`、`stark_get_turbo_mode_enabled == false`、10 帧（0.5 s）12 通道静止基线（抖动 `<= 5`）及计划目标边界，不调用任何 `stark_set_*` 接口。
2. **显式确认与单通道寻址（`--execute` 模式）**：必须传入 `--execute` 并在本地交互终端输入大写 `MOVE` 才会发起 SSH。仅对单个 `StarkFingerId` 调用 `stark_set_finger_position_with_speed`，其余 11 个通道全程零指令。
3. **幅度、限速与软边界**：硬限制 `10 <= |delta| <= 100`（默认 `+50`，约全行程 5%）、`100 <= speed <= 300`（默认 `150`）；目标位置限制在 `[20, 900]`（拇指与拇指辅助上限收紧至 `550` 以防碰撞掌心/食指）。
4. **3.0 秒四阶段闭环与实时急停**：`0..9` 帧静止基线（0.5 s）→ `10..29` 帧单指微动（1.0 s）→ `30..49` 帧自动回基线（1.0 s）→ `50..59` 帧 `stark_set_finger_speed(..., 0)` 停机静置（0.5 s）。运行中任一通道 `|current| > 500`、出现 `STALL`/`TURBO` 状态、非目标 11 通道漂移 `> 15` 或目标超调/反向失控，立即下发 `speed = 0` 停机并退出。

### 本机离线自检（不连接机器人）

```bash
cd ~/Data/H2_O6_Teleop/h2_o6_pilot
g++ -std=c++17 -Wall -Wextra test_revo_nudge.cpp -I../brainco_hand_service_ref/include -o /tmp/test_revo_nudge && /tmp/test_revo_nudge && rm -f /tmp/test_revo_nudge
/usr/bin/python3 -B test_revo_nudge_view.py
```

### 真机执行步骤（须经操作者明确确认后在交互终端执行）

确认灵巧手周围无遮挡、PC2 原厂 `brainco_hand_server` 及其他串口程序未运行后，先跑只读预检，再按需执行单指微动（建议先测左手食指 `+50`）：

```bash
cd ~/Data/H2_O6_Teleop
# 第一步：PC2 只读预检（默认 left + index + delta=50 + speed=150，无运动指令）
bash 06_设备检查/revo_nudge.sh

# 第二步：预检通过并确认安全后，执行单指微动闭环（提示时输入 MOVE）
bash 06_设备检查/revo_nudge.sh --execute

# 指定其他侧别/手指/幅度示例（支持短参数 -s/-f/-d/-v）
bash 06_设备检查/revo_nudge.sh -s right -f index -d 50
bash 06_设备检查/revo_nudge.sh --execute -s right -f index -d 50

# 复查历史单指测试 CSV
/usr/bin/python3 -B h2_o6_pilot/revo_nudge_view.py --report <csv路径>
```

## 键盘双手实时遥操作（阶段二 · 真机首轮实测与防浪涌升级已完成）

对应文件：[revo_keyboard.sh](../06_设备检查/revo_keyboard.sh) · [revo_teleop.cpp](../h2_o6_pilot/revo_teleop.cpp) · [revo_teleop_ui.py](../h2_o6_pilot/revo_teleop_ui.py) · [test_revo_teleop.cpp](../h2_o6_pilot/test_revo_teleop.cpp) · [test_revo_teleop_ui.py](../h2_o6_pilot/test_revo_teleop_ui.py)

**2026-12-25 19:14–19:40 完成只读演练与真机双手键盘遥操作全通道验证（阶段二已通过）**。v2 升级后实测日志 [revo_teleop_execute_20261225_193716_628486.csv](../03_轨迹和日志/revo_teleop_execute_20261225_193716_628486.csv) 连续运行 **3,280 帧（19.96 Hz）**，左右手全部 12 通道（含右手全六通道联动 `20..660`）全程**暂停帧 `0`、自动卸力帧 `0`**，跟手流畅且无浪涌误锁。早期波形排查日志保留于 [191405 dry](../03_轨迹和日志/revo_teleop_dry_20261225_191405_110649.csv)、[191446](../03_轨迹和日志/revo_teleop_execute_20261225_191446_856286.csv)、[191652](../03_轨迹和日志/revo_teleop_execute_20261225_191652_930033.csv)、[191858](../03_轨迹和日志/revo_teleop_execute_20261225_191858_000545.csv)。

### 首轮真机物理特性发现与 v2 升级（19:30）

1. **瞬态启动/制动电流规律**：Revo 2 稳态与匀速运动 99% 分位电流仅 `7..101`，但启动克服静摩擦及到位 H 桥主动反向制动时会出现**仅持续 1 帧（50 ms）的瞬态尖峰**（尤其右手拇指达 `631..1383`、食指达 `824`，下一帧即回落至 `<80`，且固件 `state` 始终为 `0/1`，无 `STALL=2`）；此外四指张开至 `<25`（如 `18..20`）会顶到机械张开止挡导致电流升至 `720..1000`（拇指/拇指辅助在 `20` 处无止挡，`max|cur|=106`）。
2. **单指与多指原子批量下发**：PC2 受控端 `revo_teleop.cpp` 先读 5 帧静止实测值对齐初始目标；每周期若单手仅 1 个通道变化则发单指指令，若 **`>=2` 个通道同时变化则合并为 1 帧 `stark_set_finger_positions_and_speeds` 批量写指令**（消除 6 包连续 RS485 突发阻塞，并在 `>=4` 指联动时自动将速度柔化至 `160`、步进斜率柔化至 `30`/帧）。
3. **软限位与持续受阻自动卸力（`STALL_RELIEF`）**：拇指/拇指辅助软限位 `[20, 550]`，食指~小指软限位调整为 `[35, 850]`（避开 `<25` 张开止挡）。滤除 1–2 帧启动/制动浪涌；仅当固件连续 3 帧（150 ms）报 `STALL=2`、或受阻堵转（`|cur|>850` 且 `|speed|<=25`）连续 6 帧（300 ms）、或极端电流（`|cur|>950`）连续 10 帧（500 ms）时，**对该单指自动下发 `speed=0` 卸力并同步目标至当前实测位置，不再锁死整手键盘控制**。
4. **一键暂停/恢复与 600 ms 断流看门狗**：按 `空格` 暂停锁定，再按 **`空格` 或 `回车` 一键同步发送 `UNLOCK` 至 PC2 恢复控制**（修复了 v1 需先空格再回车的双步解锁问题）；SSH 断开或超过 `600 ms` 无心跳仍立即下发全手 `speeds=0` 停机退出。

### 本机离线自检（不连接机器人）

```bash
cd ~/Data/H2_O6_Teleop/h2_o6_pilot
g++ -std=c++17 -Wall -Wextra test_revo_teleop.cpp -I../brainco_hand_service_ref/include -lpthread -o /tmp/test_revo_teleop && /tmp/test_revo_teleop --self-test && rm -f /tmp/test_revo_teleop
/usr/bin/python3 -B test_revo_teleop_ui.py
```

### 真机执行步骤（须经操作者明确确认后在交互终端执行）

建议先对右手食指跑一次阶段一单指微动核验右手发送链路，随后进入阶段二只读演练与真机键盘遥操作：

```bash
cd ~/Data/H2_O6_Teleop
# 1) 右手食指单指微动核验（提示时输入 MOVE）
bash 06_设备检查/revo_nudge.sh --execute -s right -f index -d 50

# 2) 阶段二只读演练（连接 PC2 实时显示 20Hz 反馈，按键仅动虚拟目标条，0 写入）
bash 06_设备检查/revo_keyboard.sh

# 3) 阶段二真机键盘双手遥操作（提示时输入 TELEOP，再输入 SSH 密码）
bash 06_设备检查/revo_keyboard.sh --execute

# 4) 复查遥操作 CSV 日志
/usr/bin/python3 -B h2_o6_pilot/revo_teleop_ui.py --report <csv路径>
```

交互键位（与离线预览一致并增加安全控制）：`1-6` 选单指（默认 `3` 食指）、`9` 选四指（食~小）、`0` 选全六通道；左手 `A` 张开 / `S` 闭合，右手 `K` 张开 / `L` 闭合；`[` / `]` 切换步长（`10`/`25`/`50`）；`R` 平滑回初始基线；`空格` 立即停机释放并锁定（`回车` 解锁）；`Q` 停机释放并保存退出。
