# H2 EDU + O6 遥操作验证

## 离线自检

`bash ~/h2_o6_pilot/offline.sh` 用 Jazzy 和本地上游 LeRobot 0.6.2，临时数据退出即清理。无需连接机器人，无 ROS 节点、控制发布或 CAN 操作。

- 根据 [宇树 H2_JointArmIndex](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/robot_control/robot_arm.py) 构造左臂 15–21、右臂 22–28 的合成数据，按肩 pitch/roll/yaw、肘、腕 roll/pitch/yaw 排列。打乱 ROS 2 JointTrajectory 关节顺序，序列化后按名字重排。名字是测试别名，待比对实际 URDF。
- 单侧先放 7 个臂关节，再放 6 个模拟手通道，双侧先左后右。30 Hz 录 30 帧，模拟反馈滞后一帧。检查回读的列名、状态、动作、时间戳。未包含相机。手通道为合成归一化值，禁止用于真机。
- check_act.py 单独使用随机图像与向量测试 ACT 前向、反向与推理。没有训练可部署模型，也未验证 Linker 的数据格式。

## Linker 工作台

[官方安装说明](https://github.com/linkerbot-org/linker-lerobot#installation)。本机 Ubuntu 24.04、Jazzy、系统 Python 3.12。系统 Node 为 18，官方目标 22。先在可访问 GitHub 的终端执行以下命令。脚本获取默认分支并显示提交，不会更新已有目录。默认分支可能包含 v0.3.0 之后的变化。

```bash
bash ~/h2_o6_pilot/fetch_linker.sh
```

新开终端，退出已有的 lerobot 环境，避免加载 ~/lerobot/src。以下为官方安装步骤，先检查主机依赖脚本的系统改动。full 包含手势依赖，需要能下载 primitive 子模块。厂商 SDK 另行安装。

```bash
cd ~/linker-lerobot
source ~/miniforge3/etc/profile.d/conda.sh
bash scripts/install_host_dependencies.sh
node -v
bash scripts/install.sh --profile full
source scripts/activate_linker.sh
linker-lerobot-check --strict --profile full --ros
bash scripts/run_mock_workbench.sh --port 8899 --data-root "$HOME/h2_o6_pilot/mock-data"
```

每步成功后继续。在 http://127.0.0.1:8899 选择 mock_right_o6，核对设备均为模拟。先试手势切换、停止、Home，再建张开、半握、释放三关键帧。录制一条成功、一条失败，回放核对手势进度和标签，导出后核对实际 state/action 列名、维度、单位及帧率。不要用模拟配置连接真机。

## 真机接入前

1. 确认 O6 左右侧、接线、驱动运行主机和已有控制程序。优先复用已有驱动的反馈，避免两个驱动同时控制。记录六通道名称、方向、单位、时间戳和反馈来源，区分指令回显与实测。
2. 确认 H2 SDK 和固件版本，仅采集状态。核对双臂顺序、URDF、腕部到手掌的 TCP 变换、关节限位。若只有宇树 DDS 接口，需要适配 Linker 的机械臂后端或 ROS 2 接口。
3. 先让遥操作输入只生成日志，在仿真里检查左右方向、松开使能、断流、限位、自碰撞。确认急停、稳定支撑和控制权后再单独规划真机测试。不要直接运行双臂控制示例或回放合成动作。

## 键盘和接口排查

运行 `bash ~/h2_o6_pilot/keyboard.sh`，依次输入 s、s、l、a、k、q，每次回车。每个输入生成一帧，写入时按 30 Hz 编号，不代表实测按键间隔。两臂固定，六个手通道同步变化。退出后只做临时数据回读，不保留数据。

在已获授权的机载开发电脑终端运行 `bash inspect_o6.sh`，或从本机通过已有 SSH 连接传入脚本。只查系统元数据。USB 串口数量不能证明设备身份。宇树 [G1 O6 服务](https://github.com/unitreerobotics/linker_hand_service/blob/main/README_zh-CN.md) 可作为排查参考，不能直接认定 H2 采用相同方案。
