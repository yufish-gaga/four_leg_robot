# Go1 · ROS 2 Humble + Gazebo Classic 11

基于官方 Go1 URDF，提供 12 关节位置/力矩驱动、IMU、四足接触、自由机身站立与平地步态控制。阶段 1、2 的接入结果见 [阶段 2 报告](docs/stage2_report.md)；单腿正逆运动学与足端轨迹见 [阶段 3 报告](docs/stage3_report.md)。

当前默认使用 Gazebo Classic 11：`gzserver` 执行 DART 物理，`gzclient` 显示传统 Gazebo 窗口。图形窗口只在 X11 主屏显示，自动验收默认无图形；使用官方 Go1 DAE 网格。迁移结果与限制见 [Classic 迁移记录](docs/gazebo_classic.md)。`tools/plot_delivery.py --video` 生成的遥测重绘只用于分析。

迁移前的 [第三轮优化](docs/motion_round3.md) 沿用 MIT Cheetah 的连续机身/落脚参考，消除重复稳定等待并修复起脚首帧目标跳变，在 Fortress 上选定 0.032 m/s。这些算法改进继续保留；旧版速度、统计和 [录像](docs/motion_round3_stairs.mp4) 属于 Fortress 历史结果，不能作为 Classic 的验收结论。Classic 采用重新标定的保守速度，详见迁移记录。阶段十压缩包同样是历史版本。

2026-10-21 [第七轮连续地形适配](docs/motion_round7.md) 已完成：平地/平台最高 **0.4 m/s**，18°坡 **0.16 m/s**，六级 3 cm 台阶 **0.032 m/s**。自动完成坡前减速、四足稳定交接、爬阶及出阶恢复对角步态。组合沿用坡面节奏，按原到速时间推导加减速；三足支撑约束可实现的姿态力矩，防止负法向力裁零后卸载支撑足。原增益、输出限幅及验收门限保持。

同一完整任务从 **162.12 s 缩至 127.67 s，减少约 21.3%**；坡面实际均速约 0.159 m/s，坡顶短平台约 0.312 m/s。最终四场景运动及独立审计 **4/4**，主屏完整实际录像 **23 项及独立审计通过**。这是分地形速度包络，台阶没有提速，短终点平台峰值还会按剩余距离下降；不代表全地形恒定 0.4 m/s。

[完整原速连续路线录像](docs/motion_round7_terrain.mp4) · [实现、参数依据、修改清单与复现](docs/motion_round7.md)。本轮三次交接足端参考跳变量均为零，仍保留四足站稳等待；未做实机、随机地形或每场景 20 次重复。

[第六轮平地提速](docs/motion_round6.md) 的独立平地五米 12.7 s、连续 10 米和 [原速短片](docs/motion_round6_flat.mp4) 保留作历史对照。更早结果见 [第五轮 18°报告](docs/motion_round5.md)、[第四轮报告](docs/motion_round4.md) 与 [Classic 迁移报告](docs/gazebo_classic.md)，历史版本不作为当前验收证据。

## 构建与启动

在工程根目录打开终端，使用干净的系统 Python 环境：

```bash
# 避免 Conda、OpenVINO 和用户 site-packages 干扰 Humble。
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin PYTHONNOUSERSITE=1 \
  DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}" \
  /bin/bash --noprofile --norc
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://localhost:11345
export GAZEBO_MODEL_DATABASE_URI=

# 网格被 Git 忽略；缺少时按固定 commit 清单下载并验证。
python3 src/go1_gazebo/src/go1_gazebo/fetch_meshes.py --directory src/go1_description
colcon build --symlink-install
source install/setup.bash

# 默认传统 Gazebo 窗口、自由机身，出生姿态由配置给出。
ros2 launch go1_gazebo go1.launch.py
```

直接启动默认显示传统 Gazebo 窗口，`gui:=false` 可只运行服务端。窗口位置由 `xrandr --listmonitors` 的主屏动态确定，尺寸来自 `simulation.yaml`，不改用户全局 `~/.gazebo/gui.ini`。客户端等待模型生成后再启动，默认使用硬件渲染；需要回退时可在 `simulation.yaml` 设置 `classic.gui.software_rendering: true`。该选项仅作用于客户端。Ctrl-C 停止仿真。旧版 193 次重复及 [图形修复记录](docs/gazebo_visual_fix.md) 均属于 Fortress。

`src/go1_description` 存放固定版本的官方资产及 BSD 许可证；`src/go1_gazebo` 隔离模型适配、启动、桥接和验收工具。所有可调参数在 `config/`，Classic 平地物理参数在 `urdf/flat_classic.sdf`。

## 验收复现

每个新终端都使用上面的隔离环境和相同通信域，再 `source install/setup.bash`。同一 Classic master 只运行一个测试实例；并发时 ROS 域与 master 端口都须隔离。下文阶段报告描述各阶段历史基线，当前迁移验收以 Classic 记录为准。

```bash
# 按项目要求，在 Gazebo 场景内执行模型和运动检查。
ros2 run go1_gazebo check_model --output model_audit.json

# 终端一：悬挂机身，仅用于关节隔离测试。
ros2 launch go1_gazebo go1.launch.py fixture:=true
# 终端二：12 个关节、48 个方向与近限位目标，约 1 分钟。
ros2 run go1_gazebo check_drives --output drive_results.json
```

停止悬挂场景后，测试自由机身。建议先运行采集器，再在另一个终端立即启动模型，覆盖出生落地过程：

```bash
# 终端一：等待模型，采集时间和阈值来自 simulation.yaml。
ros2 run go1_gazebo check_drop --output drop_results.json
# 终端二：不传 fixture，启用自碰撞的自由机身。
ros2 launch go1_gazebo go1.launch.py
```

查询与命令接口：

```bash
ros2 control list_controllers -c /go1/controller_manager
ros2 control list_hardware_interfaces -c /go1/controller_manager
ros2 topic echo /go1/joint_states --once
ros2 topic echo /go1/imu --once
ros2 topic echo /go1/contacts/FR --once
```

轨迹入口是 `/go1/joint_trajectory_controller/follow_joint_trajectory` 动作或同名前缀下的 `joint_trajectory` 话题。完整目标使用 [关节映射表](docs/go1_joint_mapping.md) 的 12 关节顺序；验收工具在发布前检查官方限位、有限数值和映射完整性。

## 单腿运动学与足端轨迹（阶段 3）

使用相同的隔离终端，改用独立测试域；停止同一分区中已在运行的仿真后执行：

```bash
# 自动固定机身、依次测试四条腿，完成后自动关闭测试场景。
export ROS_DOMAIN_ID=189 IGN_PARTITION=go1_stage3
ros2 launch go1_gazebo leg_trajectory.launch.py output_dir:=stage3_results
```

结果以 `stage3_results/results.json` 的 `passed`、四条腿的逐项检查和 CSV 为准。采集器或控制器异常会记录错误并停止本次场景。只演示一条腿时，也可以分两个终端手动运行：

```bash
# 终端一：悬挂模型。
ros2 launch go1_gazebo go1.launch.py fixture:=true
# 终端二：省略 --leg 时测试全部四条腿。
ros2 run go1_gazebo check_foot_trajectory --leg FR --output stage3_results
```

`kinematics.py` 从官方 URDF 提取关节轴、髋偏移、腿长和限位，提供解析正解、带参考角的逆解、Jacobian 与微分映射。局部坐标原点在髋关节，轴向与机身一致；输出位置为足端球心，不是足底最低点。

`config/foot_trajectory.yaml` 配置抬脚高度、前摆和横向幅值、分段时长、循环次数及验收阈值。默认抬脚 4 cm、前摆 6 cm、向外侧移 1 cm，每腿运行两次 2.8 秒的“抬脚 → 前摆 → 落脚 → 回位”闭合轨迹。采用五次时间插值，段间速度和加速度均连续；发布前预检所有采样目标，拒绝不可达、越界、奇异、超速或分支跳变的计划。

每次只改变一条腿，另外九个关节保持初始姿态。验收用 Gazebo 独立连杆真值比较足端跟踪，并与关节状态正解交叉核对。固定机身和空中回位只用于本阶段验收，不代表自由机身站立、承重摆腿或行走。

## 阶段边界

阶段 2 使用 gz_ros2_control 的位置接口：插件将位置误差转换成关节速度，ROS 节点不再叠加 PD。URDF 的 effort 规格已保留，但这一位置伺服基线没有实现扭矩饱和、电机动力学或机身姿态反馈；它不等于阶段 4 的自由机身稳定站立控制器。

接触消息提供碰撞实体和接触位置，当前 Fortress / DART 不填充深度、法向和接触力字段。穿透验收改用时间对齐的足端真值球几何，阶段 2、3 的真值仅供验收；阶段 4 的里程计反馈使用范围见下文。

## 自由机身稳定站立（阶段 4）

在上述隔离终端完成构建后执行；阶段 4 使用第三个标准 ROS 包 `go1_standing_controller` 提供 1 kHz 力矩受限 PD：

```bash
export ROS_DOMAIN_ID=190 IGN_PARTITION=go1_stage4
# 自由机身平滑起立并保持；gui:=true 可请求图形界面。
ros2 launch go1_gazebo standing.launch.py
```

机器人加载期间会自然蹲伏，控制节点取得新鲜反馈后，从当前关节姿态用 3 秒五次插值起立至 0.32 m。`standing` 是生命周期节点；200 Hz 生成 IK 关节目标与机身反馈前馈力矩，原生插件在 ros2_control 的 1 kHz 更新循环中执行唯一一套关节 PD。阶段 2、3 原有位置控制入口保持可用。

```bash
# 独立一键验收，约一分钟仿真时间；结束后自动关闭场景。
# 包含实际外力、落腹保护后复位、停止控制心跳和侧翻保护试验。
ros2 launch go1_gazebo standing_check.launch.py output_dir:=stage4_results

# 另一个相同通信域的终端可查询或手动操作：
ros2 lifecycle get /go1/standing
ros2 topic echo /go1/stand/telemetry --once
ros2 service call /go1/stand/protect std_srvs/srv/Trigger '{}'
ros2 service call /go1/stand/reset std_srvs/srv/Trigger '{}'
```

验收以 `results.json` 的 `passed` 和逐项检查为准；`telemetry.csv` 保存仿真时间、姿态、高度、接触、关节目标、状态、原生 PD 未限幅/已限幅输出。测试故意施加侧翻扰动结束，最终停在保护状态；此段不计入 30 秒站立成绩。`stand/reset` 只接受已扶正、低速且至少三足接触的姿态，可从正常落腹蹲伏重新起立，不提供侧翻自动翻身。

`config/standing.yaml` 管理机身反馈、插值和验收阈值；`config/effort_controllers.yaml` 管理关节 PD、位置边界、力矩/变化率上限和指令看门狗。正常运行请使用 `standing.launch.py`，单独设置 `go1.launch.py effort:=true` 只会加载底层插件，未收到有效目标时处于阻尼保护。

阶段 4 使用仿真里程计的高度、水平位置和速度参与反馈，IMU 提供姿态和角速度；这是已知平地的仿真控制基线。接触消息仅提供接触标志，未用于估计足底接触力。实现与验收数据见 [阶段 4 报告](docs/stage4_report.md)。

## 平地步态与完整启停（阶段 5）

使用上述隔离环境完成构建后，选择独立通信域：

```bash
export ROS_DOMAIN_ID=191 IGN_PARTITION=go1_stage5
ros2 launch go1_gazebo locomotion.launch.py
```

此入口只启动 `locomotion` 生命周期目标生成器，复用阶段四的保护/复位服务与 1 kHz 力矩 PD。起立后平滑调整至 0.29 m 的行走高度，默认选择低速爬行。每个场景只运行一个目标生成器。另一个相同环境的终端可发送速度：

```bash
# 持续发送纵向速度；本阶段其他 Twist 分量必须为零。
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.02}}'
# Ctrl-C 停止上面的速度发布后，可立即发送零速度主动减速。
ros2 topic pub --once /go1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}}'

# 等待 motion_state=standing 且实际速度低于 0.025 m/s，再选择对角步态。
ros2 service call /go1/walk/select_trot std_srvs/srv/SetBool '{data: true}'
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.4}}'
```

`linear.x` 沿起立时的机身朝向，偏航保持；第六轮对角步态速度限于 ±0.4 m/s，并以 0.48 m/s² 加减速；高速前先在站稳时选择对角步态，低速爬行仍用 0.02 m/s。未收到新速度指令超过 0.5 s 会自动减速，减速期间持续迈步，过滤速度归零且最后摆腿结束后站稳。当前验收覆盖正向直线，不包含侧移、转向及负速行走。`walk/select_trot` 的 `false` 选择爬行、`true` 选择对角步态，运动中切换会被拒绝。

`/go1/stand/telemetry` 追加 `motion_state`（standing / starting / walking / stopping）、步态、相位、指令年龄、实际速度、规划/观测接触、足端位置和关节目标速度。`mode` 继续表示底层起立/保护状态，行走状态以 `motion_state` 为准。Fortress 接触传感器离地时静默，实际触地标志依据最近 30 ms 内的地面接触事件，保留事件年龄供核对。

```bash
# 自动执行爬行、停止、对角步态前进 5 米、停止、再启动及速度指令超时刹停。
ros2 launch go1_gazebo locomotion_check.launch.py output_dir:=stage5_results
```

当前 0.4 m/s 默认验收约需一分钟仿真时间，完成后自动关闭场景。结果以 `results.json` 的 `passed` 和各项检查为准，`telemetry.csv` 保留全过程；足端接触及实际抬脚高度也参与验收。步态、落脚点、重心转移和验收阈值集中于 `config/locomotion.yaml`；`walking_controllers.yaml` 单独调整行走时的力矩响应，保持 [18,18,25] Nm 输出上限。阶段四仍使用原 `effort_controllers.yaml`。

实现范围、参数与验收证据见 [阶段 5 报告](docs/stage5_report.md)。

## 参数化地形与统一任务规则（阶段 6）

`config/terrain.yaml` 统一定义 `flat`、`slope`、`stairs`。当前默认坡面长 2 m、坡度 18°；台阶高 0.03 m、踏面深 0.30 m、六级；路线宽 1.2 m、地面与足端摩擦系数均为 0.6。坡长沿坡面测量，水平长度另存于 manifest。台阶踏面按 0.02 m 足端半径和 0.04 m 边缘余量，保留 0.18 m 可落脚区。

使用上文的干净 Humble 终端完成构建后：

```bash
export ROS_DOMAIN_ID=192 IGN_PARTITION=go1_stage6
# 仅生成冻结场景，可离线核对 world.sdf / terrain.yaml / manifest.json。
ros2 run go1_gazebo generate_terrain --scene slope --output stage6_results/generated

# 检查三种地形；每次输出必须使用新目录，避免覆盖原始结果。
ros2 launch go1_gazebo terrain_check.launch.py scene:=flat output_dir:=stage6_results/flat
ros2 launch go1_gazebo terrain_check.launch.py scene:=slope output_dir:=stage6_results/slope
ros2 launch go1_gazebo terrain_check.launch.py scene:=stairs output_dir:=stage6_results/stairs

# 真实 Go1 平地短程行走，验证起点、终点、连续 8 秒停稳与自动记录。
ros2 launch go1_gazebo terrain_task_check.launch.py output_dir:=stage6_results/task

# 持续查看场景，机器人只在坡前起点站立；默认无图形，gui:=true 可请求 GUI。
ros2 launch go1_gazebo terrain.launch.py scene:=slope monitor:=false output_dir:=stage6_results/preview

# 启动完整平地任务：另一个同域终端按阶段五接口发送速度、选择步态及停止。
ros2 launch go1_gazebo terrain.launch.py scene:=flat control:=walking output_dir:=stage6_results/full_flat
```

通过 `config:=/你的配置路径.yaml` 替换完整地形配置；生成工具使用 `--config`。场景启动前检查出生足底净空、URDF 足端半径、保守机器人包络、起终点区、踏面余量与接缝，拒绝无效尺寸。任务从起点区内站稳开始计时；终点要求位于目标区、步态已停、四足接触、速度不超过 0.025 m/s、倾斜不超过 0.12 rad、连续 8 s 漂移不超过 25 mm。跌倒按机身相对已知地形的高度与倾斜判断；越界使用扣除机器人包络及边缘余量后的路线，任务上限 240 s。

`/go1/task/status` 发布 waiting / running / passed / failed。任一终态保存 `results.json`、`telemetry.csv`，并关闭本次测试场景；启动未就绪、反馈过期、时间回退或停滞也记录失败。不要仅凭 launch 的退出码判断通过。`monitor:=false` 用于持续检查场景，不启动任务判定；`probes:=true` 仅用于地形验收，日常场景不加载探针。

验收输出还包括场景 SDF 指纹、控制 YAML 快照、Python/URDF/原生控制器指纹，碰撞验收追加 `probes.csv`。本阶段验证地形与测试条件，斜坡、台阶的通过控制仍留在阶段七、八。尺寸、规则、结果和文件清单见 [阶段 6 报告](docs/stage6_report.md)。

## 斜坡姿态与支撑适应（阶段 7）

`control:=slope` 使用独立斜坡计算核心，复用生命周期、纵向速度接口与 1 kHz 原生力矩 PD。控制器读取本次场景的冻结 manifest，按坡面调整俯仰参考、机身世界高度、落脚球心高度和各足法向摩擦约束；进入和离开坡面均连续过渡。原 `locomotion.launch.py` 平地基线保持可用。

```bash
# 使用上文的干净 Humble 环境并构建、source 后执行。
export ROS_DOMAIN_ID=193 IGN_PARTITION=go1_stage7
# 自动完成坡前起立、5° / 2 m 上坡、顶部平台停止与 8 秒停稳验收。
ros2 launch go1_gazebo slope_check.launch.py output_dir:=stage7_results/slope5

# 复制 terrain.yaml 后把 slope_angle_deg 改为 10.0，其余尺寸保持不变。
ros2 launch go1_gazebo slope_check.launch.py config:=/你的terrain10.yaml output_dir:=stage7_results/slope10

# 持续手动运行：站稳后按阶段五接口选择对角步态，再发布纵向速度。
ros2 launch go1_gazebo terrain.launch.py scene:=slope control:=slope monitor:=false output_dir:=stage7_results/manual
# 另一个同域终端：
ros2 service call /go1/walk/select_trot std_srvs/srv/SetBool '{data: true}'
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.06}}'
```

`config/slope.yaml` 管理独立步态覆盖值、适应速率和验收阈值：当前测试与上限速度 0.16 m/s、周期 0.6 s、支撑占比 0.75、抬脚 0.04 m；加速度 0.12 m/s²。其余参数继承 `locomotion.yaml`。现阶段支持沿 +X 的已知平地和最高 18° 的上坡，不接收台阶场景；坡中保护后须重新从坡前起点开始，复位服务会拒绝坡面/高平台上的平地起立请求。

`/go1/stand/telemetry` 追加 `pitch_reference`、`ground_height`、`body_reference`、`vertical_reference_velocity` 和 `support_force_reference`。最后一项是规划前馈，不是测得接触力。`duplicate_control_ticks` 记录同一仿真时刻被跳过的重复定时回调；时间倒退、真正断档和原生看门狗仍保留保护。

自动验收复用阶段六的起终点与 8 秒四足停稳规则，同时保存姿态、速度、机身净空、摆腿净空、支撑期足端位移估计及输出限幅检查。完整参数、重复测试、平地回归和文件清单见 [阶段 7 报告](docs/stage7_report.md)。


## 阶段八：连续台阶与重心转移

当前默认 3 cm × 30 cm 连续六级台阶，单腿爬行 0.032 m/s；每次起脚前检查全身 COM 投影与真实三足接触，落脚点避开棱边。沿用原生受限 PD，增加提前触地确认、踏空/踢碰保护与机身/腿部碰撞监测。

```bash
ros2 launch go1_gazebo stairs_check.launch.py output_dir:=stage8_results/three
# 手动运行：同一通信域的另一终端持续发布正向速度。
ros2 launch go1_gazebo terrain.launch.py scene:=stairs control:=stairs monitor:=false output_dir:=stage8_results/manual
ros2 topic pub -r 10 /go1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.025}}'
```

输出目录须为新目录。`config/stairs.yaml` 管理速度、重心与落脚门限；该入口拒绝对角步态和反向命令。单阶、五级配置、验证方式、原始结果和能力边界见 [阶段八报告](docs/stage8_report.md)。

## 阶段九：组合地形与自动步态过渡

当前一次运行自动完成“平地 → 2 m 的 18°坡面 → 中间平台 → 六级 3 cm 台阶 → 终点平台”。平地/坡面使用对角步态，中间平台自动减速、四足支撑确认并平滑校准参考后切换爬行；所有足端跨过末级后，站稳再恢复对角步态，终点自动停车并连续四足停稳 8 秒。全程保留同一个模型与控制器。

```bash
ros2 launch go1_gazebo combined_check.launch.py output_dir:=stage9_results/combined18six
ros2 launch go1_gazebo combined_check.launch.py config:=docs/logs/stage9/terrain10.yaml output_dir:=stage9_results/combined10
```

新结果目录不允许覆盖已有记录。模式和速度门限见 `config/combined.yaml`，组合几何见 `config/combined_terrain.yaml`；过程、结果与边界见 [阶段九报告](docs/stage9_report.md)。

## 阶段十：重复验证与交付复现

ROS/Gazebo 环境准备见 [安装说明](docs/gazebo_setup.md)。阶段十的批量进程审计、统计绘图和视频编码还需要系统 Python 的 `psutil`、`matplotlib`、`numpy`、`yaml` 及 `ffmpeg`；工具测试使用 `pytest`。Ubuntu 22.04 的安装命令如下，实际验收版本清单随交付证据保存在 `docs/logs/stage10/acceptance/frozen/dependencies.tsv`：

```bash
sudo apt-get --no-remove --no-install-recommends install \
  python3-psutil python3-matplotlib python3-numpy python3-yaml python3-pytest ffmpeg x11-utils
```

沿用上面的隔离系统 Python 终端；额外将数值库线程固定为一条，避免小矩阵计算占用过多线程。批量工具最多运行两个隔离实例，每个实例仍是单机器人、1 ms 物理步长、目标实时率 1.0。矩阵在 `src/go1_gazebo/config/delivery.yaml`。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
# 批量工具本身的四项隔离、分母与打包检查。
python3 -m pytest -q tools/test_delivery.py
# 首次调用冻结源码、实际安装代码、模型、动态库、参数和本机 deb 版本。
# 八组固定条件各 20 次；使用新的输出根目录，预计需数小时。
python3 tools/run_delivery.py --output stage10_results --group fixed
# 同一冻结版本，速度/坡度/阶高/出生位置变化各 3 次。
python3 tools/run_delivery.py --output stage10_results --group sweeps

# 全部结束后，独立复核 CSV/SDF/指纹，再生成完整分母统计。
python3 tools/audit_delivery.py stage10_results
python3 tools/summarize_delivery.py stage10_results
MPLCONFIGDIR=/tmp/go1_delivery_mpl python3 tools/plot_delivery.py stage10_results \
  --run stage10_results/fixed/combined5/01 --output docs --video
```

已经写入 `execution.json` 的试验可续接；中断留下的未完成目录会拒绝覆盖，需先审计并另选结果根目录。失败不会自动重试或从成功率分母删除。每次保存原始判定、启动日志、进程退出记录、场景及控制参数；第二轮起的 CSV 使用无损 gzip。不要把 `ros2 launch` 的退出码当作通过结论。

最终指标以 [阶段十报告](docs/stage10_report.md) 和冻结结果汇总为准。上面的 `--video` 生成 `stage10_telemetry_replay.mp4`，与真实 Gazebo 录像分开保存。已知几何和仿真里程计参与控制；没有未知地形、下坡/下阶或实机能力结论。

## Gazebo 图形仿真与真实录屏

在上面的隔离系统 Python 终端中构建并 `source install/setup.bash`，同时保留桌面 `DISPLAY`、`XAUTHORITY`、`XDG_RUNTIME_DIR`。主屏定位需要 `x11-xserver-utils`（提供 `xrandr`）；窗口录屏还需要 `ffmpeg`、`x11-utils`（提供 `xwininfo`、`xprop`）。窗口只在主屏显示，录制期间保持窗口尺寸且不要最小化。

```bash
# 官方 Go1 原网格在真实 Gazebo 内起立、行走、上坡和爬阶；全部通过后自动关闭。
python3 tools/record_gazebo.py --output gazebo_results
# 如果要在结束后检查模型和终点姿态，保留暂停的 Gazebo 窗口。
python3 tools/record_gazebo.py --output gazebo_inspect_results --keep-open

# 只需要实时查看和操作 Gazebo，不录制：
ros2 launch go1_gazebo combined_check.launch.py gui:=true auto_shutdown:=false \
  output_dir:=gazebo_live_results
```

一次只运行一个图形录制任务，输出目录必须是新目录。`gazebo.mp4` 直接采集本次进程所属的 Gazebo 窗口，包含界面、官方网格及实时物理运动，没有从 CSV 重建模型。`recording.json` 保存录屏命令、窗口标识、相机配置、视频元数据和进程记录，`results.json` 保留原来的全部 23 项路线检查。普通验收入口仍自动退出；`auto_shutdown:=false` 用于终点停稳后的图形检查。

录屏工具自动绑定近景跟随。手动 `ros2 launch` 入口可在实体树中右键 `go1` 选择 Follow，再通过鼠标调整视角。`--keep-open` 模式会在录像完成后暂停并等待；关闭该 Gazebo 窗口或按 Ctrl-C，工具会清理自己启动的全部进程。

关闭后等待录屏工具退出，再启动下一次任务，避免相同 ROS 通信域中的旧控制服务尚在收尾。
