项目现状与 ROS2 入门说明
=======================

检查日期：2026-10-23（中国标准时间）。仓库：<https://github.com/yufish-gaga/four_leg_robot>。
本次检查版本：`main`，提交 `3d5385819a5fea4251bc4e226b740aeb313e7870`，提交说明 `init`，时间为 2026-10-21 21:53:22 +0800。

**目前结论**

项目已经包含 Go1 四足机器人的多地形运动控制实现，以及仿真启动和验收工具。当前主要任务是恢复可复现的运行环境、确认已有实现的实际表现，然后围绕具体需求继续开发。

本机 ROS2 Humble 本体和基本通信可用，但该项目的运行环境尚未准备齐全。完整构建首先因缺少 `controller_interface` 失败，Gazebo Classic 也未安装。本次没有运行机器人站立、行走或多地形仿真，不能将 README 的历史成绩当作本机复现结果。

**已经完成的检查**

| 项目 | 本次结果 |
| --- | --- |
| Git 克隆 | 成功；仓库位于本文件上一层的 `four_leg_robot/` |
| 仓库改动 | 没有修改受 Git 跟踪的文件 |
| 工程规模 | 125 个受跟踪文件；3 个 ROS2 package |
| 系统 | Ubuntu 22.04.5 LTS，x86_64 |
| ROS2 | `/opt/ros/humble`；`ros2`、`rclpy`、`colcon` 可用 |
| 节点通信 | 官方 `demo_nodes_cpp` 的 talker 和 listener 独立进程成功收发 6 条消息，随后正常停止 |
| 显示环境 | 检测到 Wayland 会话、`DISPLAY=:0`，XWayland 主显示器 1920×1200；Gazebo 窗口尚未实际验证 |
| 官方模型资产 | 9/9 个清单条目大小和 Git blob SHA1 校验一致；含已下载的 7 个 DAE 网格，网格约 69 MiB |
| Python 语法 | 87 个源码、启动和工具文件通过 AST 解析；这不代表导入、算法或仿真测试通过 |
| `colcon build --symlink-install` | 失败：`go1_standing_controller` 找不到 `controller_interface` |
| 仿真测试 | 未执行；缺少仿真及控制依赖 |

`ros2 doctor --report` 可以完成报告，但提示 TopicReport 和 QoSCompatibilityReport 调用失败；因此它不能作为全部检查通过的证据。本次另外用实际发布和订阅验证了节点通信。

**三个 ROS2 包分别负责什么**

```text
four_leg_robot/
├── README.md                      启动说明、功能说明和历史成绩
├── plan.md                        十阶段计划及后续优化记录
├── AGENT.md                       编码规范，部分内容仍沿用 Isaac Sim
├── src/
│   ├── go1_description/           Go1 模型资源包
│   │   ├── urdf/go1.urdf          机器人结构、惯量、碰撞体、关节及限位
│   │   ├── meshes/                外观网格，按固定上游版本下载
│   │   └── upstream_manifest.json 资源版本、尺寸和哈希
│   ├── go1_gazebo/                Python 仿真接入、控制规划及验收
│   │   ├── launch/                组合启动各个程序
│   │   ├── config/                控制、地形和验收配置
│   │   ├── urdf/                  仿真世界 SDF
│   │   ├── src/go1_gazebo/         节点、运动学、步态和控制算法
│   │   └── test/                  已有自动化测试
│   └── go1_standing_controller/   C++ ros2_control 控制器插件
│       ├── src/                   关节 PD、力矩限幅和看门狗
│       ├── include/               PD 及限幅等计算函数
│       └── test/                  已有 gtest
└── tools/                         批量试验、结果审计、统计、绘图和录屏
```

模型具有 12 个可驱动旋转关节，即每腿 3 个关节；URDF 还含固定关节，用于连接足端、传感器等部件。`FR/FL/RR/RL` 分别表示右前、左前、右后、左后。

**ROS2 在这个项目里具体做什么**

ROS2 提供节点通信、接口、参数和工具。Gazebo 负责机器人与地面的物理仿真和图形显示。运动学、步态规划和反馈控制由项目代码实现；安装 ROS2 不会自动获得这些机器人能力。

| 概念 | 含义 | 本项目中的实例 |
| --- | --- | --- |
| Workspace，工作空间 | 组织多个包及其构建结果的目录 | 仓库根目录；构建后出现 `build/`、`install/`、`log/` |
| Package，功能包 | 声明依赖、组织代码和安装资源的单元 | 上述三个包；`package.xml` 是包的说明及依赖清单 |
| Node，节点 | 参与 ROS2 通信、执行一定职责的软件实体 | `standing`、`locomotion`、`classic_bridge` |
| Topic，话题 | 持续发布或订阅的数据通道 | `/go1/cmd_vel`、`/go1/joint_states`、`/go1/imu` |
| Message，消息 | 通道上传输的数据结构 | `Twist`、`JointState`、`Imu` |
| Service，服务 | 一次请求、一次应答的操作 | `/go1/walk/select_trot`、`/go1/stand/reset` |
| Action，动作 | 支持反馈、结果和取消的长时任务接口 | 位置控制模式的 `follow_joint_trajectory` |
| Launch，启动文件 | 组合启动节点、仿真和控制器 | `standing.launch.py`、`locomotion.launch.py` |
| Lifecycle，生命周期 | 管理节点配置、激活和停止等状态 | `StandingNode` 使用 `LifecycleNode`，行走节点继承其保护链 |
| URDF / SDF | 分别描述机器人结构和仿真场景等信息 | `go1.urdf`、`flat_classic.sdf` |
| ros2_control | 组织控制器和硬件/仿真接口的框架 | C++ 插件向仿真关节写入力矩 |

节点可以在同一个进程、不同进程或不同机器间通信；持续传感器数据适合通过话题发布。参见 [ROS2 官方节点概念源码](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Basic/About-Nodes.rst) 和 [话题概念源码](https://raw.githubusercontent.com/ros2/ros2_documentation/humble/source/Concepts/Basic/About-Topics.rst)。

这里的 YAML 有两种用途：一部分由 ROS2 参数机制加载，另一部分由项目 Python 代码自行读取。不能假定所有 YAML 字段都可以用 `ros2 param set` 在线修改。

**控制链如何工作**

```text
速度命令 /go1/cmd_vel
    ↓
Python 生命周期节点：站立 / 平地 / 斜坡 / 台阶 / 组合路线
    ↓
步态相位、摆腿与支撑切换、机身参考、足端轨迹
    ↓
逆运动学生成关节目标；反馈控制生成支撑前馈力矩
    ↓ 约 200 Hz 的目标更新配置
C++ ros2_control 插件：关节 PD + 力矩限幅 + 变化率限制 + 指令超时保护
    ↓ 1 kHz 的更新配置
Gazebo Classic / DART：模拟关节、机身与地面接触
    ↓
关节状态、IMU、足端接触、仿真里程计 → 回到控制节点
```

这些频率来自配置，尚未在本机测量实际运行频率。控制器管理器负责读取状态、更新控制器和写入接口，参见 [ros2_control Humble 官方文档](https://control.ros.org/humble/doc/ros2_control/controller_manager/doc/userdoc.html)。

单腿运动学可以先这样理解：正运动学回答“给定三个关节角，脚在哪里”；逆运动学回答“想把脚放到某处，三个关节应该转到多少”。步态规划决定各条腿何时抬起、往哪里落脚；底层 PD 再根据目标和实际角度的误差计算力矩。

底层 `joint_effort_controller/commands` 使用 `Float64MultiArray`，不是单纯的十二个力矩：站立协议为“启用标志 + 12 个目标角 + 12 个前馈力矩”，行走再追加 12 个目标角速度。手工控制时应优先使用速度话题和步态服务。

**代码已有的能力，以及证据范围**

| 模块 | 代码已有内容 | 当前配置或 README 描述 |
| --- | --- | --- |
| 模型与驱动 | 官方模型适配、位置/力矩接口、IMU 和接触反馈 | 12 个驱动关节 |
| 单腿轨迹 | 正逆运动学、Jacobian、平滑足端轨迹、边界检查 | 固定机身下独立检查四腿 |
| 稳定站立 | 平滑起立、机身反馈、保护及复位、指令看门狗 | 站立高度 0.32 m，起立插值 3 s |
| 平地运动 | 爬行、对角步态、启停和指令超时减速 | 最大纵向速度配置 0.4 m/s；默认先用低速爬行 |
| 斜坡 | 已知坡面上的姿态与落脚调整 | 组合配置 18°、坡面速度 0.16 m/s |
| 台阶 | 支撑调整、踏面选择及逐腿爬行 | 6 级，每级 3 cm 高、30 cm 深；速度 0.032 m/s |
| 组合路线 | 单机器人及单目标生成器完成地形交接 | 平地→坡面→平台→台阶→终点停稳 |
| 结果工具 | 数据采集、通过判定、失败记录、独立审计和录屏 | 已有完整的复现入口 |

README 声称当前四场景及审计 4/4 通过、完整任务约 127.67 s。本次只确认相应代码和配置存在，尚未复现这些性能结果。组合路线交接保留站稳等待，“连续任务”不能理解为全程不停步。

当前范围是已知几何、固定路线的仿真运动。控制器使用仿真里程计/真值反馈；没有据此证明真实机器人的定位、视觉感知或复杂环境通过能力。速度输入目前仅支持 `linear.x`，其他 `Twist` 分量会被拒绝；负速度虽被接口接受，README 未给出后退行走验收结论。侧移、转向、未知地形、下坡下阶、SLAM 和实机部署均不能视为已完成。

**需要优先处理的项目问题**

1. 复现资料未上传：`.gitignore` 忽略整个 `/docs/`，README 和计划引用的 28 个不同本地目标不存在，其中包含安装说明、阶段报告、原始汇总和录像。后续应补充必要文档和可追溯验收数据。
2. 本机依赖不齐：缺少 Gazebo Classic、`controller_interface`、`realtime_tools`、controller manager、关节控制器及多项桥接/消息包。构建日志中的第一个失败是依赖缺失，尚不能判断补齐后源码能否完整编译。
3. 迁移痕迹尚未统一：当前 `simulation.yaml` 选择 Classic，部分注释和早期计划仍提 Fortress，`AGENT.md` 标题及规范还涉及 Isaac Sim。判断当前后端应以实际配置和启动分支为准。
4. 两代 Gazebo 依赖仍有耦合：Classic 的桥接层及接触适配模块仍直接导入 `ros_gz_interfaces`，包清单也保留 Fortress 相关依赖。因此只安装 Classic 本体不足以运行当前代码。
5. 新版本可靠性仍需实测：当前 `motion_progression.yaml` 的 repetitions 为 1；README 也明确最新一轮未做每场景 20 次重复。不能把旧版本的大量重复结果直接用于当前版本。

Gazebo Classic 已于 2025 年 1 月结束生命周期，见 [Gazebo 官方说明](https://classic.gazebosim.org/)。这影响后续维护和迁移安排；本次复现仍按仓库当前后端进行，避免同时改变算法与仿真环境。

**如何在本机继续启动**

已准备同目录下的 `prepare_and_launch.sh`。请在电脑普通桌面终端执行：

```bash
bash "/home/hxy/Documents/Codex/2026-10-23/ros2-ros2-ros2/outputs/prepare_and_launch.sh"
```

它会刷新软件源，调用 apt 安装匹配 Humble 的依赖，校验网格，构建三个包，再打开 `standing.launch.py` 的 Gazebo 窗口。apt 会显示实际安装清单并请求确认；需要管理员密码时，只在自己的终端输入。

安装模拟显示新增 326 个软件包、升级 0 个、卸载 0 个；这只是当前软件源缓存下的预览，实际安装以 apt 显示为准。脚本本身已通过 Bash 语法检查，但安装、完整构建和图形启动尚未执行成功。脚本不会自动运行行走或多地形验收。

当前 Codex 命令环境启用了 `no new privileges`，执行 `sudo` 无法提权，所以系统安装步骤需要从普通终端完成。用户已经同意补齐依赖，本处需要的是终端执行能力。

依赖和构建完成后，正常关闭站立场景，再按顺序验证：

```bash
# 每个新终端都加载相同工作空间和通信域。
cd /home/hxy/Documents/Codex/2026-10-23/ros2-ros2-ros2/four_leg_robot
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=188 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://localhost:11345 GAZEBO_MODEL_DATABASE_URI=

# 在无其他同端口仿真实例时，运行站立验收，完成后自动关闭。
ros2 launch go1_gazebo standing_check.launch.py output_dir:=../outputs/standing_check_01

# 站立验收结束后，运行平地完整启停验收。
ros2 launch go1_gazebo locomotion_check.launch.py output_dir:=../outputs/locomotion_check_01

# 前两项通过后，再检查完整组合路线。
ros2 launch go1_gazebo combined_check.launch.py output_dir:=../outputs/combined_check_01
```

每次复验使用新的结果目录。结果要读取 `results.json` 里的 `passed` 和各项指标，不能只看启动进程是否返回零。

**适合你的学习顺序**

第一步，围绕站立仿真认识节点、话题和消息。运行后用下面的命令把“代码中的接口”和“正在运行的机器人”对应起来：

```bash
ros2 node list
ros2 topic list
ros2 topic info /go1/joint_states
ros2 topic echo /go1/joint_states --once
ros2 topic echo /go1/imu --once
ros2 interface show sensor_msgs/msg/JointState
ros2 control list_controllers -c /go1/controller_manager
ros2 lifecycle get /go1/standing
```

第二步，阅读 `standing.launch.py`，理解一次启动如何把模型、仿真、底层控制器和目标生成节点组合起来；区分模型接入入口 `go1.launch.py` 和主动站立入口 `standing.launch.py`。

第三步，换成 `locomotion.launch.py`，先以默认低速爬行发送 `linear.x=0.02`，观察速度超时和停止行为；站稳后再学习通过服务选择对角步态。先理解消息的作用，再提高速度。

第四步，从 `kinematics.py`、`foot_trajectory.py` 到 `gait.py`，学习“关节角→脚的位置→脚的轨迹→多腿配合”。之后再进入支撑力分配、斜坡和台阶控制，每次改一个参数并比较仿真数据。

本次交付文件包括本说明、安装启动脚本、构建日志、ROS2 自检日志、发布订阅日志、依赖安装预览和检查事实 JSON。仓库业务代码保持原样。
