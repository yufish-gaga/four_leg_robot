# AGENTS.md - Agent Coding Rules (ROS2 + Isaac Sim)
> 本文件为AI编码强制约束，所有代码新增、修改、重构必须遵守。

## 1. 工程目录 & ROS2 包范式
1. 遵循标准 ROS2 package 结构，**不自定义非常规包目录**。
   - `package.xml` / `setup.py` / `CMakeLists.txt` 必须放在包根目录
   - Python源码：`src/`；节点入口：保留 `main()` 函数；launch文件放在 `launch/`
   - 消息/服务接口定义放 `msg/` / `srv/`；参数yaml放 `config/`；urdf/sdf模型放 `urdf/`
2. Isaac Sim 仿真资源单独隔离：
   - 仿真场景、USD、材质、资产：`isaac_assets/`（放在包内或顶层工程目录，二选一，统一方案）
   - Isaac Sim 脚本、仿真控制器、场景加载代码：`isaac_sim/`
3. 分层职责
   - ROS2 Node：负责话题/服务通信、参数管理、状态发布；**不写重型仿真循环**
   - Isaac Sim 脚本：物理仿真、渲染、USD场景管理、刚体/传感器采集；**尽量不要直接发布ROS话题，通过桥接层**
   - Bridge层：`ros_bridge`，隔离ROS2和Isaac Sim，**禁止在Isaac主循环里直接调用rclpy**
4. 禁止跨模块乱依赖：
   - ROS2业务节点不能直接import Isaac Sim 仿真内核代码
   - Isaac Sim脚本不能直接创建rclpy节点；通信统一走ROS Bridge

## 2. 语言规范（C++ / Python 混合）
1. Python（ROS2节点、Isaac脚本）
   - 单文件上限300行，单个函数不超过50行，超长必须拆分
   - 类型注解必须写；禁止裸`any`，用`typing`类型定义
   - 异步/回调异常必须捕获，**禁止空catch吞异常**，输出rcl日志
   - 命名：蛇形命名 `snake_case`；常量全大写 `UPPER_CASE`；类大驼峰 `PascalCase`
2. C++（ROS2高性能节点）
   - 遵循 ROS2 C++ 编码规范，使用 rclcpp 标准接口
   - 资源管理：Node、Publisher、Subscription 生命周期严格管理，避免内存泄漏
   - 回调函数轻量化，耗时计算丢进独立线程池，回调里不做阻塞操作
3. 导入/头文件排序
   Python：内置包 → 第三方(isaacsim/numpy) → rclpy → 项目内部模块
   C++：系统头文件 → rclcpp → 其他库 → 项目头文件

## 3. ROS2 强制约束
1. Node 初始化：使用生命周期节点优先（`LifecycleNode`），复杂状态机必须用生命周期。
2. 参数：所有可调参数写在 `config/*.yaml`，代码禁止硬编码参数值。
3. 话题/服务命名：遵循ROS2命名规范，使用命名空间，避免全局硬编码topic名称。
4. 消息定义：自定义msg/srv单独放到专用interface包，业务包不要混放消息定义。
5. Launch文件：使用Python launch，不写废弃xml launch；启动逻辑保持简洁，业务逻辑不写在launch里。
6. 日志：统一使用 `self.get_logger()`，禁止print作为生产日志。
7. 节点不要阻塞主线程；长时间运算放到独立线程/执行器。

## 4. Gazebo 仿真约束
1. 所有测试必须在gazebo中进行

## 5. 开发 & 测试规则
1. 改动原则：小步增量，禁止一次性大范围重构。重构前输出改动清单。
2. 新增节点：先定义topic/参数/接口，再实现逻辑，补充launch配置。
3. 单元测试：新增ROS2节点补充pytest/gtest单元测试；仿真脚本补充简易场景测试。
4. 每次写入代码需要附带中文注释
5. 每次修改后，优先检查：`colcon build` 编译通过，无警告；launch能正常拉起节点。

## 6. 红线禁止项
- ❌ 禁止硬编码：IP、文件绝对路径、机器人参数、密钥
- ❌ 禁止ROS回调中执行长时间阻塞、大循环仿真计算
- ❌ 禁止提交大二进制USD/纹理模型到git
- ❌ 禁止混用ROS1 API，只能使用ROS2 humble/jazzy对应API
- ❌ 禁止注释僵尸代码，无用代码直接删除

## 7. 输出规范
每次编码完成输出：
1. 修改/新增文件清单
2. 简要实现说明
3. 验证方式：colcon build命令、launch命令、仿真启动指令
4. 已知风险/待验证点
