# 2026-10-25 · LS25 预览归档

本轮已结束，保留 LS25，`stable_adopted=false`。这是传统控制与参数迭代，没有强化学习策略训练。6 次无图形组合验证通过侧摆筛选；3 次图形运行均完成路线，但其中 2 次侧摆超标。楼梯相同区间约 50.78–52.57 秒。仍有计划性的左右换重心，尚不能称为稳定、全面流畅的版本。

- [当前预览状态](LS25_preview.json)、[完整侧摆分析](reports/左右晃动稳定性优化报告_20261025.md)、[参数迭代总表](reports/参数迭代报告.md)。
- `reports/`：各轮报告；`ledgers/*.json.gz`：各轮逐次台账，包含失败，无损压缩，可用 `gzip -dc` 查看。
- `iteration-evidence.tar.gz`：源码快照、矩阵、参数、请求、结果与日志按内容 SHA256 去重保存。`archive-summary.json` 记录数量、大小和校验值。
- `figures/`：当前稳定性对照与用户异常分析图；构建、246 项测试日志及已测源码指纹单独保留。

为避免大量重复文件，未上传模型网格副本、构建/安装目录、逐帧 CSV、录像和临时运行 HOME。这些原始数据继续保留本地。历史 JSON/日志保留原始机器路径作为来源记录，不代表新机器上的有效路径；历史报告中的单条证据链接在恢复归档后可查看，未打包的 CSV/录像仍仅在原电脑。

从仓库根目录验证归档，或恢复到新的目录（不会覆盖已有目录）：

```bash
python3 experiments/2026-10-25/restore_evidence.py
python3 experiments/2026-10-25/restore_evidence.py --output experiments/2026-10-25/evidence
```

构建及运行当前预览：

```bash
source /opt/ros/humble/setup.bash
python3 src/go1_gazebo/src/go1_gazebo/fetch_meshes.py --directory src/go1_description
colcon build --symlink-install
bash tools/smooth_motion/start_smooth_motion.sh combined
```

运行脚本保留原逻辑，只适配仓库路径；结束后终端等待回车，质量失败返回非零。`SMOOTH_GUI=false` 可关闭图形；`SMOOTH_NO_WAIT=1` 可关闭终端等待。结果写入忽略版本控制的 `smooth_results/`。查询终端用 `source tools/smooth_motion/smooth_env.sh`，以保持一致的 ROS 通信域与中间件。原会话启动命令也继续可用。

本次归档不启动新的优化或 Gazebo 试验，机器人参数和控制源码不变。LS25 的仿真结论来自本轮已保存的真实运行；仓库路径适配另外做 shell 语法、参数展示、归档和结果审计测试，尚未从新克隆环境完整重跑。
