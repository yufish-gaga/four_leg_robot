#!/usr/bin/env bash
# 用 source 加载；仿真和查询终端共用这一份环境，避免手工设置不一致。
go1_env_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
go1_workspace="$(cd -- "$go1_env_dir/../.." && pwd)"
source "$go1_workspace/install/setup.bash"
export ROS_DOMAIN_ID=199 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GAZEBO_MASTER_URI=http://127.0.0.1:11351 GAZEBO_MODEL_DATABASE_URI=
export FASTRTPS_DEFAULT_PROFILES_FILE="$go1_env_dir/fastdds_udp.xml"
# 防止终端已有的发现服务器或额外 XML 配置改变本次本机诊断环境。
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTDDS_ENVIRONMENT_FILE
unset RMW_FASTRTPS_USE_QOS_FROM_XML
export SKIP_DEFAULT_XML=0
# 软件渲染默认可占用全部 CPU；与图形对照一致，限制 llvmpipe 渲染线程。
export LP_NUM_THREADS=2
unset go1_env_dir go1_workspace
