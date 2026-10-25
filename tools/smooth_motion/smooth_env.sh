#!/usr/bin/env bash
# 查询终端与顺滑展示脚本使用相同的通信域、UDP 配置和 Gazebo master。
smooth_env_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$smooth_env_dir/ros2_env.sh"
export ROS_DOMAIN_ID=231 GAZEBO_MASTER_URI=http://127.0.0.1:11576
unset smooth_env_dir
