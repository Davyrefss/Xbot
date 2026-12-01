#!/usr/bin/env bash

# 如果用bash执行脚本而不是source脚本，则提示用户使用source加载脚本
# bash是直接执行脚本，source是加载脚本到当前shell环境中
# 用bash xbot_env.bash  -->  ${BASH_SOURCE[0]} 为 xbot_env.bash, $0 为 xbot_env.bash
# 用source xbot_env.bash  -->  ${BASH_SOURCE[0]} 为 xbot_env.bash, $0 为 bash
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    printf '$0:%q\n' "$0" >&2
    printf '请在当前终端加载脚本:source %q\n' "${BASH_SOURCE[0]}" >&2
    exit 1
fi

_xbot_env_dir="$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return

# 创建两个函数，分别用于加载xbot_monitor和xbot_sim的环境

xbot_monitor() {
    local setup="$_xbot_env_dir/xbot_monitor_ws/install/setup.bash"
    if [[ -r "$setup" ]]; then
        source "$setup" || return
    else
        source /opt/ros/jazzy/setup.bash || return
    fi

    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_DOMAIN_ID=77
    export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
}

xbot_sim() {
    source "$_xbot_env_dir/xbot_ws/install/setup.bash" || return

    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_DOMAIN_ID=24
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
}

xbot_rasp() {
    source "$_xbot_env_dir/rasp_ws/install/setup.bash" || return

    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_DOMAIN_ID=77
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
}
