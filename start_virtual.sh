#!/bin/bash
# M0609 가상 제어기 전용. 기존 컨테이너나 ROS 프로세스를 정리하지 않는다.
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p logs
stamp=$(date +%Y%m%d_%H%M%S)
# Ctrl+C로 ros2 launch가 닫히는 동안 종료 로그와 컨테이너 정리 경로를 유지한다.
exec > >(tee -i -a "logs/virtual_arm_${stamp}.log") 2>&1
echo "$(date --iso-8601=seconds) START virtual M0609 localhost:15345 ROS_DOMAIN_ID=182 /shaper_sim RViz=${SHAPER_RVIZ:-true}"
finish_virtual() {
    status=$?
    if [[ -n "$container" ]]; then docker stop -t 5 "$container" || true; fi
    echo "$(date --iso-8601=seconds) END status=$status"
}
container=""
trap finish_virtual EXIT
trap 'exit 130' INT
source ../ws_dsr/install/setup.bash
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE CYCLONEDDS_URI
export ROS_DOMAIN_ID=182 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$PWD/logs/ros2-virtual" PYTHONDONTWRITEBYTECODE=1
container=$(docker run --pull=never --rm -dit --name input_shaper_m0609 -e ROBOT_MODEL=M0609 \
    -p 127.0.0.1:15345:12345 doosanrobot/dsr_emulator:3.0.1)
echo "virtual container $container"
ros2 launch "$PWD/src/simulation/m0609.launch.py"
