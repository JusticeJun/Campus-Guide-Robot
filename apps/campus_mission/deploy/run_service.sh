#!/usr/bin/env bash
set -eo pipefail
app_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/ros2_ws/install/rover_navigation/share/rover_navigation/config/runtime_env.sh"
set -a
source "$HOME/.config/campus-rover/mission.env"
set +a
set -u
export PYTHONPATH="$app_root${PYTHONPATH:+:$PYTHONPATH}"
mission_map_dir="${CAMPUS_MAP_DIR:-$HOME/ros2_ws/maps/navigation_map/map_1_2_3_5_6_7_9_cleaned}"
field_log_root="${CAMPUS_FIELD_LOG_ROOT:-$HOME/ros2_ws/field_tests}"
case "${1:-}" in
  video)
    exec python3 -m campus_mission.drive_video
    ;;
  web)
    export CAMPUS_FIELD_WEB_ROOT="$field_log_root/web"
    exec python3 -m campus_mission.app --mode live --service-controls \
      --map-dir "$mission_map_dir" --host "${CAMPUS_WEB_HOST:-0.0.0.0}" \
      --port "${CAMPUS_WEB_PORT:-8080}"
    ;;
  navigation)
    hint_file="${CAMPUS_NAV_HINT_FILE:-$mission_map_dir/startup_pose.yaml}"
    resume_file="$mission_map_dir/ai_resume_pose.yaml"
    odometry="${CAMPUS_NAV_ODOMETRY:-auto}"
    # A relocation hint belongs to the new site, not the previous AI handoff.
    if [[ -n "${CAMPUS_NAV_HINT_FILE:-}" ]]; then
      resume_file="$hint_file"
      odometry="${CAMPUS_RELOCATION_ODOMETRY:-$odometry}"
    fi
    exec python3 -m rover_navigation.field_session --root "$field_log_root" -- \
      ros2 launch rover_navigation navigation.launch.py mode:=drive \
      map_dir:="$mission_map_dir" rviz:="${CAMPUS_RVIZ:-false}" \
      use_startup_pose:="${CAMPUS_USE_STARTUP_POSE:-true}" \
      startup_pose_file:="$hint_file" \
      resume_checkpoint_file:="$resume_file" \
      local_odometry:="$odometry" \
      lidar_obstacles:="${CAMPUS_LIDAR_OBSTACLES:-true}" \
      start_mavros:=true start_camera:=true start_lidar:=true
    ;;
  *) echo 'Usage: run_service.sh web|navigation|video' >&2; exit 2 ;;
esac
