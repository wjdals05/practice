# Grid_map 폴더의 이 파일은 반드시 source로 실행한다.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo 'Use: source setup_env.bash' >&2
  exit 1
fi
if [[ ! -r /opt/ros/humble/setup.bash ]]; then
  echo 'ROS 2 Humble not installed: /opt/ros/humble/setup.bash' >&2
  return 1
fi
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
export TURTLEBOT3_MODEL=burger
if [[ -f /usr/share/gazebo/setup.sh ]]; then
  source /usr/share/gazebo/setup.sh
fi
# Use installed assets instead of waiting for model database downloads.
export GAZEBO_MODEL_DATABASE_URI=""
tb3_share="$(ros2 pkg prefix --share turtlebot3_gazebo)" || return 1
tb3_models="$tb3_share/models"
export GAZEBO_MODEL_PATH="$tb3_models:/usr/share/gazebo-11/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
unset tb3_models tb3_share
echo "ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID TURTLEBOT3_MODEL=$TURTLEBOT3_MODEL"
