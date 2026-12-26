source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1 TURTLEBOT3_MODEL=burger
export GAZEBO_MASTER_URI=http://127.0.0.1:11437 GAZEBO_MODEL_DATABASE_URI=''
export GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models:/usr/share/gazebo-11/models
export LAB=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
cd "$LAB"
