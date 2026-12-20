# 명령어와 데이터 흐름

수업 가이드(수업가이드.ipynb의 17~28, H·I) 흐름을 현재 Humble에 맞춰 정리. 수업은 Jazzy/Gazebo Sim/SLAM Toolbox였으므로 동일 명령이 아닐 수 있다.

## 리눅스와 ROS 환경

| 명령 | 뜻 |
|---|---|
| pwd | 현재 경로 출력 |
| ls -lh | 현재 파일과 읽기 쉬운 크기 출력 |
| cd 경로 | 폴더 이동 |
| mkdir -p 경로 | 부모 폴더까지 필요한 경우 생성 |
| git clone URL | 원격 저장소의 작업 사본 생성 |
| git pull --ff-only | 원격 갱신을 병합 커밋 없이 가져오기 |
| source /opt/ros/humble/setup.bash | 현재 Bash에 ROS2 경로·환경 설정 |
| export ROS_DOMAIN_ID=37 | 같은 DDS 도메인끼리 통신하도록 지정 |
| export TURTLEBOT3_MODEL=burger | 로봇 모델 선택 |
| source setup_env.bash | 위 설정과 Gazebo 모델 경로를 묶어서 적용 |
| echo $ROS_DISTRO | 환경 변수 값 출력 |
| cat 파일 | 파일 내용을 읽음 |
| Ctrl+C | 현재 전경 프로그램에 인터럽트 전달 |

새 터미널마다 source를 실행하는 이유는 환경변수가 다른 기존 터미널로 자동 전파되지 않기 때문이다. ROS2는 단일 중앙 master를 먼저 실행하는 구조가 아니다.

## CLI 구조

`ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py`:
- ros2: CLI 명령어
- launch: 여러 프로세스와 파라미터를 한꺼번에 설정/실행
- turtlebot3_gazebo: ROS 패키지 이름
- turtlebot3_world.launch.py: launch 파일. gzserver(물리), gzclient(GUI), robot_state_publisher(TF), spawn_entity(로봇 생성)를 구성.

`ros2 run turtlebot3_teleop teleop_keyboard`:
- run: 한 패키지의 실행 프로그램을 실행
- TurtleBot3 Teleop는 키보드 입력을 속도 명령 /cmd_vel로 발행한다.

`ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true resolution:=0.05`:
- use_sim_time:=true: launch 인자. 시간 기준을 Gazebo /clock에 맞춘다.
- resolution:=0.05: 배포하는 OccupancyGrid 셀 사이즈는 5 cm.
- Cartographer node, occupancy grid node, RViz2를 띄운다.

`rviz2 -d config/compare.rviz --ros-args -p use_sim_time:=true`:
- -d: RViz 표시 구성 파일 경로.
- --ros-args: 이후는 ROS 인자.
- -p: 노드 파라미터.

## ROS 그래프

| 명령 | 확인 내용 |
|---|---|
| ros2 node list | 실행 중 노드 이름 |
| ros2 node info /cartographer_node | 특정 노드의 송수신 목록 |
| ros2 topic list | 발견된 토픽 이름 |
| ros2 topic info /scan -v | 타입·퍼블리셔·구독자·QoS |
| ros2 interface show sensor_msgs/msg/LaserScan | 메시지의 필드 정의 |
| ros2 topic echo /scan --once --qos-reliability best_effort | 한 번의 센서 메시지 출력 |
| ros2 topic hz /scan | 한 초당 수신 메시지 수 |
| ros2 run tf2_ros tf2_echo odom base_scan | 두 좌표계 사이 변환 |
| ros2 run tf2_tools view_frames | TF 연결을 파일로 생성 (현재 폴더) |
| ros2 topic echo /map --once --field info | 지도 해상도, 너비, 높이, 원점 |

퍼블리셔는 데이터를 보내고, 구독자는 토픽의 데이터를 읽는다. ROS2가 모든 센서 데이터를 한곳에 저장하는 것은 아니다.

### 간단한 통신 연습

터미널 A, B에 공통 설정 후 각각 실행:

```bash
ros2 run demo_nodes_cpp talker
```

```bash
ros2 run demo_nodes_cpp listener
```

A의 /chatter 메시지가 B에 도착하는 것을 관찰. 각각 Ctrl+C.

## 실제 데이터의 종류

| 토픽 | 타입 및 의미 |
|---|---|
| /scan | LaserScan: angle_min, angle_increment, ranges, 유효 거리, timestamp, 센서 frame |
| /odom | Odometry: 로봇 pose와 속도 추정. 실제 위치의 참값은 아니다. |
| /tf, /tf_static | 움직이는/고정 좌표계 변환 |
| /clock | 시뮬레이션 시간 |
| /cmd_vel | Twist: linear.x(m/s), angular.z(rad/s). Humble 기본 모델 기준. |
| /map | OccupancyGrid: width, height, resolution, origin, data (행 우선 1차원) |
| /square_grid | 자체 매퍼 사각형 occupancy |
| /hex_grid | 자체 매퍼 육각형 MarkerArray 시각화 |

OccupancyGrid 값 -1은 unknown, 0~100은 점유 정보(일반적으로 0 free, 100 occupied). 우리 비교 매퍼는 -1/0/100의 3개 상태로 표시한다.

TF: map → odom → base_footprint → base_link → base_scan. map은 SLAM이 보정하는 전역 기준, odom은 연속적인 바퀴 위치 추정 기준, base_link는 로봇 기준, base_scan은 센서 기준. Gazebo 센서와 TF에서 측정 시각이 맞아야 지도에 정확한 위치로 그릴 수 있다.

## 지도 저장 및 파일 확인

```bash
mkdir -p results/baseline
ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/results/baseline/room_5cm"
cat results/baseline/room_5cm.yaml
```

-t는 입력 토픽, -f는 저장 파일 이름 접두어. PGM 이미지 단독으로는 m 단위 해상도와 지도 원점을 알 수 없어 YAML을 함께 보존한다. Map Saver는 /map 메시지를 받아 파일로 저장하지만 SLAM 자체를 실행하지 않는다.

## 자주 발생하는 문제

- ros2: command not found → source /opt/ros/humble/setup.bash
- Package not found → 설치 여부와 source 확인
- Gazebo 창 없음 → setup_env.bash 실행 여부, 터미널 로그, 모델 경로 확인. 모델 다운로드 대기 방지 설정 포함.
- /scan 없음 → Gazebo 실행 여부, pause 여부, ROS_DOMAIN_ID 동일 여부.
- RViz map 오류 → SLAM 시작 전에는 Fixed Frame=odom, 시작 후 map 가능. LaserScan은 Best Effort.
- 로봇 안 움직임 → /cmd_vel 타입과 발행/구독자 확인. Teleop 포커스 및 다른 컨트롤러 종료.
- 저장 안 됨 → /map이 실제 발행되는지 확인. 실시간 자체 매퍼는 처리된 스캔 1개 이상이어야 Ctrl+C 시 저장.

## 비교 실험의 한계

실시간 매퍼는 timestamp-matched TF와 최대 1 cm 간격 ray sampling을 사용한다. 사각형/육각형 모두 동일 입력을 쓰지만 오도메트리 오차와 이산화 오차가 포함된다. 같은 셀 면적은 같은 이웃 중심 간격을 뜻하지 않는다. MAP과 costmap은 목적과 자료형이 다르며 Grid에 대한 Navigation을 지원하려면 hex용 비용 전파·경로 계획 등이 추가로 필요하다.
