# 01. Grid Map — ROS 2 Humble

[사각·육각 격자 실험 결과와 영상 보기](experiments/) · [분석 가이드](experiments/02-multi-map/analysis.md)

목표: ROS 2의 데이터 흐름부터 Gazebo, RViz2, SLAM 지도 저장까지 이해하고, 동일한 센서 관측을 사각형·육각형 셀에 각각 기록한다.

환경: Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, TurtleBot3 Burger. 수업 때의 Jazzy/Gazebo Sim/SLAM Toolbox와는 명령 차이가 있다. 이미 설치된 PC는 재설치하지 않는다.

## 파일 구조

```text
Grid_map/
├── README.md                    # 실습 시작점
├── install_deps.bash             # 필요한 apt 패키지 설치 (한 번)
├── setup_env.bash                # 새 터미널마다 source
├── launch/room.launch.py         # 선택: 자체 4 x 4 m 방 실행
├── worlds/simple_room.world      # 바닥, 벽, 장애물 SDF 정의
├── config/compare.rviz            # 실험 지도 RViz 설정
├── scripts/
│   ├── gazebo_grid_mapper.py     # 실시간 동일 /scan, TF → 두 격자
│   ├── simulate.py               # ROS 없이 합성 LiDAR 비교 + Grid 클래스
│   ├── replay_ros2.py            # 합성 데이터 RViz 재생
│   └── simple_escape_fixed.py    # 이전 자율주행 코드 (선택)
├── docs/COMMANDS.md              # 명령어·토픽·좌표계 설명
├── costmap_pilot/                # 별도의 정적 복도 예비 실험
└── results/                     # 실행 시 자동 생성, Git 제외
```

## 0. 저장소 준비

이미 clone 했다면 다시 clone 하지 말고 `git pull --ff-only`로 갱신한다.

```bash
cd ~/Documents/git
git clone https://github.com/wjdals05/practice.git
cd practice/Grid_map
```

모든 다음 터미널은 Grid_map 디렉터리에서 실행하는 것으로 가정. 기존에 실행한 다른 Gazebo, SLAM, 텔레옵, 실물 제어 프로그램은 먼저 종료한다. 이 실습은 시뮬레이터 전용이다.

## 1. 설치 및 환경 설정

패키지가 부족한 경우에만 (ROS Humble apt 저장소 설정은 선행 필요):

```bash
bash install_deps.bash
```

터미널을 새로 열 때마다 공통으로:

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
```

직접 환경변수를 공부하려면 `cat setup_env.bash`로 내부 명령을 읽는다. `source`로 설정한 환경은 해당 터미널 및 그 자식 프로세스에만 적용된다.

```bash
echo $ROS_DISTRO
echo $ROS_DOMAIN_ID
echo $TURTLEBOT3_MODEL
ros2 pkg prefix --share turtlebot3_gazebo
```

예상: humble / 37 / burger / 설치된 패키지 경로.

## 2. 터미널 1: Gazebo 켜기

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

이전에 봤던 육각형 외벽과 원통 장애물이 있는 공식 TurtleBot3 World다. 창이 뜰 때까지 기다린다. 맵의 외형이 육각형이어도 내부 Grid 셀은 아직 사각형인지 육각형인지 정해지지 않았다.

**선택**: 공식 환경 대신 직접 만든 단순 방을 사용하려면 위 launch를 Ctrl+C로 종료 후 아래 한 줄만 실행한다.

```bash
ros2 launch "$PWD/launch/room.launch.py"
```

이 방은 4 m × 4 m, 벽과 원형 기둥 및 블록으로 구성된다. 원본 로봇 SDF, URDF, 메시 등의 공급원은 설치된 TurtleBot3 패키지다. 시스템 패키지 및 모델 전체를 복제하지 않는다.

## 3. 터미널 2: ROS 데이터 확인

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
ros2 node list
ros2 topic list
ros2 topic info /scan -v
ros2 topic hz /scan
```

약 5 Hz가 찍히는 것을 확인한 뒤 Ctrl+C (이 명령만 종료). LiDAR 한 메시지 확인:

```bash
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic echo /odom --once
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo odom base_scan
```

TF가 계속 출력되면 Ctrl+C. Gazebo는 계속 켜 둔다.

## 4. RViz2 먼저 관찰 (선택)

별도 터미널: 공통 설정 후 `rviz2 --ros-args -p use_sim_time:=true`.
Global Options → Fixed Frame = odom. Add → LaserScan → Topic /scan, Reliability Policy = Best Effort. TF 디스플레이도 추가한다. SLAM을 시작하기 전에는 /map이 아직 없을 수 있다. 이후 이 RViz를 닫고 다음 단계의 자동 RViz를 사용한다.

## 5. 터미널 3: Cartographer SLAM 켜기

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=true resolution:=0.05
```

RViz2가 자동으로 열린다. Fixed Frame을 map으로 확인하고, Map 토픽 /map, LaserScan 토픽 /scan을 확인한다. `resolution`은 배포되는 occupancy grid의 셀 크기(m)다. SLAM 내부의 submap 해상도 자체가 바뀌는 것은 아니다.

Gazebo는 물리·센서를 계산하고, ROS2가 메시지를 전달하고, Cartographer가 자세 추정 및 지도를 만들고, RViz2가 이를 표시한다.

## 6. 터미널 4: 직접 로봇 움직이기

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
ros2 run turtlebot3_teleop teleop_keyboard
```

키보드 포커스를 해당 터미널에 둔다. w: 전진 속도 증가, x: 감소/후진 방향, a/d: 회전 속도 증감, s 또는 Space: 정지. 천천히 벽, 기둥 주위를 돌며 RViz에서 미관측 영역이 줄어드는지 확인한다. 자율주행 코드와 동시에 실행하지 않는다.

## 7. 터미널 2: 기본 지도 저장

로봇 정지 후 열려 있던 확인용 터미널에:

```bash
mkdir -p results/baseline
ros2 topic echo /map --once --field info
ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/results/baseline/room_5cm"
ls -lh results/baseline
```

room_5cm.pgm: 셀 값 이미지. room_5cm.yaml: 해상도/원점/점유 임계값. 맵은 metric occupancy map이지 topological graph가 아니다.

**오늘 최소 목표**: 여기까지 정상 완료하면 된다.

## 8. 터미널 5: 사각형·육각형 실시간 지도 (다음 실험)

동일한 LiDAR 스캔과 해당 시각의 odom→base_scan TF를 양쪽 격자에 입력한다. 비교를 로봇 출발부터 하고 싶다면 재시작해서 움직이기 전에 이 노드를 먼저 켠다.

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
python3 scripts/gazebo_grid_mapper.py --resolution 0.20 --extent 5 --output results/live_20cm --ros-args -p use_sim_time:=true
```

- resolution: 정사각형 한 변 0.20 m, 정육각형 면적도 0.04 m². hex 한 변 약 0.124 m.
- extent: odom 기준 x,y 각각 -5~5 m 범위. 범위 밖 관측은 제외.
- /square_grid: nav_msgs/msg/OccupancyGrid.
- /hex_grid: visualization_msgs/msg/MarkerArray. 내부 육각형 점유 데이터 자체는 axial (q,r) 좌표를 사용한다.

다른 터미널에서 공통 설정 후:

```bash
rviz2 -d config/compare.rviz --ros-args -p use_sim_time:=true
```

RViz에서 **Robot pose**를 켜면 RobotModel이 `/robot_description`과 TF를 사용해 실제 크기의 TurtleBot3 Burger를 표시한다. Gazebo의 robot_state_publisher가 실행 중이어야 한다.

[03 자율 탐색 실험](experiments/03-autonomous-exploration/analysis.md)에서 6개 환경의 무작위 시작 위치별 주행과 격자 오차를 비교한다.

Square cells/Hexagonal cells를 번갈아 체크 (같은 좌표에 격자가 겹친다). 필요하면 원래 Cartographer RViz를 닫아 메모리를 아낀다. 초기 TF 또는 지도 수신까지 상태 경고가 뜰 수 있다. 로봇을 천천히 조종한 뒤 정지하고 매퍼 터미널에서 Ctrl+C. 처리한 스캔이 있다면 results/live_20cm/에 PGM, YAML, CSV, NPZ, PNG가 저장된다.

**중요**: 이 노드는 odom을 사용한 점유 맵 작성기이며 별도의 SLAM 위치 추정/루프 클로저를 수행하지 않는다. Cartographer /map은 독립적인 기준 결과다. `--frame map` 옵션으로 SLAM TF를 사용할 수 있지만 이전 관측의 소급 보정은 없다. 범위, 입력 스캔, 자세, 면적을 맞춰 비교해야 한다.

## 9. (선택) 기존 자율주행 사용

먼저 Teleop에서 정지 후 Ctrl+C. 다른 /cmd_vel 발행기가 없는지 `ros2 topic info /cmd_vel -v`로 확인. 실물 로봇은 연결/실행하지 않는다.

새 터미널에서:

```bash
cd ~/Documents/git/practice/Grid_map
source setup_env.bash
python3 scripts/simple_escape_fixed.py --ros-args -p stamped_cmd:=false -p use_sim_time:=true -p autostart:=false
```

확인용 별도 터미널에서:

```bash
ros2 service call /set_driving std_srvs/srv/SetBool "{data: true}"
```

정지:

```bash
ros2 service call /set_driving std_srvs/srv/SetBool "{data: false}"
```

정지 확인 후 노드를 Ctrl+C. 이 코드는 /scan, /odom을 기반으로 장애물 회피를 수행하고 /map은 진행 상황 확인에만 사용한다. 완전한 탐사 또는 모든 영역 커버리지를 보장하지 않으며 Grid별 Navigation 성능 비교 코드가 아니다.

## 10. ROS 없이 빠른 비교 및 재생

```bash
python3 scripts/simulate.py --resolution 0.20 --output results/offline
python3 scripts/simulate.py --resolution 0.10 --output results/offline_10cm
```

합성 환경(8×6 m)에서 69개 정확한 자세와 가상 LiDAR를 사용한다. PNG, CSV, NPZ, PGM/YAML 결과 저장. 센서 노이즈나 pose 오차를 모델링하지 않는다.

공통 ROS 설정 후 (실제 Gazebo/SLAM과 분리해서):

```bash
python3 scripts/replay_ros2.py --data results/offline/mapping_data.npz
```

별도 RViz에서 Fixed Frame=map, Map=/mapping_lab/square_map, Marker=/mapping_lab/hex_map, Path=/mapping_lab/path, LaserScan=/mapping_lab/scan. 실제 로봇 제어와 관계없는 기록 재생이다.

## 11. 종료 및 다음 실험

로봇 정지 → 실시간 매퍼 Ctrl+C (저장) → SLAM/별도 RViz Ctrl+C → Gazebo Ctrl+C. 결과는 로컬 results/에 남는다. 필요한 결과만 별도 커밋한다.

Costmap 예비 비교: [costmap_pilot/README.md](costmap_pilot/README.md). 원형 로봇과 정적 복도의 비용 계산을 단순화한 실험이며 Nav2 실행 결과가 아니다. Nav2 기본 costmap은 직사각형 배열이고, 직접 만든 육각형은 그대로 nav_msgs/OccupancyGrid에 저장할 수 없다.

자세한 Linux/ROS2 명령어는 [docs/COMMANDS.md](docs/COMMANDS.md).
