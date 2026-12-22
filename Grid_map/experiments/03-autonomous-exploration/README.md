# Burger 자율 탐색과 사각·육각 격자 비교

[발표용 원본 월드·해상도별 비교 사진과 주행 영상](presentation/)

[결과 분석](analysis.md) · [오차와 출발 좌표](errors.csv) · [주행 영상과 최종 비교](captures/) · [RViz 화면](rviz/) · [Burger 확대 화면](rviz-burger.png)

파일명은 환경 번호와 회차를 밑줄로 연결했다. 예를 들어 [4_1.mp4](captures/4_1.mp4)는 선반 맵의 첫 번째 주행이다. 환경 번호는 1 TurtleBot3 World, 2 DQN Stage 2, 3 Simple Room, 4 Shelves, 5 Angled Panels, 6 Mixed Pillars 순이다.

## 영상 읽기

- 왼쪽은 RViz2에 표시한 10 cm 사각 점유 지도와 Burger 모델이다. 빨간 점은 해당 시각의 LiDAR 반사점이다. 오른쪽은 Gazebo의 같은 월드와 Burger다. 두 창을 한 화면에 띄우고 X11 화면을 직접 녹화했다.
- 실험에서 저장한 시각별 오도메트리와 누적 지도를 사용했다. 관측 사이의 위치와 방향은 보간했다. Gazebo의 파란 센서 시야는 재생 중 Gazebo가 표시한 값이다. 하단 시계는 재생용 서버의 시간이다.
- 1920×960 H.264, 30 fps 파일이다. 주행을 2.5배속으로 재생하면서 초당 15장을 녹화하고 재생 속도를 두 배로 맞췄다. 최종 속도는 5배속이다. 각 앱의 화면 갱신률은 실행 부하에 따라 달라진다.
- [rviz](rviz/)는 각 회차의 마지막 위치와 LiDAR 스캔, 10 cm 사각 지도를 RViz2에서 다시 재생해 지도 영역만 캡처한 사진이다. [screens](screens/)는 이 사진과 같은 회차의 녹화 종료 시점 Gazebo 화면을 나란히 배치했다.
- [captures](captures/)의 PNG는 같은 회차의 최종 누적 지도 네 개를 RViz2에서 각각 캡처한 비교 사진이다. 위쪽은 20 cm, 아래쪽은 10 cm이며 왼쪽은 사각, 오른쪽은 육각 격자다.

## 재생과 재계산

Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, TurtleBot3 Burger에서 실행했다. Grid_map 폴더에서 시작한다. Python 3에 NumPy, SciPy, Matplotlib, H.264 인코딩을 지원하는 OpenCV가 필요하다. 비교 그림은 Noto Sans CJK를 사용한다.

```bash
source setup_env.bash
cd experiments/03-autonomous-exploration
export OPENBLAS_NUM_THREADS=1
g++ -O3 -march=native -shared -fPIC free_cells.cpp -o trace.so
python3 measure.py
python3 comparison.py
python3 render.py
```

runs의 NPZ에는 스캔 시각과 x, y, yaw를 담은 poses, 빔별 거리 ranges와 각도 angles, 5 cm 탐색용 관측 마스크 seen과 반사점 wall이 있다. measure.py는 기존 simulate.Grid의 인덱스와 로그 오즈 갱신을 사용한다. free_cells.cpp는 각 광선이 통과한 셀을 중복 없이 수집한다. render.py는 비교용 미리보기 PNG와 MP4를 cache에 저장한다. captures에는 RViz2 캡처와 분할 화면 녹화본을 보관한다.

별도 ROS 도메인에서 RViz로 10 cm 사각 지도를 재생한다. 창을 닫으면 재생이 종료된다. 다른 실험을 실행할 때는 해당 터미널의 ROS 도메인을 확인한다.

```bash
ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 python3 view.py runs/4_1.npz
```

## 새로 주행하기

아래 명령은 선반 환경의 첫 시드로 Gazebo 서버를 시작해 별도 폴더에 기록한다. explore.py의 환경 인수는 0~5, 회차는 1~5다. 저장 파일의 환경 번호는 1부터 시작한다.

```bash
python3 explore.py 3 1 --output-dir rerun
```

python3 batch.py는 runs에 없는 조합만 최대 네 개씩 실행한다. 기존 결과가 모두 있으면 건너뛴다. 실험마다 독립 ROS 도메인과 Gazebo 포트를 사용한다. 시작 위치와 방향은 시드로 재현된다. 물리 시뮬레이터와 ROS 메시지 처리 시점에 따라 실제 경로와 결과는 달라질 수 있다.
