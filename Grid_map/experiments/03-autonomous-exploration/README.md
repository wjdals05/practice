# Burger 자율 탐색과 사각·육각 격자 비교

[결과 분석](analysis.md) · [오차와 출발 좌표](errors.csv) · [주행 영상과 최종 비교](captures/) · [RViz 화면](rviz/) · [Burger 확대 화면](rviz-burger.png)

파일명은 환경 번호와 회차를 밑줄로 연결했다. 예를 들어 [4_1.mp4](captures/4_1.mp4)는 선반 맵의 첫 번째 주행이다. 환경 번호는 1 TurtleBot3 World, 2 DQN Stage 2, 3 Simple Room, 4 Shelves, 5 Angled Panels, 6 Mixed Pillars 순이다.

## 영상 읽기

- 왼쪽에는 Gazebo 충돌 형상의 평면도, 파란 출발점, 청록색 누적 궤적을 표시했다. 로봇은 RViz에서 캡처한 Burger를 1.55배로 확대했다. 실제 시각 사이의 위치와 각도는 선형 보간했다.
- 오른쪽은 각 시점까지 누적한 점유 지도다. 위는 20 cm, 아래는 10 cm, 왼쪽은 사각, 오른쪽은 육각이다. 흰색은 비점유, 남색은 점유, 회청색은 미확정이다. 영상의 지도는 해당 시각에 도착한 스캔으로만 갱신한다.
- 1280×720 H.264, 30 fps, 시뮬레이션 시간의 5배속이다. 최종 지도는 끝에 2초 더 표시한다. 실험 영상은 저장된 관측을 다시 그린 것이다. 별도 rviz 폴더의 PNG는 10 cm 사각 지도와 마지막 자세를 RViz2에서 재생해 캡처했다.
- 이전 시연은 지정한 39개 자세를 순서대로 설정하고 2.5 fps로 녹화해 이동이 계단처럼 보였다. 마지막 자세에 도달하면 촬영을 끝내므로 가려진 구역이 남았다.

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

runs의 NPZ에는 스캔 시각과 x, y, yaw를 담은 poses, 빔별 거리 ranges와 각도 angles, 5 cm 탐색용 관측 마스크 seen과 반사점 wall이 있다. measure.py는 기존 simulate.Grid의 인덱스와 로그 오즈 갱신을 사용한다. free_cells.cpp는 각 광선이 통과한 셀을 중복 없이 수집한다. cache는 다시 생성할 수 있으며 render.py는 누락되거나 갱신된 주행만 그린다.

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
