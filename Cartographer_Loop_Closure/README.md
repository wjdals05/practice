# Cartographer 2D 루프 폐쇄 실험

[실측 요약](STUDY_LOG.md) · [비교 그림](results/EXP1/lap_20261226_152354_20261226_152921/comparison.png) · [재방문 판정](results/EXP1/lap_20261226_152354_20261226_152921/revisit.png) · [평가표](results/EXP1/lap_20261226_152354_20261226_152921/metrics.csv)

Ubuntu 22.04.5, ROS 2 Humble, Gazebo Classic 11.10.2, Burger 2.3.8, RViz2 11.2.30, Cartographer 2.0.9004, cartographer_ros 2.0.9002 환경에서 실행했다. 환경 기록은 results/environment_final.txt에 있다. 기존 ROS 설치와 시스템 Python 3, NumPy, SciPy, Matplotlib, Pillow, PyYAML, CMake, ament_cmake, GNU time을 사용했다. 프로젝트 환경은 각 스크립트가 setup_env.bash를 읽어 적용한다. 도메인 37, 로컬 통신, Gazebo 포트 11437을 사용한다.

## 이미 측정한 결과 확인

추가 조작은 필요 없다. RViz2에서 보고 싶을 때만 터미널 1에서 다음을 실행한다.

```bash
cd "/home/wjdals/Documents/Codex/2026-12-21-github-practice-ros2-rviz2-gazebo/practice/Cartographer_Loop_Closure"
bash scripts/view lap_20261226_152354_20261226_152921
```

cd는 실험 폴더로 이동한다. view는 저장된 CSV를 읽어 RViz2를 연다. 하늘색은 Gazebo 실제 경로, 주황색은 A, 보라색은 B 최종 경로다. 녹색과 빨간색 선은 실제 위치에서 서브맵 기준점까지 연결한 재방문 제약의 GT 통과와 실패를 뜻한다. Displays의 EXP1에서 겹친 항목을 꺼서 본다. 종료할 때 창을 닫는다. 화면이 비면 Fixed Frame이 world인지, 다른 터미널에서 위 폴더로 이동한 뒤 source setup_env.bash와 ros2 topic info /lap_results를 순서대로 실행해 발행자와 구독자가 각각 1인지 확인한다.

## 같은 기록으로 처음부터 다시 계산

터미널 1에서 실행한다. Gazebo는 필요 없다. 원본 bag은 로컬 data/bags에만 있으며 Git에서 제외했다.

```bash
cd "/home/wjdals/Documents/Codex/2026-12-21-github-practice-ros2-rviz2-gazebo/practice/Cartographer_Loop_Closure"
bash scripts/check_env
bash scripts/exp1 lap_20261226_152354
```

check_env는 설치 경로와 버전을 출력한다. Cartographer 코어는 dpkg와 libcartographer.a로 확인한다. exp1은 CMake 빌드, bag 검사, 센서 추출, A와 B 실행, 지도 변환, 평가와 그림 생성을 순서대로 수행한다. 첫 줄에 새로운 결과 경로가 나온다. 정상이라면 마지막에 A_end, B_end, B_final 세 행과 각 959개 표본이 나온다. 실패하면 해당 경로의 build.log, audit, A/stderr, B/stderr 순으로 본다. 기존 결과 검산 명령은 다음과 같다.

```bash
python3 tests/check.py results/EXP1/lap_20261226_152354_20261226_152921
```

PASS가 나오면 저장한 궤적에서 직접 구한 위치 오차, 재방문 판정, bag과 설정 해시가 맞는다.

## 새 주행이 필요한 경우만

터미널 1에서 시뮬레이터를 시작하고 켜 둔다.

```bash
cd "/home/wjdals/Documents/Codex/2026-12-21-github-practice-ros2-rviz2-gazebo/practice/Cartographer_Loop_Closure"
bash scripts/sim
```

gzserver가 World A와 Burger를 띄운다. Subscribed to [/cmd_vel]과 odom 로그가 나오면 터미널 2에서 다음을 실행한다.

```bash
cd "/home/wjdals/Documents/Codex/2026-12-21-github-practice-ros2-rviz2-gazebo/practice/Cartographer_Loop_Closure"
bash scripts/record
```

record는 정적 TF 발행, 기록, 노드와 QoS 확인, 한 바퀴 자동 주행, 정지와 기록 종료를 담당한다. 처음 출력한 bag_id를 메모한다. 주행 중에는 출력이 적다. 경유점은 results/EXP1/해당ID/drive.log에 다섯 줄로 기록된다. 실패하면 해당 폴더의 nodes, qos, record.log를 확인한다. cmd_vel 구독자가 시뮬레이터와 기록기 외에 더 있다면 다른 로봇이나 노드가 연결됐는지 확인한다. 검사를 생략하지 않는다.

터미널 2가 끝나면 터미널 1에서 Ctrl+C로 Gazebo를 끈다. 터미널 2에서 아래 첫 명령의 값만 실제 새 ID로 바꾼다.

```bash
bag_id=lap_20261226_152354
bash scripts/exp1 "$bag_id"
```

첫 줄은 분석할 주행을 선택하고 다음 줄은 그 기록을 재처리한다. seed 37로 고정돼 있으므로 독립 시드 실험으로 세지 않는다.
