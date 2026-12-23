# 점유 격자 실험 결과

| 실험 | 자료 | 확인할 질문 |
|---|---|---|
| [1. 원기둥 예비 실험](01-pilot/) | 주행 영상 4개 · 캡처 4장 · 기둥별 CSV | 실제 원기둥 경계를 셀로 표현하면 어느 부분에서 오차가 생기는가? |
| [2. 6개 환경 비교](02-multi-map/) | 시연 영상 24개 · 캡처 24장 · 측정 CSV · 월드 3개 | 장애물 배치와 셀 크기에 따라 사각·육각 격자의 순위가 달라지는가? |
| [3. Burger 자율 탐색](03-autonomous-exploration/) | 화면 녹화 30개 · 회차별 캡처 · 측정 CSV | 무작위 출발 위치에 따라 같은 격자의 오차가 얼마나 달라지는가? |
| [4. 기본 월드 격자 비교](04-turtlebot3-world/) | Gazebo 원본 · RViz2 지도 4종 · [5회 분석](04-turtlebot3-world/analysis.md) | 기본 월드에서 해상도에 따라 사각과 육각의 순위가 왜 바뀌는가? |

## 영상에서 로봇 위치 확인하기

왼쪽 RViz2에는 누적 점유 지도와 빨간 LiDAR 관측점, TurtleBot3 Burger 모델, 오른쪽 Gazebo에는 같은 위치의 로봇과 센서 시야가 보인다. 두 창을 나란히 띄워 한 화면으로 녹화했다.

01과 02는 기존 직선 경로를 새로 주행해 녹화했다. 측정 CSV와 비교 그림은 최초 실험의 결과이므로 관측 시점과 센서 잡음에 따라 경계 셀이 달라질 수 있다. [02 분석 가이드](02-multi-map/analysis.md)에서 평가 구역과 영상 관찰 시점을 확인할 수 있다. 03은 오차 계산에 사용한 30회 자율 탐색 기록을 재생했다. [03 회차별 영상](03-autonomous-exploration/index.html)

## 다른 컴퓨터에서 보기

저장소의 **Code → Download ZIP**으로 내려받아 압축을 풀거나 아래 명령으로 복제한다.

```bash
git clone https://github.com/wjdals05/practice.git
cd practice/Grid_map/experiments
```

PNG는 이미지 뷰어, MP4는 VLC 같은 동영상 플레이어, CSV는 스프레드시트에서 열 수 있다. 결과 열람에는 ROS 2와 Gazebo 설치가 필요 없다. GitHub에서 영상 미리보기가 뜨지 않으면 해당 파일의 **Download raw file**로 저장한다.
