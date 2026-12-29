# 04 · TurtleBot3 World에서 사각·육각 점유 지도 비교

기본 월드 하나에서 동일한 주행을 네 가지 격자로 재구성했다. **20 cm에서는 육각, 10 cm에서는 사각의 장애물 면적 오차가 5회 모두 작았다.** 네 조건 중 10 cm 사각이 평균 0.473 m²로 가장 정확했다.

[RViz2 기둥 오차 확대 비교](analysis.md#기둥-하나의-오차를-rviz2에서-읽는-법) · [오차 분석과 회차별 결과](analysis.md) · [측정값 20행](errors.csv)

## Gazebo에서 사용한 기본 월드

![TurtleBot3 World의 외벽과 원기둥 9개](screens/gazebo.png)

TurtleBot3 Burger가 주행한 환경은 `turtlebot3_gazebo/worlds/turtlebot3_world.world`다. 중앙에는 지름 30 cm인 흰 원기둥 9개가 3×3으로 놓여 있다. 아래 지도에서 같은 위치의 기둥이 얼마나 두껍게 표현되는지, 가운데에 미확정 영역이 남는지 비교할 수 있다.

## 같은 주행으로 만든 지도 4종

03 실험의 기본 월드 1회차에서 마지막 스캔까지 누적한 지도를 RViz2에 표시했다. 각 사진은 RViz2 창을 직접 캡처했다. 검정 또는 짙은 남색은 장애물, 흰색은 빈 공간, 회녹색은 미확정 영역이다. 빨간 점은 마지막 LiDAR 반사점이다.

| 셀 면적 | 사각 격자 | 육각 격자 |
|---|---|---|
| 20 cm 기준 · 0.04 m² | ![20 cm 사각](screens/20cm_Square.png) | ![20 cm 육각](screens/20cm_Hex.png) |
| 10 cm 기준 · 0.01 m² | ![10 cm 사각](screens/10cm_Square.png) | ![10 cm 육각](screens/10cm_Hex.png) |

## Gazebo와 RViz2를 동시에 띄운 화면

왼쪽 RViz2는 기록한 로봇 자세와 지도, 오른쪽 Gazebo는 원본 월드다. 두 창을 한 화면에 띄우고 전체 화면을 그대로 저장했다.

| 해상도 | 사각 | 육각 |
|---|---|---|
| 20 cm | [사각 비교 화면](screens/1_1_20cm_Square.png) | [육각 비교 화면](screens/1_1_20cm_Hex.png) |
| 10 cm | [사각 비교 화면](screens/1_1_10cm_Square.png) | [육각 비교 화면](screens/1_1_10cm_Hex.png) |
