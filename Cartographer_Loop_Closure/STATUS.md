# EXP 1 검증 통과

최종 run_id는 lap_20261226_152354_20261226_152921이다. 원본은 data/bags/lap_20261226_152354, 기록 로그는 results/EXP1/lap_20261226_152354에 있다. 검증 결과는 results/EXP1/lap_20261226_152354_20261226_152921에 있다. 조건 설정과 해시는 configs/manifest.csv에 기록했다.

첫 A는 OrderedMultiQueue 종료 검사에서 실패했다. 해당 A 폴더는 실패 기록으로만 보존했다. 저장 후 FinishTrajectory로 큐를 닫아 A2에서 정상 종료했다. A3와 B2 재처리 및 최종 통합 실행으로 노드와 제약 일치를 확인했다. RViz 종료 시 발행 오류도 수정 후 재시험했다. Grid_map 변경과 외부 업로드는 없다.

아래 명령은 이 폴더에서 실행한다.

```bash
python3 tests/check.py results/EXP1/lap_20261226_152354_20261226_152921
bash scripts/exp1 lap_20261226_152354
```

다음 단계는 EXP 2 B1 반복 복도 한 주행에서 탈락 후보까지 기록하는 예비 실험이다. EXP 2~5 및 120회 일괄 실험은 실행하지 않았다.
