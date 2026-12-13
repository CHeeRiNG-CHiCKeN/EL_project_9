# 20251717 문준석

## 현재 상태 (2026-12-13)

Berlin 맵 벤치마크(시드 6259/7919/3571/5179/8623 × 장애물 1/3/5개, 시도당 180초·최대 10랩)를
`f1tenth_shield_mppi` 스택으로 CPU 환경(WSL, GPU 없음)에서 15개 조합 전부 완료했습니다.
결과: [`berlin_bench/results.csv`](berlin_bench/results.csv). 공식 수치는 GPU 노드 검증 후
다시 올립니다 (아래 참고).

## 지금까지 확인한 것

- Berlin 맵용 waypoint csv 변환 및 `shield_mppi` 설정 연결 완료.
- 장애물 스폰·채점 하네스(`race_manager`) 연동 확인, 좌표/충돌 판정 기하학적으로 검증 완료
  (오탐 아님 — 실제 트랙 경계 근처에서 충돌 발생).
- 자동 복구(`/initialpose` 재전송)로 180초/10랩 조건을 끝까지 채우는 매트릭스 러너 작성:
  [`berlin_bench/run_berlin_benchmark.py`](berlin_bench/run_berlin_benchmark.py)

## 막힌 것

- **GPU가 없는 환경(WSL)에서 테스트하다 보니 출발 직후(1m 이내) 왼쪽 벽/장애물에 반복 충돌** —
  15개 조합 중 14개는 0랩, 1개(seed 5179·장애물 1개)만 1랩 완주(best lap 44.124s)로 끝남.
- 참고용으로 공유받은 스크린샷 기준으로는 같은 스택이 GPU 환경에서 Best Lap ~10초대를
  기록한 적이 있어 보여서, 이번 CPU 결과는 **스택 성능이 아니라 환경(GPU 없음) 한계일
  가능성이 높습니다.** 그래서 이 수치는 최종 비교용으로 쓰지 않습니다.
- GPU 노드(408_18)에서 같은 스크립트로 재검증 후 정식 결과를 업데이트합니다.

## 재현

```bash
# base_system(sim, map=berlin) + shield_mppi(r3.c/r3.oo/r3.ss) + race_manager가 떠 있는 상태에서
python3 berlin_bench/run_berlin_benchmark.py
```
