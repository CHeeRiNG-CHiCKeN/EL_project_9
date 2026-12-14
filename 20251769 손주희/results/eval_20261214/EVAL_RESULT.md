# Berlin 재평가 결과 (2026-12-14, 원본 Gym 브리지 + 새 실행 순서)

## 평가 조건
- 브리지: `gym_bridge.py` HEAD 원본(QoS 패치 원복, install 사본 `cmp` 일치). final_setting 5개 파일 sha256 OK.
- 실행 순서: 시뮬레이터(`sim.launch.py`, 첫 `/scan` 확인) → race_manager(`lap 0` 배치 확인) → 첫 랩 장애물 확인 도구 → racer(`racer.launch.py`).
- 시드 6259 / 7919 / 3571 / 5179 / 8623 × 장애물 1 / 3 / 5, 프로필 stable·sprint 각 15조건, 총 30회.
- 한 번에 하나씩 실행, 조건마다 새 로그 폴더 사용(원본 로그는 저장소에 올리지 않음).
- 실행 사이에 코드·파라미터 변경 없음. 수동 재배치(2D Pose Estimate) 없음.
- `evaluate.py` 종료 조건: 첫 충돌 / 10랩 무충돌 세션 완주 / scorer 180 s 제한.
- "연속 무충돌 랩"과 best·평균은 랩 수가 가장 많은 세션 기준(scorer 공식 세션).
- [조건별 CSV](results.csv) · [채점 JSON](scorer/) (`scorer/<profile>/<seed>_<장애물>.json`, waypoints_file은 로컬 경로 제거).
- 시각: stable 17:22~18:02, sprint 18:02~18:37.

## 한눈에 보기
- **stable: 15/15 조건 10랩 무충돌 완주.** 충돌 0회.
- **sprint: 14/15 조건 10랩 무충돌 완주.** 충돌 0회. 예외 1건(sprint 3571 장애물 5개)은 아래 참고.
- **첫 랩 장애물 확인: 30/30 PASS.** 원본 브리지에서도 장애물이 시뮬레이터 `/scan`에 실제로 들어감.

### stable — 조건별 결과

| 시드 | 장애물 | 연속 무충돌 랩 | best (s) | 평균 (s) | 충돌 (장애물/벽) | 종료 원인 | 첫 랩 장애물 확인 |
|---|---|---|---|---|---|---|---|
| 6259 | 1 | 10 | 12.927 | 13.5134 | 0/0 | clean session completed | PASS |
| 6259 | 3 | 10 | 13.164 | 14.0691 | 0/0 | clean session completed | PASS |
| 6259 | 5 | 10 | 13.18 | 14.8517 | 0/0 | clean session completed | PASS |
| 7919 | 1 | 10 | 12.893 | 13.4912 | 0/0 | clean session completed | PASS |
| 7919 | 3 | 10 | 13.133 | 13.9561 | 0/0 | clean session completed | PASS |
| 7919 | 5 | 10 | 13.34 | 14.4547 | 0/0 | clean session completed | PASS |
| 3571 | 1 | 10 | 12.91 | 13.4341 | 0/0 | clean session completed | PASS |
| 3571 | 3 | 10 | 13.479 | 14.1324 | 0/0 | clean session completed | PASS |
| 3571 | 5 | 10 | 13.918 | 14.6999 | 0/0 | clean session completed | PASS |
| 5179 | 1 | 10 | 12.87 | 13.4556 | 0/0 | clean session completed | PASS |
| 5179 | 3 | 10 | 13.409 | 14.1587 | 0/0 | clean session completed | PASS |
| 5179 | 5 | 10 | 13.549 | 14.7394 | 0/0 | clean session completed | PASS |
| 8623 | 1 | 10 | 13.117 | 13.6299 | 0/0 | clean session completed | PASS |
| 8623 | 3 | 10 | 12.863 | 14.1684 | 0/0 | clean session completed | PASS |
| 8623 | 5 | 10 | 13.889 | 15.0125 | 0/0 | clean session completed | PASS |

### stable — 장애물 수별 요약 (시드 5개)

| 장애물 | 10랩 완주 | 최소 랩 수 | best 최솟값 | best 최댓값 | best 평균 | 평균 랩타임 평균 |
|---|---|---|---|---|---|---|
| 1 | 5/5 | 10 | 12.870 | 13.117 | 12.943 | 13.505 |
| 3 | 5/5 | 10 | 12.863 | 13.479 | 13.210 | 14.097 |
| 5 | 5/5 | 10 | 13.180 | 13.918 | 13.575 | 14.752 |

### sprint — 조건별 결과

| 시드 | 장애물 | 연속 무충돌 랩 | best (s) | 평균 (s) | 충돌 (장애물/벽) | 종료 원인 | 첫 랩 장애물 확인 |
|---|---|---|---|---|---|---|---|
| 6259 | 1 | 10 | 11.12 | 11.4138 | 0/0 | clean session completed | PASS |
| 6259 | 3 | 10 | 11.17 | 11.8134 | 0/0 | clean session completed | PASS |
| 6259 | 5 | 10 | 11.24 | 12.4373 | 0/0 | clean session completed | PASS |
| 7919 | 1 | 10 | 11.184 | 11.5814 | 0/0 | clean session completed | PASS |
| 7919 | 3 | 10 | 11.268 | 12.0335 | 0/0 | clean session completed | PASS |
| 7919 | 5 | 10 | 11.269 | 12.2587 | 0/0 | clean session completed | PASS |
| 3571 | 1 | 10 | 11.07 | 11.3301 | 0/0 | clean session completed | PASS |
| 3571 | 3 | 10 | 11.37 | 11.8056 | 0/0 | clean session completed | PASS |
| 3571 | 5 | 2 | 12.069 | 12.2695 | 0/0 | time limit 180 s | PASS |
| 5179 | 1 | 10 | 11.1 | 11.6098 | 0/0 | clean session completed | PASS |
| 5179 | 3 | 10 | 11.21 | 11.9606 | 0/0 | clean session completed | PASS |
| 5179 | 5 | 10 | 11.379 | 12.2329 | 0/0 | clean session completed | PASS |
| 8623 | 1 | 10 | 11.17 | 11.7706 | 0/0 | clean session completed | PASS |
| 8623 | 3 | 10 | 11.23 | 12.3595 | 0/0 | clean session completed | PASS |
| 8623 | 5 | 10 | 11.72 | 12.6435 | 0/0 | clean session completed | PASS |

### sprint — 장애물 수별 요약 (시드 5개)

| 장애물 | 10랩 완주 | 최소 랩 수 | best 최솟값 | best 최댓값 | best 평균 | 평균 랩타임 평균 |
|---|---|---|---|---|---|---|
| 1 | 5/5 | 10 | 11.070 | 11.184 | 11.129 | 11.541 |
| 3 | 5/5 | 10 | 11.170 | 11.370 | 11.250 | 11.995 |
| 5 | 4/5 | 2 | 11.240 | 12.069 | 11.535 | 12.368 |

## 예외: sprint / 시드 3571 / 장애물 5개 → 2랩, 180 s 시간 제한 종료 (충돌 없음)
- 2랩 기록(12.47 s) 직후, 결승선 바로 뒤 직선(x≈4.0, y≈-12.2, 약 5 m/s)에서 스캔 정합이 틀어짐
  (racer 로그 `hits` 0 → 1666 → 2413: 지도와 맞지 않는 스캔 점이 급증).
- 다음 스캔부터 `localization unavailable` 반복. `ScanLocalization.recover()`는 마지막 위치 주변
  ±0.8 m만 탐색하는데, 마지막 위치가 이미 틀려 있어 끝까지 복구하지 못함.
- racer는 설계대로 정지 명령을 보냈고 충돌은 없음. 남은 약 155 s 동안 정지 → scorer가 180 s에 종료.
- 같은 시드·장애물 수의 stable(10랩, best 13.918 s)에서는 발생하지 않음.
- 실제 평가에서 이런 일이 나면 차가 서 버려 그 세션이 끝남. 규칙상 후진은 불가하고,
  2D Pose Estimate로 옮겨 새 세션을 시작해야 할 수 있음(이 경우를 충돌로 보는지는 확인 못 함).
- 위치 상실 원인 자체는 수정하지 않음. 대신 racer가 `/initialpose`를 받아 재출발할 수 있게 함(berlin_fast README 참고). 채점 기록: `scorer/sprint/3571_5.json`. 같은 조건 재실행(12/14, 재출발 대응 추가 후)에서는 10랩 무충돌, best 11.58 s로 재현되지 않음.

## 해석 (참고)
- sprint는 stable보다 장애물 수별 best 평균이 약 1.8~2.0 s, 평균 랩타임이 약 2.0~2.4 s 빠름. 대신 30회 중 유일한 실패(위치 상실)가 sprint에서 나옴.
- 15조건 중 1조건 실패를 비율로 보면 약 7%. 시드가 비공개인 실제 평가에서도 같은 확률로 일어날지는 확인 못 함
  (조건당 1회씩만 실행했음).
- 평가 PC의 CPU 성능은 이 PC와 다를 수 있음. 위 수치는 이 PC 기준.

## 검증 기록
- 첫 랩 장애물 확인(`berlin_fast/tools/obstacle_check.py`, 진단 전용, GT 위치로 스캔을 지도에 투영):
  각 조건 `obstacle_check.json`. 단위 테스트(`test/test_obstacle_check.py`)로 장애물이 스캔에 없을 때 FAIL이 나는 것도 확인.
- `berlin_fast` 테스트 33개 통과. f110_gym 두 사본, 브리지, race_manager는 수정 없음.
