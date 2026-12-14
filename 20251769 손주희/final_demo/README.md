# 9조 final_demo — Berlin 레이스 스택

ForzaETH race_stack(misys:forza_full) 위에 Berlin 맵용 패키지 `berlin_fast`를 추가한 제출물이다.
`berlin_fast`는 **플래너 1개(격자 경로 계획) + 제어기 1개(잔차 MPPI)** 로 전체 레이스를 주행한다.
위치는 LiDAR `/scan`과 Berlin 정적 지도를 정합해 추정하며, Ground Truth 토픽은 사용하지 않는다.

## 목차

1. [레이스 스택 사용법]
2. [변경 사항들]
3. [내부 조사가 요구되는 파일들]
4. [자체 평가 결과]

---

## [레이스 스택 사용법]

모든 명령은 final_demo 컨테이너 안의 터미널에서 실행한다. RViz 창을 띄우려면 화면(X 디스플레이)이 연결된 터미널이어야 한다.
터미널은 3개를 쓰며, **반드시 1 → 2 → 3 순서**로 실행한다
(Gym 브리지는 실행 중에 받은 장애물만 반영하므로 시뮬레이터가 race manager보다 먼저 떠 있어야 한다).

### 0. (forza_full 컨테이너에서 시작하는 경우에만) 설치

final_demo 컨테이너에는 이미 설치되어 있으므로 이 단계는 건너뛴다.
misys:forza_full 컨테이너라면 아래를 한 번 실행한다(인터넷 필요, 약 1~3분).
스크립트는 race_manager 파일과 sim.yaml을 복사·수정하지 않고 공식 체크섬과 비교만 한다. 다르면 경고만 출력하고 설치를 계속한다(평가 환경의 공식 파일을 그대로 사용).

```bash
bash /home/misys/install_final_demo.sh
```

### 1. 터미널 1 — 시뮬레이터 + RViz

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch berlin_fast sim.launch.py rviz:=true
```

`[bridge]: Using simulator map: .../berlin.yaml` 이 출력되고 RViz 창에 Berlin 지도가 보이면, **약 5초 기다린 뒤** 다음 터미널로 넘어간다.

### 2. 터미널 2 — race manager (장애물 배치 + 채점)

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<시드> num_obstacles:=<1|3|5> plot:=true
```

- `<시드>`와 `<1|3|5>`는 평가 조건으로 바꾼다. 예: `seed:=6259 num_obstacles:=5`
- `[obstacle_spawner]: lap 0 [...]: N obstacles` 가 출력되면 다음 터미널로 넘어간다. RViz에 장애물 상자가 보인다.

### 3. 터미널 3 — 주행 스택 (racer)

```bash
cd /home/misys/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch berlin_fast racer.launch.py
```

- 기본값은 `profile:=sprint`, `controller:=mppi`(최종 제출 설정)이며 인자를 따로 줄 필요가 없다.
- 시작 후 약 1초 정지했다가 출발한다. 랩 기록은 터미널 2(scorer)와 report 창에 표시된다.

### 4. 충돌 후 재출발

1. 충돌하면 차는 그 자리에 정지한다.
2. RViz 상단의 **2D Pose Estimate** 를 누르고, 충돌 지점보다 **3 m 이상 뒤** 트랙 위를 클릭한 채 진행 방향으로 끌어 놓는다.
3. 시뮬레이터와 racer가 같은 `/initialpose`를 받는다. racer는 그 위치에서 위치 추정을 다시 잡고 1초 뒤 자동으로 다시 출발한다. 다른 터미널은 다시 실행하지 않는다.

### 5. 종료

**터미널 1(시뮬레이터) → 2(race manager) → 3(racer)** 순서로 각 터미널에서 `Ctrl+C`.
시뮬레이터를 먼저 끄면 차가 그 자리에 멈춘다. racer를 먼저 끄면 시뮬레이터가 마지막 주행 명령을 계속 적용해 차가 벽에 닿을 수 있다.
채점 결과 JSON/PNG는 주행 중 계속 저장되며, 터미널 2를 실행한 폴더의 `race_result/`에 있다.

---

## [변경 사항들]

misys:forza_full 대비 추가·수정한 것 (경로는 `/home/misys/forza_ws/race_stack` 기준).

### 추가한 패키지·파일

| 경로 | 내용 |
|---|---|
| `berlin_fast/` (패키지 신규) | 최종 주행 스택. 아래 파일 포함 |
| `berlin_fast/berlin_fast/racer.py` | 노드 본체: 스캔 정합 위치 추정(`ScanLocalization`), 격자 경로 플래너(`LatticePlanner`), 속도 계획(`sprint_speed`), `/initialpose` 재출발 처리 |
| `berlin_fast/berlin_fast/mppi.py` | 잔차 MPPI 제어기(`ResidualMPPI`) |
| `berlin_fast/berlin_fast/launch_common.py` | launch 공통 경로·시뮬레이터 설정 읽기 |
| `berlin_fast/launch/sim.launch.py` | 시뮬레이터(Gym 브리지), map_server, RViz 실행. 브리지에 `kb_teleop: False`를 넘긴다: 키보드 조작 입력이 주행 명령에 섞이지 않게 하기 위한 실행 인자이며, 공식 파일·브리지 코드 수정이 아니다 |
| `berlin_fast/launch/racer.launch.py` | racer 실행 (기본 sprint/MPPI) |
| `berlin_fast/config/berlin.rviz` | RViz 설정 |
| `berlin_fast/tools/evaluate.py`, `sessions.py`, `summarize.py` | 자체 평가 자동 실행·집계 |
| `berlin_fast/tools/obstacle_check.py` | 진단 전용(첫 랩 장애물 확인, GT 사용, 주행 미사용) |
| `berlin_fast/tools/send_restart.py` | 시험 전용(재출발 시험에서 RViz 클릭 대신, GT 사용, 주행 미사용) |
| `berlin_fast/test/*.py` (7개) | 단위·회귀 테스트 35개 |
| `berlin_fast/package.xml`, `setup.py`, `setup.cfg`, `resource/`, `README.md` | 패키지 정의·상세 문서 |
| `berlin_racer/` (패키지 신규) | 초기 Pure Pursuit 비교용. **최종 데모에서 실행하지 않음** |
| `stack_master/maps/berlin/` | Berlin 지도(`berlin.png`, `berlin.yaml`), 레이스라인(`global_waypoints.json`), `speed_scaling.yaml` |

### 공식 파일로 교체 (공식 final_setting 원본 그대로, 수정 없음)

`stack_master/config/SIM/sim.yaml`, `utilities/nodes/race_manager/config/race_manager_params.yaml`,
`utilities/nodes/race_manager/race_manager/obstacle_spawner.py`, `report.py`, `scorer.py`
— SHA-256 목록: `/home/misys/forza_ws/EL_project_9_juhee/20251769 손주희/final_setting.sha256` (5개 모두 일치)

### 수정하지 않은 것

- f110_gym(두 사본), `base_system/f110_simulator/f1tenth_gym_ros`(Gym 브리지), race_manager의 나머지 파일: git HEAD와 동일.

### 제출용으로 추가한 파일 (`/home/misys`)

`README.md`, `install_final_demo.sh`, `final_setting/`(공식 원본 사본, 체크섬 대조용. install 스크립트는 이 폴더를 쓰지 않음), `git_commit_history.txt`,
`forza_ws/EL_project_9_juhee/`(팀 저장소, `.git` 포함)

### 확인 못 함

- `.install_utils/post_create_command.sh`(같은 줄 1줄 추가), `stack_master/maps/hall/global_waypoints.json`(1줄)이 race_stack HEAD와 다르다.
  12월 작업 이전부터 있던 변경이며 forza_full에도 있는지는 확인 못 함. 데모에서는 사용하지 않음.

### 개발용으로 설치한 도구 (데모 실행과 무관)

- `gh`(GitHub CLI, apt): 팀 저장소 push용.
- `ffmpeg`(apt): final_demo.mp4 영상 편집용.

---

## [내부 조사가 요구되는 파일들]

> 최종 데모 스택(`race_stack/berlin_fast`)은 손주희 담당이며, 팀 저장소(`/home/misys/forza_ws/EL_project_9_juhee`)의
> `juhee/berlin-racing-stack` 브랜치 `20251769 손주희/` 폴더에 같은 기록이 있다.
> 다른 팀원 항목은 팀 저장소 `main` 브랜치의 개인 폴더이며, 커밋 기록으로 정리하고 팀원 확인을 받았다. 커밋 계정 GCB0802는 신윤수 본인 계정이다.
> 이 컨테이너에 체크아웃된 브랜치는 juhee 쪽이므로, main의 파일은 `git -C /home/misys/forza_ws/EL_project_9_juhee show origin/main:<경로>` 로 본다.
> 한 파일을 여러 명이 수정한 경우 함수 위에 "abc 함수는 홍길동 담당" 주석을 단다.

| 파일 | 담당 | 비고 |
|---|---|---|
| `race_stack/berlin_fast/berlin_fast/racer.py` | 손주희 | 위치 추정·플래너·속도 계획·재출발. `stable` 프로필 분기는 비교용(최종 미사용) |
| `race_stack/berlin_fast/berlin_fast/mppi.py` | 손주희 | 잔차 MPPI 제어기 |
| `race_stack/berlin_fast/berlin_fast/launch_common.py` | 손주희 | |
| `race_stack/berlin_fast/launch/sim.launch.py`, `racer.launch.py` | 손주희 | |
| `race_stack/berlin_fast/tools/evaluate.py`, `sessions.py`, `summarize.py` | 손주희 | 자체 평가 도구 |
| `race_stack/berlin_fast/tools/obstacle_check.py` | 손주희 | 진단 전용 |
| `race_stack/berlin_fast/tools/send_restart.py` | 손주희 | 시험 전용 |
| `race_stack/berlin_fast/test/*.py` | 손주희 | |
| `race_stack/stack_master/maps/berlin/*` | 손주희 | 지도·레이스라인 |
| `race_stack/berlin_racer/` | 손주희 | **최종 미포함** (초기 Pure Pursuit 시도) |
| `race_stack/race_result/berlin_mppi/preflight/*.py` | 손주희 | **최종 미포함** (오프라인 진단·튜닝 실험, `DIAGNOSTIC_ONLY.md` 참고) |
| `20251717 문준석/berlin_bench/run_berlin_benchmark.py`, `20251717 문준석/README.md` (팀 저장소 main), `20251717 문준석/berlin_bench/results.csv` (브랜치 `20251717-moon-status`) | 문준석 | **최종 미포함** (Berlin shield_mppi CPU 벤치마크 러너와 결과) |
| `20251739 이지원/berlin_v9/` — `runtime/*.py`(파티클 필터 위치 추정, Pure Pursuit·Spliner 주행, 속도 스케일러 등), `native_overlay/`, `packaging/`, `evidence/` (팀 저장소 main) | 이지원 | **최종 미포함** (Forza 기반 Berlin V9 스택과 15조건 검증 결과). 이전 판 `20251739 이지원/berlin/`(main에서 삭제됨), 브랜치 `jiwon/berlin-pp-spliner` 포함 |
| `20233095신윤수/code/` — `spline_planner.py`, `drive_mux.py`, `controller_manager_cpp.cpp`, `tln_mux_launch.xml`, `CHANGES.md`, `results/*.png` (팀 저장소 main, 브랜치 `20233095-신윤수`) | 신윤수 | **최종 미포함** (Forza Spliner·제어기 수정 시도와 결과 그림). 커밋 계정 GCB0802(신윤수 본인) |

커밋 기록: `/home/misys/git_commit_history.txt` (`/home/misys/forza_ws/EL_project_9_juhee` 의 모든 브랜치, `git log --stat --all`)

---

## [자체 평가 결과]

final_demo.mp4에 담긴 실행(2026-12-14, `profile:=sprint`, `controller:=mppi` 기본값, 코드·파라미터 변경 없음)의
공식 scorer 결과다. best lap time은 highest lap count를 얻은 세션 안의 값이다.

| 항목 | 값 |
|---|---|
| obs1_best_lap_time | 11.135 s |
| obs1_highest_lap_count | 10 |
| obs3_best_lap_time | 11.676 s |
| obs3_highest_lap_count | 10 |
| obs5_best_lap_time | 11.813 s |
| obs5_highest_lap_count | 10 |

| 장애물 | 시드 | 연속 무충돌 랩 | best (s) | 평균 (s) | 충돌 | 로그 폴더 (`forza_ws/race_stack/race_result/final_demo_20261214/`) |
|---|---|---|---|---|---|---|
| 1 | 3571 | 10 | 11.135 | 11.385 | 0 (세션 중) | `obs1_seed3571` |
| 3 | 6259 | 10 | 11.676 | 12.397 | 0 | `obs3_seed6259_try2` |
| 5 | 6259 | 10 | 11.813 | 13.307 | 0 | `obs5_seed6259` |

- 장애물 1개: 10랩 세션이 끝난 뒤 실행을 종료하면서 racer를 먼저 꺼서 차가 벽에 닿았다(JSON에 wall 1회 기록, 세션 종료 후라 위 값에는 영향 없음).
- 장애물 3개: 첫 시도(`obs3_seed6259`)는 lap 9 직후 위치 추정을 잃고 정지(충돌 없음)해 180 s 제한으로 9랩 종료. 같은 조건으로 다시 실행한 `obs3_seed6259_try2`를 사용했다.

참고(영상 아님): 2026-12-14 자동 평가, sprint 프로필, 시드 6259/7919/3571/5179/8623 각 1회 —
장애물 1개 5/5, 3개 5/5, 5개 4/5 조건에서 10랩 무충돌. best는 장애물 1개 11.070 s, 3개 11.170 s, 5개 11.240 s.
상세: `forza_ws/EL_project_9_juhee/20251769 손주희/results/eval_20261214/EVAL_RESULT.md`

---

## 진단 도구(주행·평가 절차 아님)

아래 도구는 개발 중 자체 평가·진단에만 썼다. [레이스 스택 사용법]의 주행 절차와 주행 launch(`sim.launch.py`, `racer.launch.py`)에는 포함되지 않는다.

- `berlin_fast/tools/evaluate.py`: [레이스 스택 사용법]의 1~3단계를 자동으로 실행하는 **자체 평가용** 도구.
- `berlin_fast/tools/obstacle_check.py`: 자체 평가 중 GT 위치로 스캔을 지도에 투영해 장애물이 시뮬레이터에 들어갔는지 확인하는 **진단 전용** 도구. 주행에 사용하지 않는다.
- `berlin_fast/tools/send_restart.py`: 재출발 시험에서 RViz 클릭 대신 쓰는 **시험 전용** 도구. 주행에 사용하지 않는다.
