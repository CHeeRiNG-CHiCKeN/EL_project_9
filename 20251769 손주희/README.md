# 손주희 · Berlin 자율주행

기본 실행 패키지는 `berlin_fast`다. 정적 지도와 LiDAR 스캔을 정합해 위치를 추정하고 격자 경로에서 잔차 MPPI로 조향과 속도를 결정한다. 헤어핀 출구에서 바깥쪽 통과 공간을 먼저 확인한다. `berlin_racer`는 초기 Pure Pursuit 비교용이다. 두 노드를 동시에 실행하지 않는다.

## 오프라인 준비

공식 ROS 2 Humble 평가 환경에서 **공식 final_setting을 먼저 적용한 깨끗한 race_stack**을 사용한다. 팀 저장소는 race_stack 밖에 둔다. 기본 Gym과 Gym 브리지, ROS 의존성이 설치된 평가 이미지가 필요하다. 공식 파일 다섯 개의 SHA-256을 확인하며 Gym과 race manager 소스를 덮어쓰지 않는다. 기존 Berlin 폴더 내용이 다르면 복사를 중단한다.

검증 환경은 Python 3.10, NumPy 1.24.4, SciPy 1.15.3, Numba 0.60.0, Pillow 9.0.1, PyYAML 5.4.1, Gymnasium 0.29.1과 공식 f110_gym이다. ROS 의존성은 각 package.xml을 참고한다. 테스트에는 pytest가 필요하다. 외부 API, 모델 다운로드, 패키지 온라인 설치를 사용하지 않는다.

```bash
# 팀 저장소 루트에서 시작한다. 필요하면 race_stack 경로를 조정한다.
src="$PWD/20251769 손주희"
cd ~/forza_ws/race_stack
source /opt/ros/humble/setup.bash
source install/local_setup.bash
bash "$src/prepare.sh"
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
PYTHONPATH="$PWD/berlin_fast:$PYTHONPATH" python3 -m pytest -q berlin_fast/test
run="race_result/juhee/6259_5_$(date +%Y%m%d_%H%M%S)"
python3 berlin_fast/tools/evaluate.py 5 6259 "$run" --domain 88
python3 berlin_fast/tools/summarize.py "$run"
```

평가 도구가 시뮬레이터 → race manager → racer 순서로 실행한다. 첫 인수는 장애물 요청 수(1, 3, 5), 둘째는 시드다. 매 실행마다 새 폴더를 사용한다. 첫 정방향 결승선 통과부터 180초 미만에 10랩을 목표로 하며 첫 충돌에서 종료한다. 공식 배치기가 간격을 확보하지 못하면 요청보다 적게 배치할 수 있다. 별도 터미널 실행과 RViz는 [상세 안내](berlin_fast/README.md)를 참고한다.

## 터미널별 실행 (순서 중요)

원본 Gym 브리지는 실행 중에 받은 `/sim/obstacles`만 반영하므로 **시뮬레이터 → race manager → racer** 순서로 띄운다. 각 터미널에서 race_stack 루트로 이동한 뒤 아래 두 줄을 먼저 실행한다.

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

```bash
# 터미널 1: 시뮬레이터와 RViz. "Using simulator map" 출력 후 몇 초 기다린다.
ros2 launch berlin_fast sim.launch.py rviz:=true
# 터미널 2: race manager. "lap 0 [...]: N obstacles" 출력을 기다린다.
ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=6259 num_obstacles:=5 plot:=true
# 터미널 3: racer (기본값 sprint 프로필, MPPI)
ros2 launch berlin_fast racer.launch.py
```

## 프로필

최종 프로필은 고속형 `sprint`(MPPI)이며 launch와 평가 도구의 기본값이다. 안정형은 비교용으로만 `profile:=stable`(평가 도구는 `--profile stable`)로 실행한다.

## 충돌 후 재출발

충돌하면 차가 정지한다. RViz **2D Pose Estimate**로 충돌 지점보다 3 m 이상 뒤 트랙 위에 차를 놓으면(`/initialpose`) 시뮬레이터와 racer가 같은 메시지를 받는다. racer는 그 위치에서 스캔 정합을 다시 잡고 속도·MPPI·경로 상태를 초기화한 뒤 1초 후 다시 출발한다. Ground Truth 토픽은 사용하지 않는다.

## 평가 결과

- [2026-12-14 재평가: 원본 브리지, stable·sprint 각 15개 조건](results/eval_20261214/EVAL_RESULT.md) — stable 15/15, sprint 14/15 조건 10랩 무충돌 완주, 30회 모두 충돌 없음.
- [2026-12-13 고속형 15개 조건](results/sprint_20261213/) (이전 기록)

## 진단 전용 도구 (주행에 미사용)

- `berlin_fast/tools/obstacle_check.py`: 첫 랩 동안 장애물이 `/scan`에 실제로 보이는지 확인한다. 스캔을 지도에 투영하려고 GT 위치를 쓰므로 진단 전용이며 racer와 연결되지 않는다.
- `berlin_fast/tools/send_restart.py`: 재출발 시험에서 RViz 클릭을 대신한다. 시험 전용.
