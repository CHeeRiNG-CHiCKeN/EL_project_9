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

평가 도구가 race manager와 시뮬레이터를 함께 실행한다. 첫 인수는 장애물 요청 수(1, 3, 5), 둘째는 시드다. 매 실행마다 새 폴더를 사용한다. 첫 정방향 결승선 통과부터 180초 미만에 10랩을 목표로 하며 첫 충돌에서 종료한다. 공식 배치기가 간격을 확보하지 못하면 요청보다 적게 배치할 수 있다. 별도 터미널 실행과 RViz는 [상세 안내](berlin_fast/README.md)를 참고한다.

## 고속형 실행

기본값은 안정형 `stable`이다. 고속형은 위 평가 명령에 `--profile sprint`를 추가하거나 별도 실행 시 `ros2 launch berlin_fast berlin.launch.py profile:=sprint`를 사용한다.

[고속형 15개 조건 평가 결과](results/sprint_20261213/)에서 완주 여부와 랩타임을 확인할 수 있다.
