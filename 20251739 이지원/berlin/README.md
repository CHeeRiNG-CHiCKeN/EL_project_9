# 베를린 자율주행 프로젝트 · 개발본

베를린에서 라이다·IMU 기반 위치 추정, Spliner 장애물 회피, Pure Pursuit 조향을 함께 시험한 버전입니다. 저장된 주행 결과와 연결되는 후보는 `exp50_brake`입니다. 팀원별 기여 이력, 실습실 GUI 검증, 영상 기반 자체 평가와 최종 발표 PDF는 제출 전에 채워야 합니다.

## 목차

- [레이스 스택 사용법]
- [변경 사항들]
- [내부 조사가 요구되는 파일들]
- [자체 평가 결과]

## [레이스 스택 사용법]

Ubuntu 호스트에서 Docker, Python 3, 수업 이미지 `misys:forza_full`, 교수님이 배포한 원본 `berlin-map.zip`을 준비합니다. 이 README가 있는 `berlin/` 디렉터리에서 다음 명령을 실행합니다. 설치 스크립트에는 지도 원본이 포함되므로 로컬에서 생성합니다.

```bash
read -r -p 'berlin-map.zip의 전체 경로를 입력하세요: ' MAP_ZIP
python3 prepare_installer.py "$MAP_ZIP"
docker image inspect misys:forza_full >/dev/null
docker build --network=none --pull=false -t misys:berlin_review .
```

Ubuntu X11 또는 XWayland 환경에서 같은 호스트 사용자의 디스플레이와 인증 파일을 컨테이너에 전달합니다. 아래에서는 홈의 Xauthority 또는 환경 변수에 등록된 파일을 사용합니다. 실습실 PC에서 화면이 열리는지 확인한 후 평가용 README에 해당 환경의 명령을 확정해야 합니다.

```bash
AUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
test -n "$DISPLAY" && test -r "$AUTH_FILE" && \
docker run --init -it --network none -e DISPLAY -e ROS_DOMAIN_ID=87 \
  -e XAUTHORITY=/tmp/forza-xauth \
  -v "$AUTH_FILE:/tmp/forza-xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  misys:berlin_review bash
```

컨테이너 안에서 다음을 실행합니다. 지정된 시드와 시작 조건을 사용합니다. 초기 추정값을 받지 않았을 때 빈 입력으로 실행하는 경로는 실습실 출발 위치에서 추가 검증이 필요합니다. 세 번의 실행은 같은 컨테이너에서 순서대로 진행하고 매번 공식 결과를 보관합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
read -r -p '평가자가 지정한 seed: ' EVAL_SEED
read -r -p '지정된 초기 추정값 [x,y,yaw], 미지정이면 Enter: ' INITIAL_POSE
bash /home/misys/final_eval/run_final_demo.sh 1 "$EVAL_SEED" "$INITIAL_POSE" true
bash /home/misys/final_eval/run_final_demo.sh 3 "$EVAL_SEED" "$INITIAL_POSE" true
bash /home/misys/final_eval/run_final_demo.sh 5 "$EVAL_SEED" "$INITIAL_POSE" true
```

`true`는 RViz와 race manager 기록 창을 켭니다. 창 없이 점검할 때는 마지막 인자에 `false`를 사용합니다. 원본 결과는 `/home/misys/forza_ws/race_stack/race_result`, 종료 사유와 점수 사본은 `/home/misys/final_eval/evidence`에서 확인합니다. 깨끗한 수업 컨테이너에 설치할 때는 생성된 스크립트를 `/home/misys/install_final_demo.sh`로 복사한 후 컨테이너 안에서 `bash /home/misys/install_final_demo.sh`를 실행합니다.

## [변경 사항들]

다음은 배포 이미지에 설치하는 파일 목록입니다. `runtime/`의 파일은 `/home/misys/final_eval/`에 설치합니다.

| 역할 | 파일 |
|---|---|
| 센서 속도와 상대 이동량 | `sensor_twist.py`, `scan_motion.py`, `motion_odom.py`, `ekf_sensor.yaml` |
| 라이다·지도 위치 추정, 좌표 변환 및 출발 준비 | `stable_particle_filter.py`, `pf_log_model.py`, `stable_localize.launch.py`, `sensor_state.py`, `wait_localization.py` |
| 장애물 크기 추적과 주행 공간 판정 | `measured_tracking.py`, `static_obstacle_corridor.py` |
| 단일 Spliner 및 경로 선택 | `forza_trial_spliner.py`, `spline_side_fallback.py`, `forza_trial_state.py`, `static_corridor_state.py` |
| PP 조향 및 속도 제한 | `evaluation_pp.py`, `path_speed_preview.py`, `speed_scaler.py` |
| 실행, 설정, 종료 및 검사 | `sensor_base.launch.py`, `final_eval.launch.py`, `eval_profile.json`, `run_final_demo.sh`, `evaluation_monitor.py`, `frozen_manifest.py`, `runtime_compliance_audit.py` |

`packaging/install_final_demo.py`는 수업 스택의 `speed_scaler` 소스 및 설치본에 동일 구현을 적용하고 `particle_filter`의 launch 소스 및 설치본에 `packaging/localize_launch.py`를 적용합니다. 제공 지도 4개 파일을 `stack_master/maps/berlin/`에 배치합니다. `prepare_installer.py`는 후보 코드 25개와 지도 파일의 해시를 확인합니다. `Dockerfile`은 수업 이미지에서 설치 스크립트를 실행합니다.

## [내부 조사가 요구되는 파일들]

기술 검토 대상은 위 표의 센서 추정·장애물 추적·Spliner·상태 머신·PP 소스입니다. 파일별 원본과 팀의 변경 내용을 실제 팀 저장소 이력과 대조하고, **이름·담당 파일·담당 함수**를 팀원별로 확정해야 합니다. 공동 담당 파일은 해당 함수 위에 함수명과 담당자명을 표시합니다. 기여도를 판단할 소스의 실제 Git 저장소와 `git log --stat` 출력도 제출 이미지에 포함해야 합니다.

## [자체 평가 결과]

아래는 동일한 주행 코드로 실행한 화면 없는 개발 시험의 비교값입니다. 셀에는 연속 무충돌 완주 랩 수와 그 실행의 최고 랩타임을 기재했습니다.

| 시드 | 장애물 1개 | 장애물 3개 | 장애물 5개 |
|---|---|---|---|
| 730 | 10랩 · 8.990초 | 9랩 · 10.530초 | 7랩 · 11.980초 |
| 8675309 | 3랩 · 9.408초 | 1랩 · 10.859초 | 2랩 · 12.205초 |
| 2026 | 2랩 · 10.217초 | 0랩 · 기록 없음 | 0랩 · 기록 없음 |

시드 730의 장애물 1개에서 10랩을 완주했고 나머지 여덟 번은 정지로 종료했습니다.

| 최종 영상 대조 항목 | 상태 |
|---|---|
| obs1_best_lap_time / obs1_highest_lap_count | 영상 확정 후 기입 |
| obs3_best_lap_time / obs3_highest_lap_count | 영상 확정 후 기입 |
| obs5_best_lap_time / obs5_highest_lap_count | 영상 확정 후 기입 |

장애물 수별로 최다 무충돌 완주 기록을 담은 실행의 **동일 영상**에서 최고 랩타임을 읽습니다. 세 영상을 1·3·5개 순서로 연결한 `final_demo.mp4`와 발표 PDF에도 같은 여섯 값을 사용합니다.
