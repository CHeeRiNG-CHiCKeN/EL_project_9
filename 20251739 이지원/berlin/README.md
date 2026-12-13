# Berlin PP · Spliner 개발 후보 L

2026-12-13 기준 현재 개발 코드입니다. **최종 제출 확정본이 아니며, L의 실측은 seed3571 / 장애물3개 한 번입니다.** 첫 세션 4랩, 최고13.837초, 평균14.692초, 충돌0회 뒤 정지했습니다. 최신15조건 전체를 L로 완료한 상태는 아닙니다.

## [레이스 스택 사용법]

Ubuntu에서 Docker, Python3, 수업 이미지 `misys:forza_full`, 교수님 원본 `berlin-map.zip`과 `final_setting.tar.gz`를 준비합니다. 지도·평가 원본 내용은 저장소에 넣지 않았습니다. 원본 해시를 검증하므로 다른 배포본이면 설치기를 다시 검토해야 합니다. 이 디렉터리에서 실행합니다.

```bash
python3 prepare_installer.py /path/to/berlin-map.zip /path/to/final_setting.tar.gz
docker build --network=none --pull=false -t misys:berlin_jiwon_l .
```

생성되는 `install_final_demo.sh`는 원본 자료를 포함하므로 Git에 추가하지 않습니다. 설치기는 자율주행 파일 변경 후 보호 패키지 무변경을 확인하고, 검증한 교수님 파일5개를 소스·설치 위치10곳에 원본 그대로 적용합니다. 이후 보호 기준 해시를 갱신합니다. 시뮬레이터·채점 로직에 자체 패치를 넣지 않습니다.

WSL Ubuntu / WSLg에서 GPU 가속 RViz와 공식 기록 창을 켜는 시험 명령입니다. `/dev/dxg`와 WSL GPU 라이브러리가 있는 환경에서 사용합니다. 실제 검사한 렌더러는 Intel Arc130V / D3D12입니다.

```bash
python3 tools/run_stability_evaluation.py   --output "$PWD/evaluation_runs/l"   --image misys:berlin_jiwon_l --runtime "$PWD/runtime"   --seeds 6259 7919 3571 5179 8623 --counts 1 3 5   --gui --gpu-render --rviz-config "$PWD/evidence/2026-12-13/berlin_overview.rviz"
```

이 명령의 15조건을 L로 실행 완료했다는 뜻은 아닙니다. 저장된 15조건 결과는 이전 기준선 코드입니다. GPU가 없으면 `--gpu-render`를 빼고 WSLg 소프트웨어 렌더링으로 실행할 수 있습니다. 렌더링 조건이 다른 결과는 구분합니다.

일반 Ubuntu X11/XWayland에서 직접 앱을 띄우는 예시입니다. 실습실 PC의 이 실행 경로는 추가 작동 확인이 필요합니다.

```bash
AUTH_FILE="${XAUTHORITY:-$HOME/.Xauthority}"
test -n "$DISPLAY" && test -r "$AUTH_FILE" && docker run --init -it --network none -e DISPLAY -e ROS_DOMAIN_ID=87   -e XAUTHORITY=/tmp/forza-xauth   -v "$AUTH_FILE:/tmp/forza-xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro   misys:berlin_jiwon_l bash
```

컨테이너 안에서 실행합니다. 마지막 `true`가 RViz와 공식 race manager 기록 창을 켭니다. 시드·장애물 수는 평가 조건에 맞춥니다.

```bash
bash /home/misys/final_eval/run_final_demo.sh 3 3571 '[6.082,-10.535,-1.7291]' true
```

출발 좌표는 배포된 `sim.yaml` 원본 값을 유지했습니다. 공지의 s=0.5 표현과 배포 파일의 설명 차이는 임의로 좌표를 바꿔 해결하지 않았습니다. 원본 결과는 `/home/misys/forza_ws/race_stack/race_result`, 사본과 상태는 `/home/misys/final_eval/evidence`에 남습니다.

## [변경 사항들]

- 공식180초·최대10랩과 세션 기준 기록에 맞춰 모니터링을 갱신했습니다. 첫 세션과 채점 선택 세션의 완주 수·최고·평균을 구분합니다.
- PP 속도를 경로 곡률·제동 거리·실제 조향 요구로 제한하고, LiDAR에서 계획 경로가 보이는 거리로 추가 감속합니다.
- 기존 미래 스플라인 형상을 유지하면서 현재 추정 위치에 진입을 연결하고, 막판에 도달하기 어려운 통과 방향을 걸러냅니다. 짧은 복귀 후보도 비교합니다.
- 현재 활성 구성은 PF·센서 기반 추정, 단일 Spliner, 단일 PP입니다. MPPI·TLN·CBF나 강화학습 성과로 표시하지 않습니다.
- 다중 장애물 후보M은 [주행 전 패치](experiments/multi_obstacle_pending/README.md)로 분리했습니다. 기본 설치에는 미반영했습니다.

`runtime/`은 L, `packaging/`은 설치 소스, `tools/`는 순차 시험 도구입니다. [증거 자료](evidence/2026-12-13/README.md)에 기준선 복원 정보·후보별 패치·공식 JSON·해시를 정리했습니다.

## [내부 조사가 요구되는 파일들]

`forza_trial_spliner.py`, `spline_side_fallback.py`, `evaluation_pp.py`, `path_speed_preview.py`의 제약과 연결, `evaluation_monitor.py`의 세션 집계가 주요 대상입니다. 기반은 기존 ForzaETH 수업 스택과 이전 통합본입니다. 변경분과 한계는 [날짜별 기록](../기록/2026-12-13_평가설정과안정성튜닝.md)에 남겼습니다.

Git 작성자는 이지원 / `ljw074178@naver.com`입니다. 공동 작업의 실제 담당 함수·최종 기여도 정리, 실습실 PC의 이미지 확인, 최종 영상과 발표 PDF는 아직 최종 제출 검증을 마치지 않았습니다.

## [자체 평가 결과]

L의 현재 실측은 첫 세션4랩, 선택 세션4랩, 최고13.837초, 평균14.692초, 충돌0회, 이후 정지입니다. 평균약13초와10랩을 달성한 것으로 적지 않습니다. 이전 기준선의 최신15조건 결과는 합계49랩이며10랩 달성은1조건입니다.

E의 GPU 실행에서 GT 비사용·PP 모드 감사를 통과했고 보호 파일547개가 그대로임을 확인했습니다. 해당 감사는 E 대상이며 L의 전체15조건 합격 증명으로 확대하지 않습니다. L의 설치·해시 검증은 별도 자료로 기록합니다.
