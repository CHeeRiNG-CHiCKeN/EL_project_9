# 9조 final_demo (race stack)

ForzaETH 기반 레이스 스택 제출용 레포입니다. (발표 자료는 포함하지 않음)

## 팀원

| 이름 | 학번 | GitHub / git author |
|------|------|---------------------|
| 손주희 | 20251769 | CHeeRiNG-CHiCKeN / 손주희 · corel2529@gmail.com |
| 문준석 | 20251717 | junseok-dubu / junseok moon · junseogmun18@gmail.com |
| 이지원 | 20251739 | ljw074178 / 이지원 · ljw074178@naver.com |
| 신윤수 | 20233095 | GCB0802 / 신윤수 · gimpocityboy@gmail.com |

## 기여도 (구역 고정 없음)

역할 폴더를 나누지 않고, **전원 스택 전반을 수정**한다.  
기여도 증빙은 **본인 git 계정 커밋** + 아래 기록 + (필요 시) 함수 담당 주석으로 한다.

### 커밋 규칙

- 각자 **본인 이름/이메일**로 커밋·푸시한다.
- 한 커밋 = 한 사람 작업. 여러 사람 변경을 한 커밋에 섞지 않는다.
- 메시지 형식: `<모듈>: <한줄 요약> (<이름>)`  
  예: `sqp: berlin emergency_offset 조정 (손주희)`  
  예: `mppi: stall grace after wall (문준석)`  
  예: `launch: berlin map install 스크립트 (이지원)`
- 공백·줄바꿈·주석만 바꾼 커밋은 기여도로 치지 않는다.
- 마감 직전 1명이 전체 코드를 몰아 올리지 않는다.

### 같은 파일을 같이 수정할 때

- 가능하면 **커밋을 분리**한다 (함수/블록 단위).
- 한 파일 안 함수 담당이 다르면 함수 바로 위에 표시한다.  
  예: `# plan_ot 함수는 신윤수 담당`

### 변경 로그 (커밋과 함께 한 줄씩)

| 날짜 | 이름 | 주요 파일 | 한줄 요약 |
|------|------|-----------|-----------|
| 2026-12-09 | 이지원 | `20251739 이지원/` | 베를린 PP·Spliner 개발 후보 통합, 재설치 절차와 동일 설정의 장애물 1·3·5개 시험 결과 정리 (**최종 미포함**: PP+Spliner+Particle Filter 후보) |
| 2026-12-13 | 신윤수 | `20233095신윤수/` (팀 저장소 main 브랜치) | 다중 장애물 Spliner 확장(`spline_planner.py`), PP 라이다 반발 조향(`controller_manager_cpp.cpp`), drive_mux·TLN 전환 로직(`drive_mux.py`, `tln_mux_launch.xml`) 구현 및 9회 검증 (**최종 미포함**: mux 기반 제어기 전환 후보) |
| 2026-12-13 | 문준석 | `20251717 문준석/berlin_bench/run_berlin_benchmark.py` (팀 저장소 main 브랜치) | 시드 6259·7919·3571·5179·8623 × 장애물 1·3·5개, 180초·최대 10랩, 충돌 시 `/initialpose` 자동 재발행으로 세션을 이어가는 벤치마크 매트릭스 러너 작성. **최종 스택 반영**: 이 5시드×3조건 매트릭스와 자동 재출발 평가 방식은 최종 자체 평가(`evaluate.py`/`sessions.py`/`summarize.py`, 15조건 구조)에 그대로 쓰였음. 다만 이 커밋에 포함된 `f1tenth_shield_mppi` 스택 자체와 그 결과 수치는 **최종 미포함** |
| 2026-12-13 | 손주희 | `20251769 손주희/` | Berlin LiDAR 스캔 정합 위치 추정(`ScanLocalization`) + 격자 경로(`LatticePlanner`) + 잔차 MPPI(`ResidualMPPI`)로 전체 레이스 주행, 세션 평가와 오프라인 실행 절차 정리 |
| | | | |

### 제출용 git 히스토리 뽑기

각자 실행 후 `docs/git_commit_history.txt`에 붙인다.

```bash
git log --stat --author="손주희"
git log --stat --author="문준석"
git log --stat --author="이지원"
git log --stat --author="신윤수"
```

## 실행

**최종 제출 스택**: [Berlin MPPI 실행 및 검증 안내](20251769%20손주희/README.md) — 플래너 1개(LatticePlanner) + 제어기 1개(Residual MPPI)로 전체 레이스를 주행합니다.
최종 자체 평가에 쓰인 5시드×장애물 1·3·5개 매트릭스와 충돌 시 자동 재출발 방식은 벤치마크 러너(팀 저장소 main 브랜치 `20251717 문준석/berlin_bench/run_berlin_benchmark.py`)의 평가 구조를 그대로 따릅니다.

아래는 최종 스택에는 포함되지 않은 개발 후보 기록입니다.

- 베를린 PP·Spliner 개발 후보: [작업 기록 및 실행 안내](20251739%20이지원/README.md)
- 다중 장애물 Spliner + drive_mux·TLN 전환 후보: 팀 저장소 main 브랜치 `20233095신윤수/README.md`
- Berlin shield_mppi CPU 벤치마크 스택과 결과: 팀 저장소 main 브랜치 `20251717 문준석/README.md`

## 디렉터리 (참고용, 담당 구역 아님)

```text
planner/      # SQP 등
controller/   # MPPI, specs, CBF
launch/       # 실행·설치 스크립트
maps/         # berlin 등
docs/         # STACK_DESIGN, git_commit_history
```
