# 9조 final_demo (race stack)

ForzaETH 기반 레이스 스택 제출용 레포입니다. (발표 자료는 포함하지 않음)

## 팀원

| 이름 | 학번 | GitHub / git author |
|------|------|---------------------|
| 손주희 | 20251769 | CHeeRiNG-CHiCKeN / 손주희 · corel2529@gmail.com |
| 문준석 | 20251717 | junseok-dubu / 문준석 · junseogmun18@gmail.com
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
| 2026-12-09 | 이지원 | `20251739 이지원/` | 베를린 PP·Spliner 개발 후보 통합, 재설치 절차와 동일 설정의 장애물 1·3·5개 시험 결과 정리 |
| 2026-12-13 | 이지원 | `20251739 이지원/` | 최신 평가 설정·15조건 기준선과 추가 튜닝17회 기록, 현재 후보L 및 주행 전 다중 장애물 패치 분리 |
| 2026-12-14 | 이지원 | [Berlin V9](20251739%20이지원/berlin_v9/README.md) | LiDAR 기반 조향 및 속도 보정, RViz 15조건 130랩 검증 |
| | | | |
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

베를린 PP·Spliner 개발 후보의 이미지 빌드, RViz 및 race manager 실행 명령, 시드별 실험 결과는 [이지원 작업 기록 및 실행 안내](20251739%20이지원/README.md)에 있습니다.

## 디렉터리 (참고용, 담당 구역 아님)

```text
planner/      # SQP 등
controller/   # MPPI, specs, CBF
launch/       # 실행·설치 스크립트
maps/         # berlin 등
docs/         # STACK_DESIGN, git_commit_history
```
