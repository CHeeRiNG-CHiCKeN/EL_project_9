# 2026-12-13 결과 자료

- `baseline_results.*`와 `baseline/`은 최신 공식 설정에서 이전 기준선 코드로 실행한15조건 요약·공식JSON·모니터 상태입니다.
- `screening_results.*`와 `screens/`는 완료된 추가 탐색17회의 요약·공식JSON·해시입니다. 실패도 포함했습니다. 중단한 C의 두 번째 시도는 제외했습니다.
- `baseline_reconstruction.json`은 코드 복원 정보입니다. 저장소 커밋 `1d1a70b`의 개인 `berlin/runtime/`에 `baseline_overrides/evaluation_monitor.py`를 덮고 최신 공식 설정을 적용합니다. 기존24개 파일은 해당 커밋 Git blob과 SHA-256을 비교했습니다.
- `candidate_diffs/`는 위 기준선에서 각 실행 후보로 바뀐 패치입니다. 현재 `runtime/`은 L입니다. 각 실행 JSON에 이미지·코드·설정 식별자를 남겼습니다.
- `e_gpu_screen_active_audit.json`과 `e_gpu_screen_protected_verification.json`은 E 실행 감사입니다. L의 전체 주행 감사나15조건 합격으로 대체하지 않습니다.
- `gpu_probe.json`은 실제 D3D12 렌더러 검사이며 `berlin_overview.rviz`는 표시 설정입니다.
- 단위·오프라인 검사는 주행 성능 증명이 아닙니다. 대용량 로그·지도·평가 원본·WSL디스크는 업로드하지 않았습니다.

0랩의 최고·평균은 JSON의 null이며 기록 없음을 뜻합니다. 첫 세션과 채점 선택 세션은 따로 기록했고, 수동 재출발은0회였습니다. 서로 다른 세션의 기록을 섞지 않습니다.

기준선 복원 설명은 소스 대조를 위한 것이며 현재 L용 설치기를 자동으로 기준선용으로 바꾸는 명령은 아닙니다. 각 실행의 frozen_manifest.json과 소스를 대조해야 합니다.
