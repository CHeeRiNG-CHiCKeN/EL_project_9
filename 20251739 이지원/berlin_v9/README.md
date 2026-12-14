# Berlin V9 주행 및 재현

20251739 이지원 | 2026-12-14

Berlin에서 완주 랩을 우선해 선택한 개인 후보입니다. [15조건 기록](evidence/V9_Berlin_15.md)과 [CSV](evidence/V9_Berlin_15.csv)를 함께 올렸습니다.

| 장애물 | 완료 랩 | 무충돌 10랩 | 충돌 횟수 | 평균(초) |
|---|---:|---:|---:|---:|
| 1개 | 46/50 | 4/5 | 1 | 14.202 |
| 3개 | 43/50 | 4/5 | 1 | 16.744 |
| 5개 | 41/50 | 2/5 | 1 | 17.931 |
| 전체 | 130/150 | 10/15 | 3 | 16.219 |

최고는 5179 시드, 장애물 1개에서 12.202초였습니다. 첫 세션의 무충돌 유효 랩만 평균에 포함했습니다. 조건별 1회씩 시험했고 충돌 후 재출발하지 않았습니다. 3회는 충돌했고 2회는 무충돌 9랩에서 180초가 지났습니다.

## 구현과 출처

신윤수님의 [Spliner와 C++ PP 제어기, PP와 TLN 전환 코드](../../20233095신윤수/code)를 기반으로 사용했습니다. native_overlay에는 시험에 쓴 소스와 설정을 보관했습니다.

이지원 작업에서는 PF와 센서 기반 속도 추정을 연결하고, [guarded_mux.py](runtime/guarded_mux.py)에서 LiDAR 측정점과 후보 조향 원호 사이의 거리를 비교합니다. 회전 바깥쪽 앞 모서리에 추가 여유를 두고 가까운 벽이나 장애물에 따라 조향과 속도를 제한합니다. 전환 직후에는 실제 출력 명령에서부터 가속을 제한합니다. 조향 보정은 충돌 회피를 보장하지 않습니다.

[실행 구성](runtime/final_eval.launch.py)은 신윤수님 Spliner, NUC2 PP, TLN 및 guarded_mux를 사용합니다. 속도 배율은 0.70입니다. runtime에는 이전 실험의 비활성 파일도 포함돼 있어 실행 경로는 launch 파일을 기준으로 확인합니다.

## Ubuntu에서 실행

이 디렉터리에서 Docker와 수업 이미지 misys:forza_full, 교수님이 배포한 원본 지도와 평가 파일을 사용합니다. WSLg와 GPU 가속이 있는 환경에서 실행했습니다. 두 입력 경로는 실제 위치를 지정하세요.

```bash
bash rebuild.sh
python3 prepare_installer.py /path/to/berlin-map.zip /path/to/final_setting.tar.gz
docker build --pull=false --network=none -t misys:berlin_v9 .
python3 run_team_evaluation.py --output "$PWD/runs" --image misys:berlin_v9 \
  --runtime "$PWD/runtime" --native-overlay "$PWD/native_overlay" \
  --seeds 3571 8623 6259 7919 5179 --counts 5 3 1 \
  --gui --gpu-render --rviz-config "$PWD/berlin_overview.rviz"
```

빌드 산출물은 Git에 포함하지 않습니다. rebuild.sh는 임시 컨테이너에서 controller_cpp와 ofc를 빌드합니다. [기준 해시](evidence/native_expected.json)와 다른 제어기 바이너리는 경고를 출력합니다. 측정 당시 이미지에는 같은 소스와 런타임을 복사했습니다. 새 시험은 새 출력 디렉터리를 지정하세요.
