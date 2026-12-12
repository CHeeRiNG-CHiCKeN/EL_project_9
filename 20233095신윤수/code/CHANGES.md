# team9 변경 코드 정리 (2026-12-13 기준)

- 원본: 연구실 이미지 `misys:forza_full` (ForzaETH race_stack). 경로는 `~/forza_ws/race_stack/` 기준입니다.
- 이 폴더에 **파일로 들어 있는 것**은 4개입니다. 새로 만들었거나 크게 바꾼 파일입니다. 찾기 쉽도록 한 폴더에 모았고, 워크스페이스에서의 원래 위치는 아래 표의 경로입니다. 나머지는 한두 줄만 바꿨기 때문에 바꾼 줄을 아래에 적었습니다.
- md5는 이 폴더의 파일 기준입니다. 컨테이너 파일과 다르면 그 파일에 다른 수정이 더 들어가 있다는 뜻입니다.

## 요약

| # | 파일 | 종류 | md5 / 바뀐 줄 |
|---|---|---|---|
| 1 | `planner/local_planners/spline_planner/spline_planner/spline_planner.py` | 재작성 + 기본값 수정 | `234f7a1b…` |
| 2 | `controller_cpp/src/controller_manager_cpp.cpp` | 기능 추가 | `0af751da…` |
| 3 | `ofc/ofc/drive_mux.py` | 새 파일 | `93c6edbe…` |
| 4 | `~/shared_dir/team9_mux/tln_mux_launch.xml` | 새 파일 | `46bc07c0…` |
| 5 | `ofc/setup.py` | 1줄 | `drive_mux` 실행 항목 주석 해제 |
| 6 | `controller_cpp/launch/controller_launch.xml` | 1줄 | `/drive` → `/drive_pp` remap 추가 |
| 7 | `perception/perception/tracking.py` | 1줄 (351행) | `noMemoryMode` 기본값 False → True |
| 8 | `utilities/nodes/speed_scaler/speed_scaler/speed_scaler.py` | 1줄 (16행) | `global_limit` 기본값 0.5 → 0.7 (실제로는 9번 값이 적용됨) |
| 9 | `stack_master/maps/berlin/speed_scaling.yaml` | 1줄 | `global_limit` 0.50 → 0.70 |
| 10 | `stack_master/config/NUC2/l1_params.yaml` | 1줄 | `t_clip_max` 6.0 → 2.0 (**적용 여부 확인 필요**) |
| 11 | `stack_master/config/SIM/l1_params.yaml` | 1줄 | `t_clip_max` → 2.0. 실제 차종이 NUC2라서 효과 없음 |

교수님 평가 설정 파일(race_manager의 yaml·scorer·spawner·report, SIM `sim.yaml`)은 우리 변경이 아니어서 이 목록에 넣지 않았습니다.

---

## 1. spline_planner.py (스플라이너)

원본 ForzaETH 파일을 기반으로 다시 작성했습니다.

**원본 버그 수정**
- 한 주기에 예외가 나면 노드가 죽던 문제: try/except로 감싸서 로그만 남기고 계속 돌게 했습니다(`[spliner] exception in cycle`).
- 시작할 때 launch/yaml 파라미터가 내부 변수에 반영되지 않던 문제: 시작 시 `dyn_param_cb`를 한 번 호출합니다.
- latency 토픽의 메시지 타입 오류를 고쳤습니다(`Float32(data=...)`).

**회피 경로 생성**
- 앞쪽 장애물 최대 `max_obs`개를 한 경로로 묶습니다. 레이스라인에서 `obs_traj_tresh` 안, 앞 10 m 안의 장애물이 대상입니다. 좌우 조합 2^n개를 모두 시도합니다.
- 회피 거리를 **장애물별로** `evasion_dist`에서 `evasion_step` 단위로 `evasion_min`까지 줄입니다. 트랙 경계나 급커브에 걸린 지점 근처의 장애물만 줄입니다.
- 탈락 조건은 세 가지입니다.
  - 모든 장애물과 `obs_margin` 미만
  - 트랙 경계와 `spline_bound_mindist` 미만
  - 반경 `path_r_min` 미만
- 검사 대상 장애물은 차 중심 1 m 뒤부터입니다. 옆을 지나는 장애물이 `% L` 계산 때문에 빠지던 버그를 고쳤습니다. 경로는 차 뒷부분(`cur_s − 0.3`)부터 검사합니다.
- 통과 가능한 후보 중 최대 곡률이 가장 작은 것을 고르고, 같으면 회피 거리 합이 큰 것을 고릅니다.
- 지금 경로와 새 경로가 차 앞 `switch_win`(0.3 m)에서 `switch_tol`(3 cm) 이내로 겹칠 때만 바꿉니다. 지금 경로가 막혔을 때는 즉시 바꿉니다.
- **장애물 기억**: 지금 경로가 피하고 있는 장애물은 차가 지나갈 때까지 기억합니다. 여러 프레임의 범위는 합칩니다.
- 회피 경로 속도를 √(`evasion_alat_max`/κ) 이하로 제한하고, 그 앞에서 `evasion_brake`로 감속합니다.
- 통과 가능한 경로가 없으면 `/planner/avoidance/blocked`(Float32MultiArray `[막힘, 장애물 s_end, d, 트랙길이]`)를 냅니다. drive_mux가 이 신호를 씁니다.
- 후보 경로를 `/planner/avoidance/candidates`에 색으로 표시합니다.
  - 초록: 선택 또는 유지
  - 파랑: 통과 가능
  - 빨강: 트랙 경계에 걸림
  - 주황: 장애물에 걸림
  - 분홍: 급커브
  - 자홍: fallback
- 최소 위반 경로(fallback)는 `use_fallback`이 false라서 쓰지 않습니다.

**sed로 바꾼 기본값 (93~107행, 151행)**

| 항목 | 이전 | 현재 |
|---|---|---|
| `pre_apex_0/1/2` | −4.0 / −3.0 / −1.5 | **−3.0 / −2.0 / −1.0** |
| `post_apex_0/1/2` | 2.0 / 3.0 / 4.0 | **1.0 / 2.0 / 3.0** |
| `evasion_dist` | 0.55 | **0.6** |
| `evasion_step` | 0.10 | **0.05** |
| `evasion_step` 허용 범위 | 0.1~8.0 | **0.01~1.0** (0.05가 범위 밖이라 노드가 죽던 문제 수정) |
| `obs_traj_tresh` | 0.3 | **0.8** |
| `spline_bound_mindist` | 0.25 | **0.15** |
| `max_obs` | 3 | **5** |

"넓은 쪽 우선(`wide_first`)"은 만들었다가 **되돌려서 포함하지 않았습니다.**

## 2. controller_manager_cpp.cpp (PP 컨트롤러 관리자)

- `/scan` 구독을 다시 켰습니다. 원본에서는 주석 처리돼 있었고, SensorDataQoS로 받습니다.
- **라이다 반발 조향·감속** (`react_bias_()`)
  - 차체 옆과 앞 `react_ahead` 안의 라이다 점마다 압력을 계산합니다: `p = ((react_dist − gap)/react_dist)² × w_long`. gap은 차체 옆면에서 점까지의 거리입니다.
  - 좌우 각각 가장 큰 압력을 쓰고, `조향 += react_gain × (오른쪽 − 왼쪽)`으로 가까운 쪽의 반대로 꺾습니다. 그리고 `속도 ×= 1 − react_slow × 압력`으로 감속합니다.
  - 레이스라인에서 `react_d_min`(0.15 m) 넘게 벗어났을 때만 작동합니다(0.1 m에 걸쳐 서서히 켜짐). TRAILING에서는 꺼집니다.
- 파라미터와 기본값: `react_gain` **0.30**(원래 0.10), `react_dist` **0.30**(원래 0.20), `react_ahead` 1.0, `react_slow` 0.5, `react_d_min` 0.15, `react_lidar_x` 0.27. 실행 중에 바꿀 수 있습니다.
- PP 본체(`pp.cpp`)는 원본 그대로입니다.

## 3. drive_mux.py (새 파일, ofc 패키지)

PP와 TLN을 둘 다 켜 두고, 출력만 골라서 `/drive`로 보냅니다.
- 입력: PP `/drive_pp`, TLN `/drive_tln`, 스플라이너 막힘 신호, `/car_state/frenet/odom`
- **PP → TLN**: 막힘 신호가 `blocked_cycles`(2)번 연속이고, 막는 장애물이 `trigger_dist`(10 m) 안에 있을 때
- **TLN → PP**: 그 장애물이 차 뒤 `pass_margin`(0.3 m)으로 넘어가고, 막힘 해제가 `unblocked_cycles`(2)번 연속일 때. TLN을 최소 `min_tln_time`(0.3 s) 쓴 뒤에 판단합니다. 또는 `tln_timeout`(10 s)이 지나면 돌아갑니다.
- TLN 속도 상한 `tln_speed_max` 2.0, 전환 혼합 `blend_time` 0.2 s, 입력이 `stale_timeout` 0.1 s 넘게 끊기면 정지
- 현재 모드를 `/drive_mux/mode`로 냅니다. `enabled:=false`면 PP만 통과시킵니다.
- 종료할 때 RCLError가 출력되지만 주행에는 영향이 없습니다. 수정본은 적용하지 않았습니다.

## 4. tln_mux_launch.xml (새 파일)

TLN(`tln_inference`)을 `drive_topic:=/drive_tln`, `drive_publish_enabled:=true`로 띄우고 drive_mux도 같이 띄웁니다. 실행: `ros2 launch ~/shared_dir/team9_mux/tln_mux_launch.xml`

## 5~11. 한 줄 수정

| 파일 | 바뀐 내용 | 이유 |
|---|---|---|
| `ofc/setup.py` | `#"drive_mux = ofc.drive_mux:main",` → 주석 해제 | `ros2 run ofc drive_mux`가 실행되게 함 |
| `controller_cpp/launch/controller_launch.xml` | `exec="controller_manager_cpp"` 노드에 `<remap from="/drive" to="/drive_pp"/>` 추가 | PP 출력을 drive_mux로 보냄. **drive_mux 없이는 차가 움직이지 않음** |
| `perception/perception/tracking.py` 351행 | `self.noMemoryMode = False` → `True` | 매번 `ros2 param set` 하던 값을 기본으로 |
| `speed_scaler.py` 16행 | `declare_parameter('global_limit', 0.5)` → `0.7` | launch에서 9번 yaml이 덮어써서 실제 효과는 없음 |
| `maps/berlin/speed_scaling.yaml` | `global_limit: 0.50` → `0.70` | 베를린 속도 상한. 실제로 적용되는 값 |
| `config/NUC2/l1_params.yaml` | `t_clip_max: 6.0` → `2.0` | PP 전방 주시 거리 상한. 컨트롤러는 `racecar_version`(기본 NUC2) 폴더를 읽음 |
| `config/SIM/l1_params.yaml` | `t_clip_max` → `2.0` | 처음에 잘못 고친 곳. 효과 없음 |

## 컨테이너 파일과 맞는지 확인

```bash
R=~/forza_ws/race_stack
md5sum $R/planner/local_planners/spline_planner/spline_planner/spline_planner.py   # 234f7a1b...
md5sum $(find $R -name controller_manager_cpp.cpp -path '*src*' -not -path '*/build/*')  # 0af751da...
md5sum $(find $R -name drive_mux.py -not -path '*/build/*' -not -path '*/install/*')  # 93c6edbe...
grep -n "drive_mux" $(find $R -name setup.py -path '*ofc*' -not -path '*/build/*')
grep -n "drive_pp" $(find $R -name controller_launch.xml -not -path '*/build/*' -not -path '*/install/*')
grep -n "self.noMemoryMode = " $R/perception/perception/tracking.py
grep -n "global_limit" $R/stack_master/maps/berlin/speed_scaling.yaml
grep -n "t_clip_max" $R/stack_master/config/NUC2/l1_params.yaml $R/stack_master/config/SIM/l1_params.yaml
```
