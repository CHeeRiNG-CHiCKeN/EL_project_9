#!/usr/bin/env bash
# =============================================================================
# 9조 install_final_demo.sh
#
# misys:forza_full 컨테이너에서 실행하면 misys:final_demo 와 같은 상태로 만든다.
#   bash /home/misys/install_final_demo.sh        (misys 또는 root, sudo 사용 가능)
#
# 하는 일
#   1. 팀 코드 준비: /home/misys/forza_ws/EL_project_9_juhee 가 있으면 그대로 쓰고,
#      없으면 GitHub 팀 저장소를 clone 해서 검증된 커밋(TEAM_COMMIT)으로 고정한다.
#   2. 공식 final_setting 5개 파일 확인: race_stack 이 이미 공식값이면 그대로 둔다.
#      아니면 이 스크립트 옆 final_setting/ 폴더(공식 원본 그대로)를 체크섬 확인 후 복사한다.
#   3. 필요한 apt/pip 의존성이 없을 때만 설치한다.
#   4. 팀 패키지(berlin_fast, berlin_racer)와 Berlin 지도를 race_stack 에 복사한다.
#   5. colcon 빌드 후 체크섬과 설치 결과를 검사한다.
#
# 하지 않는 일
#   - f110_gym, f1tenth_gym_ros(Gym 브리지), race_manager 소스를 수정하지 않는다.
#     (race_manager 4개 + sim.yaml 은 공식 final_setting 원본만 복사)
# =============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_USER="${RUN_USER:-misys}"
WS="${WS:-/home/misys/forza_ws/race_stack}"
TEAM_DIR="${TEAM_DIR:-/home/misys/forza_ws/EL_project_9_juhee}"
TEAM_REPO_URL="https://github.com/CHeeRiNG-CHiCKeN/EL_project_9.git"
TEAM_BRANCH="juhee/berlin-racing-stack"
TEAM_COMMIT="6ea5028522eb4b778775c3b982254b0d9c9317bc"
SRC="$TEAM_DIR/20251769 손주희"
FINAL_SETTING_DIR="${FINAL_SETTING_DIR:-$HERE/final_setting}"
STAMP="$(date +%Y%m%d_%H%M%S)"

say() { printf '\n==> %s\n' "$*"; }
die() { printf '\nERROR: %s\n' "$*" >&2; exit 1; }
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"
as_user() {
    if [ "$(id -un)" = "$RUN_USER" ]; then bash -c "$1"
    else $SUDO -u "$RUN_USER" -H bash -c "$1"; fi
}

[ -f "$WS/stack_master/setup.py" ] || die "race_stack 을 찾을 수 없음: $WS"
[ -f /opt/ros/humble/setup.bash ] || die "ROS 2 Humble 이 없음 (/opt/ros/humble)"

# ---------------------------------------------------------------------------
say "1/5 팀 코드 준비"
if [ -d "$SRC/berlin_fast" ]; then
    echo "기존 팀 폴더 사용: $SRC"
else
    command -v git >/dev/null || { $SUDO apt-get update && $SUDO apt-get install -y git; }
    as_user "git clone --branch '$TEAM_BRANCH' '$TEAM_REPO_URL' '$TEAM_DIR'"
    as_user "git -C '$TEAM_DIR' checkout -q '$TEAM_COMMIT'"
    echo "clone 완료: $TEAM_DIR @ $TEAM_COMMIT"
fi
[ -f "$SRC/final_setting.sha256" ] || die "팀 폴더에 final_setting.sha256 없음: $SRC"

# ---------------------------------------------------------------------------
say "2/5 공식 final_setting 확인"
if (cd "$WS" && sha256sum --quiet -c "$SRC/final_setting.sha256" 2>/dev/null); then
    echo "race_stack 의 final_setting 5개 파일이 이미 공식값과 같음"
else
    [ -d "$FINAL_SETTING_DIR" ] || die "공식 final_setting 파일이 필요함: $FINAL_SETTING_DIR 에 공식 원본을 두고 다시 실행"
    (cd "$FINAL_SETTING_DIR" && sha256sum --quiet -c "$SRC/final_setting.sha256") \
        || die "$FINAL_SETTING_DIR 의 파일이 공식 체크섬과 다름"
    backup="$WS/.before_final_setting_$STAMP"
    while read -r _ rel; do
        as_user "mkdir -p '$backup/$(dirname "$rel")' && cp -p '$WS/$rel' '$backup/$rel' 2>/dev/null || true"
        as_user "cp '$FINAL_SETTING_DIR/$rel' '$WS/$rel'"
        echo "복사: $rel"
    done < "$SRC/final_setting.sha256"
    echo "기존 파일 백업: $backup"
    (cd "$WS" && sha256sum -c "$SRC/final_setting.sha256")
fi

# ---------------------------------------------------------------------------
say "3/5 의존성 확인 (없을 때만 설치)"
apt_pkgs=()
for p in ros-humble-ackermann-msgs ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager \
         ros-humble-rviz2 python3-colcon-common-extensions python3-pytest; do
    dpkg -s "$p" >/dev/null 2>&1 || apt_pkgs+=("$p")
done
if [ ${#apt_pkgs[@]} -gt 0 ]; then
    echo "apt 설치: ${apt_pkgs[*]}"
    $SUDO apt-get update && $SUDO apt-get install -y "${apt_pkgs[@]}"
else
    echo "apt 의존성 모두 있음"
fi
# 검증 환경과 같은 버전. 이미 import 되는 모듈은 건드리지 않는다.
declare -A pip_pkgs=([numba]="numba==0.60.0" [scipy]="scipy==1.15.3" [numpy]="numpy==1.24.4"
                     [gymnasium]="gymnasium==0.29.1" [PIL]="Pillow" [yaml]="PyYAML")
missing=()
for mod in "${!pip_pkgs[@]}"; do
    as_user "python3 -c 'import $mod'" >/dev/null 2>&1 || missing+=("${pip_pkgs[$mod]}")
done
if [ ${#missing[@]} -gt 0 ]; then
    echo "pip 설치(--user): ${missing[*]}"
    as_user "python3 -m pip install --user ${missing[*]}"
else
    echo "Python 의존성 모두 있음"
fi
as_user "python3 -c 'import f110_gym'" >/dev/null 2>&1 || die "f110_gym 을 import 할 수 없음 (forza_full 기본 설치 확인 필요)"

# ---------------------------------------------------------------------------
say "4/5 팀 패키지와 Berlin 지도 복사"
for d in berlin_fast berlin_racer stack_master/maps/berlin; do
    if [ -e "$WS/$d" ]; then
        if diff -qr --exclude=__pycache__ --exclude=.pytest_cache "$SRC/$d" "$WS/$d" >/dev/null; then
            echo "같음, 유지: $d"; continue
        fi
        as_user "mv '$WS/$d' '$WS/$d.before_final_demo_$STAMP'"
        echo "기존 $d 를 $d.before_final_demo_$STAMP 로 옮김"
    fi
    as_user "cp -R '$SRC/$d' '$WS/$d'"
    echo "복사: $d"
done

# ---------------------------------------------------------------------------
say "5/5 빌드와 검사"
# forza_full 에 기존 빌드가 있으면 바뀐 패키지만, 없으면 의존 패키지까지 빌드한다.
if [ -f "$WS/install/f110_msgs/share/f110_msgs/package.sh" ]; then
    build_sel="--packages-select stack_master race_manager berlin_racer berlin_fast"
else
    echo "기존 빌드가 없어 의존 패키지까지 빌드함"
    build_sel="--packages-up-to stack_master race_manager berlin_racer berlin_fast"
fi
as_user "cd '$WS' && rm -rf build/berlin_fast install/berlin_fast build/berlin_racer install/berlin_racer \
    && source /opt/ros/humble/setup.bash \
    && colcon build $build_sel"
(cd "$WS" && sha256sum -c "$SRC/final_setting.sha256")
for f in obstacle_spawner report scorer; do
    cmp "$WS/utilities/nodes/race_manager/race_manager/$f.py" \
        "$WS/install/race_manager/lib/python3.10/site-packages/race_manager/$f.py" \
        || die "install 된 race_manager/$f.py 가 소스와 다름"
done
as_user "cd '$WS' && source /opt/ros/humble/setup.bash && source install/local_setup.bash \
    && ros2 pkg prefix berlin_fast >/dev/null \
    && test -f install/berlin_fast/share/berlin_fast/launch/sim.launch.py \
    && test -f install/berlin_fast/share/berlin_fast/launch/racer.launch.py \
    && python3 -c 'import berlin_fast.racer, berlin_fast.mppi'"

cat <<EOF

설치 완료. 실행 방법은 /home/misys/README.md 의 [레이스 스택 사용법] 을 따른다.
각 터미널:  cd $WS && source /opt/ros/humble/setup.bash && source install/local_setup.bash
  1) ros2 launch berlin_fast sim.launch.py rviz:=true
  2) ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=<시드> num_obstacles:=<1|3|5> plot:=true
  3) ros2 launch berlin_fast racer.launch.py
EOF
