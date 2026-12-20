#!/usr/bin/env bash
# 두 PC 에 새 코드를 한 번에 적용한다. 로봇 PC 에서 실행한다. 로봇을 움직이지 않는다.
#   ./deploy.sh check     확인만 (아무것도 안 바꿈)
#   ./deploy.sh           적용: pull -> 빌드 -> 웹 서버·수집기 다시 켜기 -> 버전 확인
# 작업 중이거나 코드 폴더(CODE)에 커밋 안 된 수정이 있으면 아무것도 하지 않고 멈춘다. 문서·기록의 수정은 막지 않는다
# (받을 내용과 겹치면 git pull 이 스스로 멈추고, 수정한 내용은 그대로 남는다).
# web_runner 와 HMI 는 사람이 켠 것이라 건드리지 않고, 다시 켜야 하면 알려 준다.
# 관제 PC 비밀번호는 ssh 가 한 번 묻는다 (저장하지 않음). 주소가 바뀌면: RD2_CONTROL=사용자@주소 ./deploy.sh
set -uo pipefail
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" || exit 1
CONTROL="${RD2_CONTROL:-rokey@172.24.1.217}"
REPO="${RD2_CONTROL_REPO:-project/R_D2}"
WS="$PWD/../ws_dsr/install/setup.bash"
CODE="labper/src backend frontend hmi deploy.sh"
MODE="${1:-apply}"
case "$MODE" in check|apply) ;; *) echo "쓰는 법: ./deploy.sh [check]"; exit 2;; esac

say() { echo "[적용] $*"; }
die() { echo "[멈춤] $*" >&2; exit 1; }

TMP=$(mktemp -d) || exit 1
far() { ssh -o ControlPath="$TMP/ssh" "$CONTROL" "cd ~/$REPO && $1"; }
trap 'ssh -o ControlPath="$TMP/ssh" -O exit "$CONTROL" 2>/dev/null; rm -rf "$TMP"' EXIT

state() {      # 웹 서버가 아는 상태 한 값. 못 물으면 빈 글
    far "curl -s -m 4 localhost:8000/api/state" 2>/dev/null | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
    print({"busy": d["state"] in ("running", "connecting") or bool(d["external"]) or d["estop_pending"], "runner": d["runner"], "state": d["state"],
           "web": d.get("versions", {}).get("web", ""), "robot": d.get("versions", {}).get("robot", "")}[sys.argv[1]])
except Exception:
    pass' "$1"
}

idle() {       # 로봇이 쉬고 있을 때만 통과. 확인할 수 없으면 멈춘다
    local others
    others=$(pgrep -af '/lib/labper/' | grep -vE '/lib/labper/web_runner|pgrep' || true)
    [ -z "$others" ] || die "로봇 프로그램이 도는 중: $others"
    pgrep -f '/lib/labper/web_runner' >/dev/null || return 0         # web_runner 도 없으면 도는 작업이 없음
    [ "$(state runner)" = True ] || die "로봇이 쉬는지 확인할 수 없음: 웹 서버가 web_runner 를 못 봄. 로봇이 멈춰 있으면 web_runner 를 끄고 다시 실행할 것"
    [ "$(state busy)" = False ] || die "로봇이 작업 중. 끝난 뒤 다시 실행할 것"
}

# ---- 1. 확인 ----
ssh -o ConnectTimeout=8 -o ControlMaster=yes -o ControlPath="$TMP/ssh" -o ControlPersist=15m -fN "$CONTROL" || die "관제 PC($CONTROL)에 접속하지 못함"
BRANCH=$(git branch --show-current)
[ -n "$BRANCH" ] && [ "$(far 'git branch --show-current')" = "$BRANCH" ] || die "두 PC 의 브랜치가 다름"
CHANGED=$(git status --porcelain -- $CODE ':!backend/.env.example')
[ -z "$CHANGED" ] || die "로봇 PC 의 코드에 커밋 안 된 수정이 있음:
$CHANGED"
CHANGED=$(far "git status --porcelain -- $CODE ':!backend/.env.example'") || die "관제 PC 저장소를 읽지 못함"
[ -z "$CHANGED" ] || die "관제 PC 의 코드에 커밋 안 된 수정이 있음:
$CHANGED"
git fetch -q || die "GitHub 에 연결하지 못함"
[ -z "$(git log --oneline '@{u}..HEAD')" ] || die "로봇 PC 에 push 안 한 커밋이 있음. 먼저 git push"
idle
say "확인 끝: 로봇이 쉬고 있고 코드에 커밋 안 된 수정 없음 (브랜치 $BRANCH)"
OLD=$(far "git rev-parse HEAD")
if [ "$MODE" = check ]; then
    say "로봇 PC $(git rev-parse --short=8 HEAD), 관제 PC ${OLD:0:8}, GitHub $(git rev-parse --short=8 '@{u}')"
    ROBOT=$(state robot); WEB=$(state web)
    say "도는 labper 코드: 로봇 PC ${ROBOT:-모름}, 관제 PC ${WEB:-모름}"
    exit 0
fi

# ---- 2. 받기와 빌드 ----
git pull -q --ff-only || die "로봇 PC 에서 pull 하지 못함"
far "git pull -q --ff-only" || die "관제 PC 에서 pull 하지 못함"
NEW=$(git rev-parse HEAD)
[ "$(far 'git rev-parse HEAD')" = "$NEW" ] || die "두 PC 의 커밋이 다름"
say "두 PC 모두 ${NEW:0:8}"
idle
(set +u; source /opt/ros/jazzy/setup.bash; source "$WS"; cd labper && colcon build --packages-select labper_msgs labper) > "$TMP/build.log" 2>&1 \
    || { tail -20 "$TMP/build.log"; die "빌드 실패. 웹 서버는 다시 켜지 않음"; }
say "로봇 PC 빌드 끝"

# ---- 3. 다시 켜기 ----
idle
far 'bash -lic "pm2 restart rd2-collector rd2-backend" >/dev/null 2>&1' || die "웹 서버·수집기를 다시 켜지 못함"
for _ in $(seq 20); do sleep 2; s=$(state state); [ -n "$s" ] && [ "$s" != connecting ] && break; done
say "웹 서버 상태: ${s:-응답 없음}"

# ---- 4. 버전 ----
WANT=$(python3 -c 'import sys; sys.path.insert(0, "labper/src/labper"); from labper.code_version import code_version; print(code_version())')
sleep 2
ROBOT=$(state robot)
say "labper 코드: 새 버전 $WANT / 웹 서버 $(state web) / web_runner ${ROBOT:-모름}"
[ "$ROBOT" = "$WANT" ] || say "할 일: 로봇 PC 에서 ros2 launch labper labper.launch.py 를 Ctrl+C 로 끄고 다시 켤 것"
far "git diff --quiet $OLD $NEW -- hmi labper/src" || say "할 일: 관제 PC 의 HMI 를 닫고 다시 열 것"
