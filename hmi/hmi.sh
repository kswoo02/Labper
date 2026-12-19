#!/usr/bin/env bash
# HMI 실행: 어느 폴더에서 실행해도 된다.   ./hmi.sh
R="$(dirname "$(realpath "$0")")/.."
[ -f "$R/labper/install/local_setup.bash" ] && source "$R/labper/install/local_setup.bash"      # 작업 실행 액션 (labper_msgs). 빌드 안 했으면 토픽으로 보냄
cd "$(dirname "$(realpath "$0")")" && exec python3 main.py "$@"
