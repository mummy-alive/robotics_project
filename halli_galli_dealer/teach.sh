#!/usr/bin/env bash
cd "$(dirname "$(readlink -f "$0")")"
MODE=""; case "$1" in sim|net) MODE=$1; shift ;; esac
source ./env.sh $MODE
# 위치 저장 (로봇 안 움직임).   ./teach.sh
exec python3 teach_dealer.py "$@"
