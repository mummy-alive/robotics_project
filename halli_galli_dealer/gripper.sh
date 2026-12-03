#!/usr/bin/env bash
cd "$(dirname "$(readlink -f "$0")")"
MODE=""; case "$1" in sim|net) MODE=$1; shift ;; esac
source ./env.sh $MODE
# 그리퍼만.   ./gripper.sh init|open|close|half
exec python3 gripper.py "$@"
