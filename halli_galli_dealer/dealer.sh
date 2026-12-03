#!/usr/bin/env bash
cd "$(dirname "$(readlink -f "$0")")"
MODE=""; case "$1" in sim|net) MODE=$1; shift ;; esac
source ./env.sh $MODE
# 배분 프로그램.   ./dealer.sh [sim|net] check|smoke|action|goto|run ...
#   ./dealer.sh check            ./dealer.sh smoke --full
#   ./dealer.sh sim smoke        ./dealer.sh net run
#   ROS_DOMAIN_ID=7 ./dealer.sh net run
exec python3 dealer.py "$@"
