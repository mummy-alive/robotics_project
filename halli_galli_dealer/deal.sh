#!/usr/bin/env bash
cd "$(dirname "$(readlink -f "$0")")"
MODE=""; case "$1" in sim|net) MODE=$1; shift ;; esac
source ./env.sh $MODE
# 배분 신호 보내기.   ./deal.sh [sim|net] [next|A|B|reset|status]
exec ./scripts/send_deal.sh "$@"
