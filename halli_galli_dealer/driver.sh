#!/usr/bin/env bash
# Driver 실행.
#   ./driver.sh real             실제 로봇 (이 PC 안에서만)
#   ./driver.sh real net         실제 로봇 + main PC와 통신
#   ./driver.sh sim              에뮬레이터 + RViz
#   ... nogui                    RViz 없이 (예: ./driver.sh sim nogui)
cd "$(dirname "$(readlink -f "$0")")"
TARGET="$1"; shift
NET=""; GUI=""
for a in "$@"; do
  case "$a" in net) NET=net ;; nogui) GUI=nogui ;; *) echo "unknown option: $a"; exit 1 ;; esac
done
case "$TARGET" in
  real) source ./env.sh $NET; exec ./scripts/launch_driver.sh real $GUI ;;
  sim)  source ./env.sh sim;  exec ./scripts/launch_driver.sh virtual $GUI ;;
  *)    sed -n '2,6p' "$0"; exit 1 ;;
esac
