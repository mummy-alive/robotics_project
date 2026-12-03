#!/usr/bin/env bash
# Lab Exercise 25. Start the doosan-robot2 driver for the M0609.
#   ./scripts/launch_driver.sh virtual        # emulator in Docker, no robot
#   ./scripts/launch_driver.sh real           # robot at $ROBOT_IP over the Ethernet cable
#   ./scripts/launch_driver.sh real nogui     # without RViz (slow laptops)
# A v3.x controller needs the v3 build: DRCF_VER=3 bash -i, then run this script.
MODE="${1:-virtual}"
GUI=true; [ "$2" = nogui ] && GUI=false
source /opt/ros/humble/setup.bash
if [ "${DRCF_VER:-2}" = 3 ]; then source ~/ros2_ws/install_v3/setup.bash; else source ~/ros2_ws/install/setup.bash; fi
case "$MODE" in
  virtual) HOST=127.0.0.1
           docker info >/dev/null 2>&1 || { echo "docker is not running: sudo systemctl start docker"; exit 1; } ;;
  real)    HOST="${ROBOT_IP:-192.168.137.100}"
           nc -z -w 2 "$HOST" 12345 || { echo "no answer from $HOST:12345: run ./scripts/check_link.sh"; exit 1; } ;;
  *)       echo "usage: $0 virtual|real [nogui]"; exit 1 ;;
esac
echo "mode=$MODE host=$HOST model=m0609 DRCF_VER=${DRCF_VER:-2}"
exec ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \
    mode:=$MODE host:=$HOST port:=12345 model:=m0609 name:=dsr01 gui:=$GUI
