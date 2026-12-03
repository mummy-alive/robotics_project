#!/usr/bin/env bash
# 노트북에서 rosbridge 실행 (port 9091). 4090 서버가 tunnel.sh 터널을 통해 접속합니다.
#   ./rosbridge.sh          이 PC 안의 ROS (driver/dealer와 같은 설정)
#   ./rosbridge.sh net      main PC 모드와 같이 쓸 때
cd "$(dirname "$(readlink -f "$0")")"
source ./env.sh "$@"
exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9091
