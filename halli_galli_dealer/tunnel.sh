#!/usr/bin/env bash
# 4090 서버 -> 노트북 rosbridge 역방향 SSH 터널.
# 서버(및 host 네트워크를 쓰는 isaac-lab-team1 컨테이너)에서 ws://localhost:9091 = 노트북 rosbridge.
# 끊기면 5초 뒤 자동으로 다시 연결합니다 (Ctrl+C로 종료). 비밀번호를 물으면 입력.
SERVER="${SERVER:-kwakjs@143.248.92.54}"
REMOTE_PORT="${REMOTE_PORT:-9091}"   # 서버 쪽 포트. 9091이 끊긴 세션에 잡혀 있으면 REMOTE_PORT=9092 ./tunnel.sh
while true; do
    ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=6 \
        -o TCPKeepAlive=yes -R ${REMOTE_PORT}:localhost:9091 "$SERVER"
    echo "[tunnel] 끊김 ($(date +%T)). 5초 뒤 다시 연결"
    sleep 5
done
