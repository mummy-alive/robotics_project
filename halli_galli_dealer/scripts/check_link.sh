#!/usr/bin/env bash
# Lab Exercise 24 (step 3). From Ubuntu (WSL): can Linux reach the controller?
#   ./scripts/check_link.sh                 # uses $ROBOT_IP (default 192.168.137.100)
#   ./scripts/check_link.sh 192.168.137.100
IP="${1:-${ROBOT_IP:-192.168.137.100}}"
echo "--- network interfaces seen by Linux"
ip -4 -br addr | grep -v "^lo"
echo "--- ping $IP"
ping -c 3 -W 1 "$IP" && P=ok || P=fail
echo "--- TCP port 12345 (DRCF, used by the ROS 2 driver)"
nc -z -w 2 "$IP" 12345 && T=ok || T=fail
echo
echo "ping: $P   port 12345: $T"
[ "$P" = ok ] && [ "$T" = ok ] && echo "ready for: ./scripts/launch_driver.sh real" || \
  echo "not ready: check cable, Windows IP (Exercise 23) and .wslconfig (networkingMode=mirrored)"
