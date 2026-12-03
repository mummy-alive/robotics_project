#!/usr/bin/env bash
# Send one dealer signal (what the main PC does). Needs: source env.sh [net]
#   ./scripts/send_deal.sh            # next (순서대로)
#   ./scripts/send_deal.sh A          # 플레이어 A
#   ./scripts/send_deal.sh reset      # 다음 순서를 A로
#   ./scripts/send_deal.sh status     # 상태 보고 요청 (/dealer/status 확인)
CMD="${1:-next}"
ros2 topic pub --once /dealer/deal std_msgs/msg/String "{data: '$CMD'}"
