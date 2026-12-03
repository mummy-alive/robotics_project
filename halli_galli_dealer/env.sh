# ROS 2 environment for the dealer. Source it (do not run it) in every terminal:
#
#   source env.sh              # 이 PC 안에서만 (ROS_LOCALHOST_ONLY=1, ~/.bashrc 기본값)
#   source env.sh net          # main PC와 통신 (ROS_LOCALHOST_ONLY=0)
#   source env.sh net 7        # main PC와 통신 + ROS_DOMAIN_ID=7
#   source env.sh sim          # 에뮬레이터: dealer_positions_sim.json 사용
#
# net 모드는 driver 터미널과 dealer 터미널 모두에서, main PC와 같은 ROS_DOMAIN_ID로.

DEALER_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash
if [ "${DRCF_VER:-2}" = 3 ]; then
    source ~/ros2_ws/install_v3/setup.bash
else
    source ~/ros2_ws/install/setup.bash
fi

unset DEALER_POSITIONS DEALER_SIM
if [ "$1" = net ]; then
    export ROS_LOCALHOST_ONLY=0
    [ -n "$2" ] && export ROS_DOMAIN_ID="$2"
elif [ "$1" = sim ]; then
    # emulator: separate position file, real positions stay untouched
    export ROS_LOCALHOST_ONLY=1
    export DEALER_POSITIONS=dealer_positions_sim.json
    export DEALER_SIM=1                 # gripper commands are printed only
else
    export ROS_LOCALHOST_ONLY=1
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

cd "$DEALER_DIR"
echo "dealer env: $DEALER_DIR  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY" \
     "positions=${DEALER_POSITIONS:-dealer_positions.json}"
