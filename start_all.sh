#!/usr/bin/env bash
# Start every node needed for a blackjack game in one terminal window, one tab per node.
# Usage: ./start_all.sh            (run from anywhere)
#
# Each tab stays open after its node exits, so errors can still be read.
# Ctrl+C in a tab stops that node; close the window to stop everything.

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$WS/$(basename "${BASH_SOURCE[0]}")"

# "Tab title|command". The arm and deal server are listed first so they are
# up before game logic, so a round can start as soon as game logic is ready.
NODES=(
    "Arm|ros2 run arm_kinematics arm_kinematics"
    "Deal server|ros2 run deal_card_action_server action_server"
    "Camera|ros2 run camera camera"
    "Card detection|ros2 run card_detection cd_node"
    "Game logic|ros2 run game_logic game_logic"
    "Player input|ros2 run player_input player_input"
    "Computer Control|ros2 run computer_control computer_control"
)

# --- Inside a tab: run node number $2, then keep the tab open --- #
if [ "$1" = "--run" ]; then
    entry="${NODES[$2]}"
    title="${entry%%|*}"
    cmd="${entry#*|}"
    sleep "$(( $2 / 2 ))"   # stagger startup slightly so nodes come up in the order listed
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"
    echo ">>> $cmd"
    $cmd
    echo
    echo "[$title exited]"
    exec bash
fi

# --- Normal launch: open one window with a tab per node --- #
if [ ! -f "$WS/install/setup.bash" ]; then
    echo "No install/setup.bash found. Run 'colcon build' in $WS first."
    exit 1
fi

TABS=()
for i in "${!NODES[@]}"; do
    title="${NODES[$i]%%|*}"
    # -e (one command per tab) is deprecated but is the only way to give each tab
    # its own command in a single gnome-terminal call; "--" only works for one tab
    TABS+=(--tab --title="$title" -e "bash '$SCRIPT' --run $i")
done

gnome-terminal --window "${TABS[@]}" 2>/dev/null

echo "Started ${#NODES[@]} nodes in one terminal window (one tab each)."
echo "Start a round with:  ros2 service call /start_game std_srvs/srv/Trigger"
