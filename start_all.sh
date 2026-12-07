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
    # Use the sourced distro if there is one, otherwise whichever ROS is installed (e.g. a different one on the Pi)
    ros_setup="/opt/ros/$ROS_DISTRO/setup.bash"
    [ -n "$ROS_DISTRO" ] && [ -f "$ros_setup" ] || ros_setup="$(ls /opt/ros/*/setup.bash 2>/dev/null | head -n 1)"
    source "$ros_setup"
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

START_HINT="Start a round with:  ros2 service call /start_game std_srvs/srv/Trigger"

# On a desktop: one gnome-terminal window, one tab per node
if [ -n "$DISPLAY$WAYLAND_DISPLAY" ] && command -v gnome-terminal > /dev/null; then
    TABS=()
    for i in "${!NODES[@]}"; do
        title="${NODES[$i]%%|*}"
        # -e (one command per tab) is deprecated but is the only way to give each tab
        # its own command in a single gnome-terminal call; "--" only works for one tab
        TABS+=(--tab --title="$title" -e "bash '$SCRIPT' --run $i")
    done

    if gnome-terminal --window "${TABS[@]}"; then
        echo "Started ${#NODES[@]} nodes in one terminal window (one tab each)."
        echo "$START_HINT"
        exit 0
    fi
    echo "gnome-terminal failed, falling back to tmux."
fi

# Over SSH (no display) there are no windows to open, so use tmux: one tmux window per node
if ! command -v tmux > /dev/null; then
    echo "No display and tmux is not installed. Install it with:  sudo apt install tmux"
    exit 1
fi

SESSION=blackjack
if tmux has-session -t "$SESSION" 2> /dev/null; then
    echo "Nodes already running in tmux session '$SESSION'. Attach with:  tmux attach -t $SESSION"
    echo "Or stop them first with:  tmux kill-session -t $SESSION"
    exit 1
fi

for i in "${!NODES[@]}"; do
    title="${NODES[$i]%%|*}"
    if [ "$i" -eq 0 ]; then
        tmux new-session -d -s "$SESSION" -n "$title" "bash '$SCRIPT' --run $i"
    else
        tmux new-window -t "$SESSION" -n "$title" "bash '$SCRIPT' --run $i"
    fi
done
tmux select-window -t "$SESSION:0"

echo "Started ${#NODES[@]} nodes in tmux session '$SESSION' (one window each)."
echo "  Switch window: Ctrl+B then 0-$(( ${#NODES[@]} - 1 )) (or n / p)   Detach: Ctrl+B then d"
echo "  Reattach: tmux attach -t $SESSION   Stop everything: tmux kill-session -t $SESSION"
echo "$START_HINT"
sleep 2

# Attach right away (or switch to it if this is already running inside tmux)
if [ -n "$TMUX" ]; then
    tmux switch-client -t "$SESSION"
else
    tmux attach -t "$SESSION"
fi
