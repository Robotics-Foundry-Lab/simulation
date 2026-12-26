# Sourced by start_nav_*.sh: launch_nav <arguments of ros2 launch>
# Waits for the simulator, whose world may need minutes to load. Then starts Nav2, again if it gives up: its
# bt_navigator waits only 1 s for the other servers, and the lifecycle manager does not try a second time.
launch_nav() {
    local pid= try log
    set +e -m               # -m: otherwise bash starts background programs without Ctrl+C
    trap '[ -z "$pid" ] || kill -INT $pid; wait; exit 0' TERM INT
    echo "Waiting for the simulator"
    ros2 topic echo --once --qos-reliability best_effort /clock rosgraph_msgs/msg/Clock >/dev/null &
    pid=$!; wait $pid
    # On the robot the camera driver gets it. The simulator changes its camera
    ros2 topic pub --once -w 1 /sim/color_profile std_msgs/msg/String "{data: '${COLOR_PROFILE:-640x480x15}'}" >/dev/null &
    for try in 1 2 3 4; do
        log=$(mktemp)
        ros2 launch "$@" > >(tee "$log") 2>&1 &
        pid=$!
        while kill -0 $pid 2>/dev/null; do
            sleep 1
            grep -q "Managed nodes are active" "$log" && { rm -f "$log"; wait $pid; exit; }
            if [ $try -lt 4 ] && grep -q "Aborting bringup" "$log"; then
                echo "Nav2 did not start, attempt $((try + 1))"
                kill -INT $pid; wait $pid
                rm -f "$log"
                continue 2
            fi
        done
        wait $pid; exit
    done
}
