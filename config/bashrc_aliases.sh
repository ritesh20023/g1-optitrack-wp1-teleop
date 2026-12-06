source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export WP1_REPO="$HOME/g1-optitrack-wp1-teleop"
alias wp1_bridge='bash "$WP1_REPO/bridge/run_natnet.sh" 10.8.9.191'
alias rviz_wp1='rviz2 -d "$WP1_REPO/config/wp1_view.rviz"'
alias wp1_hz='ros2 topic hz /optitrack/Front/pose'
alias wp1_bench_static='python3 "$WP1_REPO/bridge/wp1_instrument_bench.py" --tag static_clean --duration 30.0 --out "/mnt/c/Users/Mollia Lab/Downloads/wp1_data"'
alias wp1_bench_dyn='python3 "$WP1_REPO/bridge/wp1_instrument_bench.py" --tag dynamic_disturbed --duration 30.0 --out "/mnt/c/Users/Mollia Lab/Downloads/wp1_data"'
