# Unitree G1 OptiTrack–ROS 2 Benchside Runbook (WP1)

1. **Windows Host (Motive 2.2):** Load calibrated 8-camera arena profile (residual <= 1.00 mm, **120 Hz**, **250 us** exposure). In **Data Streaming**, set Broadcast Frame Data = ON, Transmission Type = Unicast, Local Interface = 10.8.9.191, Up Axis = Z-Up, Rigid Bodies = ON, Ports = 1510 / 1511. Confirm all 4 bodies (1015: Front, 1016: Head_marker, 1017: Left_hand, 1018: Right_hand) track green.
2. **WSL2 Terminal 1:** Run `wp1_bridge` -> confirm `4/4 active bodies | ~120.0 Hz | 0 drops`.
3. **WSL2 Terminal 2:** Run `ros2 topic list | grep optitrack` and `wp1_hz` -> target `~120.0 Hz`.
4. **WSL2 Terminal 3:** Run `rviz_wp1` -> confirm Fixed Frame = `optitrack_world`, +Z up (`Front ~1.02 m`, `Head_marker ~1.35 m`).
5. **Benchmark:** `python3 bridge/wp1_instrument_bench.py --tag static_check --duration 30.0 --out "/mnt/c/Users/Mollia Lab/Downloads/wp1_data"`.
