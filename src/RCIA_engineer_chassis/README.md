# RCIA Engineer Chassis

Pure upper-computer ROS2 chassis controller for a DJI C620/GM3508 mecanum chassis.

Confirmed target bus:

- SocketCAN interface: `can0`
- Bitrate: `1000000`
- DJI feedback IDs: `0x201`, `0x202`, `0x203`, `0x204`
- DJI command ID: `0x200`
- Command payload: four big-endian signed 16-bit current commands

The ROS package name is `rcia_engineer_chassis`; the source directory keeps the requested project name `RCIA_engineer_chassis`.

## Build and Test

From the upper-computer workspace:

```bash
colcon build --base-paths src/RCIA_engineer_chassis --packages-select rcia_engineer_chassis
colcon test --base-paths src/RCIA_engineer_chassis --packages-select rcia_engineer_chassis --ctest-args -R test_chassis_control --output-on-failure
colcon test-result --test-result-base build/rcia_engineer_chassis --verbose
```

## Dry Run

Default launch mode does not open CAN and only logs calculated current commands:

```bash
source install/setup.bash
ros2 launch rcia_engineer_chassis vr_chassis_can.launch.py dry_run:=true
```

## Real CAN Run

Only run with the wheels unloaded first:

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
source install/setup.bash
ros2 launch rcia_engineer_chassis vr_chassis_can.launch.py dry_run:=false can_interface:=can0
```

Safety defaults:

- Motion requires fresh `/pico4/left_joy` input.
- Motion requires fresh DJI feedback from all four motors unless `require_feedback:=false`.
- Holding the left trigger button, or trigger axis above threshold, enables motion.
- Menu button latches estop; A clears estop.
- Missing Joy, missing feedback, disabled trigger, or estop sends zero current.
