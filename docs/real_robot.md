# Real robot bring-up

**This firmware has never run on hardware.** Six geared motors can injure you and break the robot.

## Parts assumed
ESP32-S3 DevKitC, SN65HVD230 CAN transceiver, MPU6050, 6 CubeMars AK-style motors (classic MIT CAN mode),
motor battery with fuse, and a power e-stop. If your parts differ, do not flash this with torque enabled.

## Wiring
| ESP32 | Goes to |
|---|---|
| GPIO4 / GPIO5 | transceiver TXD / RXD |
| GPIO8 / GPIO9 | MPU6050 SDA / SCL |
| GPIO7 | normally-closed switch to GND |
| 3V3, GND | transceiver and IMU |

CAN is one daisy chain with 120 ohm at both ends; ESP32 ground joins motor battery ground.
The big red e-stop must cut MOTOR POWER itself. The GPIO7 switch is only an extra software stop.

## Check the mechanics first
- The code assumes each knee motor turns the knee 1:1. The CAD has a parallel link: if your knee motor drives
  the knee through a linkage, you need a conversion in `mit_motor.h` before enabling torque.
- Balance gains (`esp32_brain/brain.h`) were tuned for the simulated masses and dimensions. Re-tune for yours.

## Bring-up, in order
1. Set a unique CAN ID (1-6) on each motor, and enable the motor CAN timeout in the vendor tool.
2. Edit `config.h`: IDs and the P/V/T ranges from your motor's manual. Keep `ENABLE_TORQUE 0`.
3. Flash: `cd firmware/robot && pio run -t upload && pio device monitor`. Keep still at boot.
   Expect `can=1 imu=1 torque=0`.
4. IMU: upright, az is about +9.8. Lean forward, pitch goes positive. Turn left, gz goes positive.
5. Motors (move by hand): positive hip = thigh swings back; positive knee = shank swings back
   (bending normally reads negative); positive wheel speed = rolling forward. Fix with `sign`.
6. Zero: with each leg straight down, set `zero` to the raw motor angle so the joint reads 0.
7. Hang the robot on a stand, wheels off the ground, legs free. Set `ENABLE_TORQUE 1`, reflash, arm.
   Test the e-stop before anything else. Tilt the body forward: wheels must drive forward.
8. On the floor with a slack safety tether, hands clear. Raise `WHEEL_SCALE` and `LEG_KP` in small steps.
   At 0.3 wheel scale it will probably not balance yet.

## ROS 2 (Ubuntu + Jazzy)
    mkdir -p ~/ws/src && cp -r ros2/wheeled_biped_robot ~/ws/src/
    cd ~/ws && source /opt/ros/jazzy/setup.bash && rosdep install --from-paths src -y --ignore-src
    colcon build && source install/setup.bash
    ros2 run wheeled_biped_robot bridge --ros-args -p port:=/dev/ttyACM0

    ros2 topic pub --once /arm std_msgs/msg/Bool "{data: true}"
    ros2 topic pub --once /arm std_msgs/msg/Bool "{data: false}"
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.3

## Not on the real robot
Jumping, skating, obstacle autopilot and the RL policy are simulation only. They rely on true speed, contact
and terrain data that this hardware does not measure.
