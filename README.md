# ble_robot

Firmware for a small two-wheeled robot that drives itself to a goal and around obstacles, sent
its goal and tuning from a phone over Bluetooth Low Energy. Written by hand in 2020 to learn
mobile robot control. The phone app is
[ble_controller_android](https://github.com/jeffrwatts/ble_controller_android).

## Hardware

- Adafruit Feather board with Bluetooth Low Energy (Bluefruit)
- Adafruit Motor Shield driving two DC motors with wheel encoders
- Five infrared distance sensors read through an MCP3008 analog-to-digital converter
- Small OLED display and a status LED showing the current state

## How it works

- **Odometry:** wheel encoder ticks give the robot's position and heading (x, y, theta).
- **Sensors in the world frame:** each sensor's mounting position and angle is stored as a
  matrix, so its distance reading becomes a point in world coordinates.
- **Behaviors in a state machine:** go to goal, avoid obstacle, a blend of the two, follow
  wall (left or right), and stopped, with switching rules based on distance to the goal and to
  obstacles.
- **PID heading control:** steers toward the heading each behavior asks for, then converts
  that to left and right wheel speeds.
- **Motor calibration:** wheel speed was measured across motor power levels and fitted with a
  line, so the code can command a speed rather than a raw power level.
- **Bluetooth commands:** `packetParser.cpp` reads goal and tuning packets from the phone,
  checked with a checksum.

## Status

A learning project from summer 2020. Most of the commits are tuning: corner rounding, wall
sliding, and wheel speed calculation.
