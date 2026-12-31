<div align="center">

# SCOUT Joystick Lab — AgileX SCOUT 2.0 Teleop

*Raspberry Pi research prototype for dual-STS3215 joystick teleoperation, web CAD preview, and ROS 2 integration on an AgileX SCOUT 2.0.*

[![HARDWARE](https://img.shields.io/badge/HARDWARE-RASPBERRY%20PI%20%C2%B7%20STS3215-10B981?style=for-the-badge&logo=raspberrypi&logoColor=white)](#preview-your-hardware-without-driving)
[![ROBOT](https://img.shields.io/badge/ROBOT-AGILEX%20SCOUT%202.0-0EA5E9?style=for-the-badge)](#first-run-on-the-pi)
<br/>
[![ROS 2](https://img.shields.io/badge/MIDDLEWARE-ROS%202%20HUMBLE-7C3AED?style=for-the-badge&logo=ros&logoColor=white)](#ros-2-integration)
[![STATUS](https://img.shields.io/badge/STATUS-RESEARCH%20PROTOTYPE-F59E0B?style=for-the-badge)](#first-run-on-the-pi)

</div>

---

Raspberry Pi research prototype for an **unoccupied** AgileX SCOUT 2.0. Use a secured test stand with wheels clear for initial checks. Keep an independent emergency stop accessible. This is experimental software with no safety certification or onboard validation.

## First run on the Pi

Use system Python 3.10+ on Linux. For ROS, use the Python environment matching your ROS installation. The original SCOUT ROS 2 driver was checked on its humble branch. Compatibility with other branches and Pi OS images needs testing.

~~~bash
sudo apt update
sudo apt install python3-serial
python3 scout.py
~~~

On the Pi open http://127.0.0.1:8766 or forward the port from the laptop with
~~~bash
ssh -N -L 8766:127.0.0.1:8766 USER@PI_HOST
~~~
Open the same URL on the laptop. Leave the tunnel running. Only one dashboard tab should be open. Use Ctrl+C between modes. Drag the measured pad in demo. The CAD is rendered by the browser. Reversing a model view never changes driving direction.

## Preview your hardware without driving

Keep the base drive isolated. Connect the two STS3215 servos through the Waveshare adapter by USB, with their own appropriate power supply. Pitch ID 1, roll ID 2, position mode, torque off, 1 Mbps. Identify the actual Waveshare port separately from any USB-CAN adapter.

~~~bash
ls -l /dev/serial/by-id/
python3 -m serial.tools.list_ports -v
PORT=/dev/ttyUSB0  # replace with verified path, preferably by-id
python3 scout.py "$PORT"
~~~

1. Resolve any interrupted midpoint procedure in the original project first. The old Windows run reported pitch near 2048 and roll near 3941 after a partial update. Do not reuse the old COM6 zeros, delete the pending record or repeat EEPROM writes blindly. This new repo cannot see the old pending file.
2. Select Calibrate, centre the grip and Capture zero. Slowly sweep both axes in both directions. Return to neutral and Save travel. Local joystick_calibration.json binds to the exact port path. Use that same path on restart.
3. Check every direction and centre repeatedly. Forward should give positive m/s and right negative rad/s. Use --reverse-pitch or --reverse-roll if required and keep the same flags in drive mode. Wrapped differences use 4096 ticks per revolution and each side has its own scale. Check continuity through zero. Check the springs reliably return to the 8% deadband.
4. The amber circle shows requested velocity, not measured vehicle motion. Preview sends no ROS messages. The SCOUT page never writes servo registers. For the original PID, servo torque, Home, CSV and keyboard bench tests use python3 panel.py demo or python3 panel.py "$PORT" --quiet separately with the drive physically isolated. Never run the bench panel with the robot active.

## ROS 2 integration

Install [ugv_sdk](https://github.com/westonrobot/ugv_sdk) and [scout_ros2](https://github.com/westonrobot/scout_ros2) following their instructions. Source ROS and your workspace in both terminals. Use a supported GPIO Zero backend for your Pi and a separate normally open momentary switch connected between a free BCM input and ground with internal pull-up. Verify pin assignment against your carrier. BCM 17 below is an example. This switch is a software input, not an emergency stop.

~~~bash
sudo apt install python3-gpiozero
ip -details link show can0
ros2 launch scout_base scout_base.launch.py
~~~

Check the adapter and firmware first. The SDK documents SocketCAN at 500000 bit/s. No automatic CAN changes are made. In the other terminal check that the intended driver subscribes to geometry_msgs/msg/Twist on /cmd_vel and no other velocity publishers are active. Isolate the ROS network. A subscriber count alone cannot identify the base or verify CAN health.

~~~bash
ros2 topic info /cmd_vel -v
python3 scout.py "$PORT" --drive --switch-bcm 17
~~~

Live mode publishes zero even when disarmed. Centre with switch released, select Enable base, then hold the switch at neutral before moving. Release to stop and disarm. Space, Escape and losing browser focus request stop. After a fault inspect hardware and restart. Speed caps are 0.10 m/s and 0.25 rad/s with ramp limits of 0.20 m/s^2 and 0.50 rad/s^2. Neutral and stop requests bypass ramping. The physical joystick is the sole live steering input. Servo torque must stay off so motor movement cannot steer the robot.

The publisher checks sample age (150 ms), loop gaps (150 ms), browser heartbeat (350 ms), and subscriber presence. It cannot guarantee stopping if Linux, DDS, CAN, the driver or the process fails. Verify an independent downstream command timeout and hardware stop before floor testing. With wheels clear, test switch release, browser loss, unplugged joystick, publisher failure and CAN loss. Do not proceed if wheels continue to turn or restart unexpectedly. No passenger use.

## Tests

~~~bash
python3 -m unittest -q
node test_twin.js
~~~

Run with port 8766 free. Tests exercise the simulated dashboard, CAD, bench controller, signed travel and gate logic. They do not operate GPIO, ROS, CAN or a physical robot.
