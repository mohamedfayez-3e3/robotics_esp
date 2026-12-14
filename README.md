# robotics_esp

ESP32 + micro-ROS (ROS 2 Jazzy, Wi-Fi UDP) + PCA9685 16-channel servo driver.

## Wiring (ESP32-WROOM-32 / esp32dev)

| PCA9685 | Connection |
| --- | --- |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| VCC | 3.3 V |
| GND | Common ground: ESP32 and servo supply |
| V+ | Separate regulated servo power supply, sized for the servo voltage and stall current |

PCA9685 address: `0x40`. PWM frequency: 50 Hz. Never power the servos from the ESP32.

## ROS interface

- Subscribe: `/arm/servo_cmd` — `std_msgs/msg/Int16MultiArray`, exactly six joint angles in degrees (not radians or raw 0–180 degree servo angles), empty layout and zero data offset.
- Publish: `/arm/esp_status` — `std_msgs/msg/String`, connection status only (not a confirmation of mechanical position or PCA9685 health).
- Serial monitor: 115200 baud, received and clamped target angles.

Order: base, shoulder, elbow, wrist pitch, wrist roll, gripper (PCA9685 channels 0–5).

Initial calibration: servo angle = 90 + joint angle; joint range -90 to +90 degrees, except gripper -45 to +45. Pulse mapping: 1000–2000 us. Edit the joints table and pulse constants in `src/main.cpp` to match actual hardware, servo ratings and URDF limits.

## Build and run

Set Wi-Fi and agent IP in the existing configuration in `src/main.cpp`. Do not commit real Wi-Fi credentials to a public repo.

```sh
pio run
pio run -t upload
pio device monitor
```

On the ROS 2 machine (separate terminal):
```sh
source /opt/ros/jazzy/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
```

After connection, test with the servos mechanically unloaded or horns removed and external power readily disconnectable:
```sh
ros2 topic echo /arm/esp_status
# In another terminal, send the initial safe neutral pose only after calibration:
ros2 topic pub --once /arm/servo_cmd std_msgs/msg/Int16MultiArray "{data: [0, 0, 0, 0, 0, 0]}"
ros2 topic pub --once /arm/servo_cmd std_msgs/msg/Int16MultiArray "{data: [5, 0, 0, 0, 0, 0]}"
```

No home-angle command is issued at startup; the first valid message establishes the initial setpoints immediately because real joint positions are unknown. Later setpoints are slew limited to 120 deg/s at nominal 20 ms intervals. This is open-loop command shaping, not measured servo speed or position. On agent loss, firmware restarts as before; PCA9685 may retain PWM if separately powered. This is not an emergency-stop system. Verify the physical calibration and provide an independent safe stop before operating an assembled arm. If PCA9685 is missing at startup, commands are ignored until a reboot with it connected.
