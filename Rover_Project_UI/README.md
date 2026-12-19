# Rover

| Folder | Runs on | What it is |
|---|---|---|
| `rover_client/` | Laptop | Rust app: shows rover status, drives with W A S D |
| `rover_ws/` | Raspberry Pi 5 | ROS 2 Jazzy workspace: everything on the robot |

```
laptop app  <--WebSocket over Tailscale-->  rosbridge  <--ROS topics-->  rover_drive   -->  H-bridge  -->  2 drive motors
                                                                         rover_arm     -->  PCA9685   -->  6 arm servos
                                                                         rover_camera  <--  USB webcam
```

The laptop does not need ROS. `rosbridge` on the Pi translates between the app's
JSON messages and ROS topics.

## Laptop

```bash
cargo run -p rover_client -- ws://PI_TAILSCALE_IP:9090
cargo test
```

## Pi

### Install, once

On Ubuntu Server 24.04, after installing ROS 2 Jazzy (`ros-jazzy-ros-base`):

```bash
sudo apt install ros-jazzy-rosbridge-suite ros-dev-tools libclang-dev i2c-tools v4l-utils
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh   # Ubuntu's own Rust is too old
```

### Turn on the hardware, once

1. Add these lines to the end of `/boot/firmware/config.txt`:

   ```
   dtparam=i2c_arm=on
   dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
   ```

2. Add this to the end of the single line in `/boot/firmware/cmdline.txt`, after a space.
   Without it, the motors would keep running if the drive program crashed, so
   `rover_drive` refuses to use them:

   ```
   pinctrl_rp1.persist_gpio_outputs=n
   ```

3. Give yourself access to the hardware, then reboot. Run this from this folder:

   ```bash
   sudo groupadd -f gpio
   sudo usermod -aG gpio,i2c,video $USER
   sudo cp rover_ws/setup/99-rover.rules /etc/udev/rules.d/
   echo i2c-dev | sudo tee /etc/modules-load.d/i2c-dev.conf
   sudo reboot
   ```

4. Check it worked:

   ```bash
   i2cdetect -y 1                                              # shows 40 once the servo board is wired
   cat /sys/module/pinctrl_rp1/parameters/persist_gpio_outputs # shows N
   ls /dev/v4l/by-id/                                          # shows the webcam
   v4l2-ctl -d /dev/video0 --list-formats-ext                  # must list MJPG
   ```

### Build and start

```bash
cd rover_ws
source /opt/ros/jazzy/setup.bash
CARGO_BUILD_JOBS=2 colcon build --executor sequential   # keeps the build within 4 GB of RAM
source install/setup.bash
ros2 launch rover_bringup rover.launch.py address:=$(tailscale ip -4)
```

Without `address:=...`, rosbridge only accepts connections from the Pi itself.
**It has no password: anyone who can reach that address can drive the rover.**

After changing a `.msg` file, delete `build/rover_drive` and `build/rover_arm` and build
again, so the Rust types are regenerated. Then update `rover_client/src/messages.rs`.

## Wiring

All grounds must be joined: Pi, servo supply, motor battery.

| Servo board (PCA9685) | Connect to |
|---|---|
| `VCC` | Pi 3.3 V, pin 1. Not 5 V |
| `GND` | Pi ground, pin 6 |
| `SDA` / `SCL` | Pi pin 3 / pin 5 |
| `V+` | 6 V servo supply, never the Pi |
| Channels 0 to 5 | base, shoulder A, shoulder B, elbow A, gripper, elbow B |

Six servos can draw about 17 A if they all stall. Feed them from thick wires or a bus
bar, not through the board.

| Motor board (TB6612FNG) | Connect to |
|---|---|
| `VM` | 12 V battery through a fuse. 13.5 V at most, so disconnect it to charge |
| `VCC` | Pi 3.3 V, pin 17 |
| `GND` | Battery ground and Pi ground, pin 14 |
| `PWMA` / `PWMB` | GPIO 12, pin 32 / GPIO 13, pin 33 |
| `AIN1` / `AIN2` | GPIO 23, pin 16 / GPIO 24, pin 18 |
| `BIN1` / `BIN2` | GPIO 27, pin 13 / GPIO 22, pin 15 |
| `STBY` | GPIO 25, pin 22 |
| `AO1`, `AO2` / `BO1`, `BO2` | Left motor / right motor |

Each channel handles 1.2 A continuously and 3.2 A for an instant. Check the motors'
stall current before relying on this board.

## First run with real hardware

Both drivers start as `simulated`, which prints and moves nothing. Change them one at a
time in `rover_ws/src/rover_bringup/config/rover.yaml`, then build again.

**Add a physical power switch for the motors and another for the servos first.** The
servo board keeps holding its last position even if the Pi crashes, so only cutting the
power releases the arm.

### Motors: `motor_driver: tb6612`

1. Measure the rover and replace the placeholder `wheel_separation` and `max_wheel_speed`.
2. Lift the wheels off the ground. Drive forward; if a wheel turns backward, set its
   `_reversed` setting to `true`.
3. Check the wheels stop when you release the key, close the app, and turn off the
   laptop's WiFi.
4. While holding W, run `pkill -9 rover_drive` on the Pi. The wheels must stop. If they
   don't, do not drive the rover.

### Arm: `servo_driver: pca9685`

Don't run this and `rover-arm/pi/arm_test.py` at the same time.

1. Take the horn screws out, so the servos turn without moving the arm.
2. Start the node, then switch on the servo supply and press Centre in the app. Servos
   can't report their position, so this first move is a sudden jump.
3. Move each joint a little. Check that it goes the way `sign_` describes in
   `rover.yaml`, and that both servos of a pair agree; adjust `sign_` and `trim_`.
4. Fit the horns at the centre position, support the arm, and repeat.

Every move after that is slow and smooth, and moves that would overload the base servo
are refused. If the servo supply has been off, support the arm before switching it back
on: the servos snap to their last position.

## Topics

| Topic | Type | From | To |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | app | `rover_drive` |
| `/drive/status` | `rover_msgs/DriveStatus` | `rover_drive` | app |
| `/arm/command` | `rover_msgs/ArmCommand` | app | `rover_arm` |
| `/arm/status` | `rover_msgs/ArmStatus` | `rover_arm` | app |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rover_camera` | app |
| `/chamber/status` | `rover_msgs/ChamberStatus` | nothing yet | app |
| `/battery/drive`, `/battery/chamber` | `sensor_msgs/BatteryState` | nothing yet | app |

## Still to build

- `rover_chamber`: compressor, ejector, door and object counter
- Battery voltage measurement
- Object detection (YOLO), and its boxes over the live view
- For navigation: wheel encoders and `/odom`, an IMU, a depth camera or lidar, and a URDF
