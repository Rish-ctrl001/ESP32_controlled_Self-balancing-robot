# ROBO-CORE SBR

A two-wheeled **self-balancing robot** built on an ESP32. It balances on its own from power-on, keeps animated eyes blinking on an OLED, and can be driven forward, backward, left and right from a phone over its own Wi-Fi network.

> **Status: untested on hardware.** The firmware has been written and reviewed but not yet run on a real robot. Expect to tune the PID gains and flip a few polarity settings on first run (see [First run](#first-run-checklist)).

## Features

- **Autonomous balancing.** The balance loop runs in its own FreeRTOS task (core 1, 200 Hz). It starts at power-on and does not depend on Wi-Fi, the app or the OLED.
- **Push recovery.** Continuous PID control from the first fraction of a degree, with a gyro-weighted filter that trusts the accelerometer less while the robot is being shoved.
- **Fall handling.** Past 40 degrees from upright the motors cut. Stand the robot up and hold it still for about 0.7 s and it starts balancing again by itself.
- **Phone control.** The robot hosts a Wi-Fi access point and a web page with drive buttons and eye controls. If the app disconnects, the robot stands still and keeps balancing.
- **Animated eyes.** Automatic random blinking on a 128x64 OLED, with happy, angry, sad, sleep and love faces.
- **Live tuning page.** Change Kp, Ki, Kd and the balance trim without re-flashing, and save them to flash.
- **Wheel test.** Spin each wheel briefly from the tuning page to check wiring and direction before balancing.
- **Self-recovery from sensor glitches.** If the IMU stops responding, the motors cut and the I2C bus is re-initialised until it comes back.

## Hardware

| Part | Qty | Notes |
|---|---|---|
| ESP32 DevKit V1 | 1 | Arduino-ESP32 core 3.x |
| MPU6050 (GY-521) | 1 | Gyro and accelerometer, own I2C bus |
| TB6612FNG motor driver | 1 | |
| N20 geared motors | 2 | Check the voltage rating (see [Power](#power)) |
| 5 V buck converter | 1 | Powers the ESP32 from the battery |
| OLED 128x64, SSD1306 | 1 | Optional |
| 2S Li-ion pack (7.4 V) | 1 | With a power switch |
| Capacitor 470-1000 uF | 1 | Across VM and GND at the TB6612 |
| Fuse 2-3 A | 1 | Recommended, on the battery positive wire |

## Wiring

All grounds are one common ground (battery negative).

### Signals

| ESP32 pin | Goes to |
|---|---|
| G18 | MPU6050 SDA |
| G19 | MPU6050 SCL |
| G21 | OLED SDA |
| G22 | OLED SCL |
| G25 | TB6612 PWMA (left motor speed) |
| G26 | TB6612 AIN1 |
| G27 | TB6612 AIN2 |
| G33 | TB6612 PWMB (right motor speed) |
| G32 | TB6612 BIN1 |
| G14 | TB6612 BIN2 |
| G13 | TB6612 STBY |

The MPU6050 and the OLED are on **separate I2C buses** on purpose, so slow OLED updates can never delay the balance loop's sensor reads.

### Power

| From | To |
|---|---|
| Battery + | Switch, then the buck converter IN+ and the TB6612 **VM** |
| Buck OUT+ (5 V) | ESP32 **VIN** |
| ESP32 **3V3** | MPU6050 VCC, OLED VCC, TB6612 **VCC** |
| Battery - | Buck GND, TB6612 GND, ESP32 GND, MPU6050 GND, OLED GND |
| TB6612 AO1 / AO2 | Left motor (Motor A) |
| TB6612 BO1 / BO2 | Right motor (Motor B) |

Important:

- **Set the buck converter to 5.0 V with a multimeter before connecting it to the ESP32.** Many modules ship set to a different voltage.
- **Never feed the 7.4 V battery straight into VIN.** The onboard regulator overheats.
- Ground the TB6612 at the battery negative rather than through the ESP32's GND pin, so motor current does not flow through the ESP32 board.
- Fit the capacitor close to the TB6612's VM and GND pins.
- If your N20 motors are rated 6 V, 7.4-8.4 V is high for them. Lower `MAX_PWM` in the sketch (for example to 200).

## Software setup

1. Install the **Arduino IDE** (2.x).
2. Add ESP32 support: **Boards Manager** -> install **esp32 by Espressif Systems**, version **3.x**.
3. Install the **U8g2** library from the Library Manager. (`WiFi`, `WebServer`, `Wire` and `Preferences` come with the ESP32 core.)
4. Put `robo_core_sbr.ino` in a folder named `robo_core_sbr` (the folder name must match the sketch name).
5. Select the board **ESP32 Dev Module** and the right COM port.
6. Upload. Open the Serial Monitor at **115200 baud** and tap the **EN** button once to see the boot messages.

If you have no OLED, set `USE_OLED` to `0`. If your OLED is an SH1106 instead of an SSD1306, set `OLED_IS_SH1106` to `1`.

## First-run checklist

Do all of this with the **wheels off the ground**, holding the robot.

1. **Serial Monitor.** It should print `MPU6050 found at 0x68`.
2. **Wheel test.** Connect to the robot's Wi-Fi, open `http://192.168.4.1/tune` and press the wheel test buttons. "Forward" must spin that wheel in the direction that would catch a forward fall. If not, flip `MOTOR_L_DIR` or `MOTOR_R_DIR` (or both).
3. **Angle sign.** Tilt the robot forward and watch `angle` on the tuning page. It must go **positive**. If not, set `ANGLE_SIGN = -1`.
4. **Angle zero.** Upright and still, the angle should read about 0. If it is far off, check `TILT_ABOUT_Y` (board mounting) or use the **trim** value for small offsets.
5. **Balancing state.** Hold the robot upright and still for about 1 s. The state changes to **balancing**. Tilt it forward: both wheels should spin forward.
6. Only then tune the gains (below) and try standing it on the floor.

## Using the app

1. On your phone, connect to the Wi-Fi network **ROBOT-ESP32** (password **robot1234**).
2. If the phone says there is no internet and offers to switch networks, choose to **stay connected**. Turning off mobile data helps.
3. Open `http://192.168.4.1` in the browser (type the `http://`).
4. **Hold** the arrow buttons to drive. Release to stop.
5. Use the eye buttons to change the face. Blink triggers a single blink.

Driving only works while the robot is **balancing**. Forward and back make the robot lean slightly to move, left and right add a speed difference between the wheels. In Chrome, "Add to Home screen" gives you an app-like icon.

## Tuning

Open `http://192.168.4.1/tune`. Changes apply live. **Apply + Save** stores them in flash, so press it only while holding the robot (a flash write can briefly stall the balance loop).

The control law is `output = Kp x tilt + integral + Kd x tilt speed`.

1. Start with `Ki = 0` and `Kd = 0`. Raise **Kp** until the robot oscillates quickly, then back off by about 30%.
2. Add **Kd** until the oscillation settles.
3. Add a little **Ki** last, to remove a slow drift in lean.
4. Use **trim** to cancel a steady lean (the angle at which it actually balances).

Starting values: `Kp 22`, `Ki 15`, `Kd 0.9`, `trim 0`. These are guesses and must be tuned for your robot.

## Configuration reference

Constants at the top of `robo_core_sbr.ino`:

| Name | Default | Meaning |
|---|---|---|
| `ANGLE_SIGN` | 1 | Set to -1 if leaning forward gives a negative angle |
| `MOTOR_L_DIR`, `MOTOR_R_DIR` | 1 | Set to -1 to reverse a wheel |
| `TURN_SIGN` | 1 | Set to -1 if Left/Right turn the wrong way |
| `TILT_ABOUT_Y` | 1 | MPU6050 mounted flat: 1 leans about the board's Y axis, 0 about X |
| `FALL_LIMIT` | 40 | Degrees from upright where the motors cut |
| `RESUME_ANGLE` / `RESUME_RATE` / `RESUME_HOLD_MS` | 6 / 25 / 700 | How close, how still and how long before balancing restarts |
| `MOTOR_DEADBAND` | 30 | Minimum PWM that makes the N20s move |
| `MAX_PWM` | 255 | PWM ceiling, lower it for 6 V motors |
| `MOVE_LEAN_DEG` | 2 | Lean used for forward/back commands |
| `TURN_PWM` | 60 | Wheel speed difference for turning |
| `CMD_TIMEOUT_MS` | 400 | The robot stops driving if no app command arrives for this long |
| `TEST_PWM` / `TEST_MS` | 110 / 600 | Strength and length of a wheel test pulse |
| `AP_SSID` / `AP_PASS` | ROBOT-ESP32 / robot1234 | Wi-Fi name and password |

## HTTP endpoints

| Endpoint | Purpose |
|---|---|
| `/` | Drive and eyes page |
| `/tune` | Tuning page with live readout and wheel test |
| `/api/status` | JSON: state, angle, rate, output |
| `/api/move?x=&y=` | Drive command, each value -1 to 1 |
| `/api/mode?v=` | Face: `happy`, `angry`, `sad`, `sleep`, `love`, `blink` |
| `/api/tune?kp=&ki=&kd=&trim=[&save=1]` | Read or set the gains |
| `/api/test?w=1..4` | Wheel test: left fwd, left back, right fwd, right back (not while balancing) |

## Troubleshooting

**The app shows "IMU fault".** The ESP32 cannot read the MPU6050. Check that SDA is on G18 and SCL on G19, VCC on 3V3 and GND on ground, and that the joints are firm. The Serial Monitor tells you whether the sensor answers at 0x68 or 0x69. If it answers at 0x69, set `MPU_ADDR` to `0x69` or tie the AD0 pin to GND.

**The OLED shows nothing.** Confirm SDA on G21 and SCL on G22. Run a simple I2C scanner on those pins; the OLED normally appears at 0x3C. If it is found but the screen stays blank or garbled, switch `OLED_IS_SH1106`.

**The ESP32 gets hot or its LED is dim.** Disconnect power immediately. Likely causes are 7.4 V going into VIN, a buck converter that was never set to 5 V, a short on 3V3, or an OLED/MPU6050 connected with reversed power pins. Test the ESP32 alone on USB, then add parts one at a time, checking for heat after each. Do not power the ESP32 from USB and the buck at the same time.

**The wheels spin the wrong way when the robot tilts forward.** Flip `MOTOR_L_DIR` and `MOTOR_R_DIR` (both if both are wrong).

**The angle goes the wrong way.** Set `ANGLE_SIGN = -1`.

**The robot oscillates wildly or falls straight away.** Lower Kp, then raise Kd, and check the wheel directions first.

**The phone drops the Wi-Fi.** Choose to stay connected when it warns about no internet, and use `http://192.168.4.1` explicitly.

## Known limitations

- **No wheel encoders**, so the robot balances but slowly drifts across the floor. Adding encoders and a position/speed loop is the natural next step.
- **Push recovery depends on the motors.** Motor torque, battery voltage, body height and tuning decide the largest tilt it can recover from, typically around 10-20 degrees for a small N20 robot.
- **Assumes the MPU6050 is mounted flat** (chip face up). A vertically mounted board needs a different axis mapping.
- **Untested on hardware.** Treat all default gains and polarity settings as a starting point.

## Safety

- Run the first tests with the wheels off the ground and your fingers clear of them.
- Check polarity of the battery, the capacitor and the buck converter before switching on.
- Keep the buck converter's output verified at 5.0 V.
- Add a fuse on the battery positive wire.
- Charge and store Li-ion packs responsibly and never leave a charging pack unattended.

## Files

```
robo_core_sbr/
  robo_core_sbr.ino   firmware
  README.md           this file
```

