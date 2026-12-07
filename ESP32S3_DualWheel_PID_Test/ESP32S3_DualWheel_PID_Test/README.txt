ESP32-S3 DUAL WHEEL PID TESTER
==============================

1. PIN MAP
----------
LEFT BTS7960
  GPIO4  -> RPWM
  GPIO5  -> LPWM
  GPIO6  -> R_EN
  GPIO7  -> L_EN

LEFT ENCODER
  GPIO8  <- A (yellow)
  GPIO9  <- B (green)
  3V3    -> Encoder VCC (blue)
  GND    -> Encoder GND (black)

RIGHT ENCODER
  GPIO10 <- A (yellow)
  GPIO11 <- B (green)

RIGHT BTS7960
  GPIO15 -> RPWM
  GPIO16 -> LPWM
  GPIO17 -> R_EN
  GPIO18 -> L_EN

Both BTS7960 logic:
  ESP32 5V -> VCC of both BTS7960
  ESP32 GND -> GND of both BTS7960
  R_IS/L_IS unused.

Motor power stays separate:
  3S+ -> fuse -> switch -> B+ of both BTS7960
  3S- -> B- of both BTS7960

IMPORTANT:
  Never connect 12V to ESP32 5V or BTS7960 VCC logic pin.

2. FIRMWARE
-----------
Open folder:
  firmware/

with VS Code + PlatformIO.

Upload the project to ESP32-S3.
Serial = 115200 baud.

Current default tuning:
  Kp = 2.2
  Ki = 4.0
  Kd = 0.0
  CPR left = 1967.10
  CPR right = 1967.10 (temporary until you calibrate wheel 2)

Firmware has a serial safety timeout:
  if the PC app stops sending heartbeat for ~1.2 seconds,
  both motors are stopped.

3. PC APP
---------
Requirements:
  Python 3
  pyserial

Install:
  pip install -r requirements.txt

Run:
  python dual_wheel_pid_app.py

Workflow:
  A. Select COM port -> Connect.
  B. Choose LEFT / RIGHT / BOTH.
  C. Enter Target RPM, Kp, Ki, Kd, CPR.
  D. Press "ÁP DỤNG THÔNG SỐ" or press "CHẠY" directly.
  E. Press "DỪNG" to stop.
  F. Live RPM/PWM/Error/Encoder Count are shown in the app.

Target RPM:
  +30 -> forward command
  -30 -> reverse command

First test:
  lift BOTH wheels off the ground.

4. IF ONE WHEEL TURNS THE WRONG CHASSIS DIRECTION
------------------------------------------------
In firmware/src/main.cpp:

  constexpr bool LEFT_MOTOR_INVERT  = false;
  constexpr bool RIGHT_MOTOR_INVERT = false;

Change the corresponding side to true, rebuild and upload.

Example:
  constexpr bool RIGHT_MOTOR_INVERT = true;

5. SECOND ENCODER CALIBRATION
-----------------------------
Right CPR currently uses 1967.10 only as a temporary starting value.
After the right wheel works, rotate that wheel exactly 10 turns and
calculate:

  CPR_right = total_count / 10

Then type that value directly into the PC app's Right CPR field.

6. PID TUNING
-------------
Start with the known-good values from wheel 1:
  Kp=2.2, Ki=4.0, Kd=0.0

Suggested test sequence:
  20 RPM
  30 RPM
  40 RPM
  50 RPM

Do not tune PID while the wheel is mechanically jammed.