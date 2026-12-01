# PC PID tuner: every version

It is a Python GUI. It has:

- Kp / Ki / Kd sliders;
- a setpoint;
- live graphs;
- recorded step tests with rise time, overshoot, settling and error;
- a demo simulator that needs no board.

v1-v3 talk over the USB serial port. v4-v9 can also use Bluetooth LE. Use the version that matches the firmware
(v7 - v9 can select the axis and send roll gains, for Drone.X v3.x; v8 adds the motor adjust buttons for v3.1; v9 adds the
auto-tune box and lean offsets for v3.3 and v3.4; v10 adds the fine-tune box and yaw for v3.5 - v3.8; v11 is USB only, with Nudge T buttons, for v3.9). The seesaw has its own tuner: [`../pc_seesaw_tuner`](../pc_seesaw_tuner).

| Version | Date | Pairs with firmware |
|---|---|---|
| [`v1_serial_2026-11-11`](v1_serial_2026-11-11) | 2026-11-11 | 00 flight-controller draft, SewSaw step 0-1 |
| [`v2_serial_seesaw_2026-11-12`](v2_serial_seesaw_2026-11-12) | 2026-11-12 | seesaw single-file code, SewSaw step 2-3 |
| [`v3_serial_drone_2026-11-18`](v3_serial_drone_2026-11-18) | 2026-11-18 | Drone.X v0.1 and v0.2 (USB cable) |
| [`v4_ble_2026-11-20`](v4_ble_2026-11-20) | 2026-11-20 | Drone.X v1.0 |
| [`v5_ble_2026-11-20`](v5_ble_2026-11-20) | 2026-11-20 | Drone.X v1.1 and v1.2 |
| [`v6_ble_2026-11-23`](v6_ble_2026-11-23) | 2026-11-23 | Drone.X v2.0 |
| [`v7_ble_two_axis_2026-11-25`](v7_ble_two_axis_2026-11-25) | 2026-11-25 | Drone.X v3.0 (also runs v3.1, without the motor adjust buttons) |
| [`v8_ble_motor_adjust_2026-11-25`](v8_ble_motor_adjust_2026-11-25) | 2026-11-25 | Drone.X v3.1 / v3.2 |
| [`v9_autotune_2026-11-29`](v9_autotune_2026-11-29) | 2026-11-29 | Drone.X v3.3 and v3.4 |
| [`v10_finetune_yaw_2026-11-30`](v10_finetune_yaw_2026-11-30) | 2026-11-30 | Drone.X v3.5 - v3.8 |
| [`v11_usb_2026-12-01_CURRENT`](v11_usb_2026-12-01_CURRENT) | 2026-12-01 | Drone.X v3.9 (current; v3.5 - v3.8 over USB too) |
