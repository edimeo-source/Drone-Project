/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.9_usb_only/Drone.X/imu.h
 *  What    : IMU angles, rates and the sign rules in drone terms (roll + = left side up, pitch
 *            + = nose up), whichever way the board is turned, plus the IMU functions.
 *  Version : v3.9   |   Date: 2026-12-01
 *  Status  : CURRENT. The drone is just the PIC32 kit + IMU (powered by the laptop's USB), the
 *            4 ESCs and motors, and the battery through the frame's power plate. rig.h NO_RELAY
 *            1 and the new NO_BLE 1 (bluefruit.c becomes empty functions, pin 40 is not
 *            touched): every command, the heartbeat and the data go over USB. The PIDs, tuners
 *            and safety checks are the same as v3.8. Host tests pass (12 suites; the Bluetooth
 *            driver test builds a NO_BLE 0 copy) and the whole firmware links on the PC. Not
 *            yet built in MPLAB, not yet flown.
 *  Board   : PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK,
 *            60 MHz PBCLK)
 * ---------------------------------------------------------------------------------------------
 *  J12 PINOUT FOR THIS VERSION  (PIC32MZ EF Starter Kit, J12 header)
 *    IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
 *      3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
 *      SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
 *    IMU mount (v3.4): flat, chip side up, X arrow -> RED (right) arms, Y arrow -> front
 *      (rig.h IMU_X_POINTS 'R')
 *    ESC 1 front-left .. signal J12 pin 11 (RD0 -> OC1)   ground pin 14
 *    ESC 2 front-right . signal J12 pin 12 (RF2 -> OC2)   ground pin 20
 *    ESC 3 back-left ... signal J12 pin 21 (RF4 -> OC3)   ground pin 25
 *    ESC 4 back-right .. signal J12 pin 19 (RF5 -> OC4)   ground pin 30
 *    ESC red 5 V wires . NOT connected (the ESCs are powered by the battery through the
 *      frame's power plate)
 *    Motor power ...... NO relay, NO PDB (v3.9): battery -> the frame's power plate -> the 4
 *      ESCs
 *                       every stop = 1000 us to the ESCs; pull the battery to cut motor power
 *    PIC32 + IMU power  the laptop's USB, which is also the only link (PC tuner v11; no
 *      Bluetooth: rig.h NO_BLE 1)
 *    Free J12 pins .... 17 and 40 (old Bluefruit), 33 and 34 (old relay)
 *    PC serial (PuTTY / PID tuner) . UART2 over the J11 USB port, 115200 baud
 *      pins 8 (RG6) and 10 (RB14) are the PC link: never wire them, never press SW3
 *    Kit LEDs LED1-3 = RH0-RH2   SW1 = RB12   SW2 = RB13
 * ---------------------------------------------------------------------------------------------
 *  FUNCTIONS DECLARED HERE
 *    initSPI()  -  Sets up SPI1 (pin remaps, mode, clock speed) and the chip-select pin for
 *        this version's wiring.
 *    imu_who_am_i()  -  Reads the WHO_AM_I register (an LSM6DSO always answers 0x6C).
 *    initIMU()  -  Resets the LSM6DSO and writes every setting, reading each one back.
 *        Returns how many did not stick (0 = all good).
 *    imu_calibrate()  -  Averages the IMU while the drone sits still and level to find the
 *        gyro and accel offsets (retries if it moved).
 *    imu_reset_angles()  -  Starts roll and pitch from gravity, in drone axes (rig.h
 *        IMU_X_POINTS), and sets yaw to 0.
 *    imu_update()  -  Runs every 4 ms: imu_read_sample() (the professor's imu()), then
 *        imu_calc() (calc()); checks WHO_AM_I once a second.
 *    imu_calc()  -  The math on the last sample (the professor's calc()): chip axes ->
 *        drone axes, rates (roll = turn about the front axis, pitch = minus the turn about the
 *        left axis), then the 98 / 2 complementary filter and yaw.
 *    imu_mount_text()  -  Returns the IMU mount in words (e.g. 'X arrow -> RIGHT (red
 *        arms), Y arrow -> front') for the start-up lines.
 * ============================================================================================ */

#ifndef IMU_H
#define IMU_H

// Updated every 4 ms by imu_update() (called from the control interrupt).
// Signs, in DRONE terms (front = the end away from the battery, white arms left, red arms right):
//   roll  + = left (white) side up      pitch + = nose up      yaw + = nose turns left
// These hold whichever way the IMU board is turned: rig.h IMU_X_POINTS says where its X arrow
// points, and imu.c turns the chip's X and Y into front and left (v3.4).
extern volatile float roll, pitch, yaw;                  // degrees
extern volatile float roll_rate, pitch_rate, yaw_rate;   // degrees per second, from the gyro
extern volatile float ax, ay, az;                        // accelerometer, g, in the CHIP's own X Y Z
extern volatile float temp_c;                            // chip temperature, C
extern volatile int imu_error;                           // 1 = the IMU stopped answering

void initSPI(void);
int imu_who_am_i(void);         // should be 0x6C
int initIMU(void);              // writes the settings, returns how many did NOT stick (0 = good)
int imu_calibrate(void);        // board still and level for 2 s, returns 1 if it worked
void imu_reset_angles(void);    // roll/pitch from gravity, yaw = 0
void imu_update(void);          // every 4 ms: imu_read_sample() then imu_calc()
void imu_calc(void);            // the math on the last sample: drone axes + complementary filter
char *imu_mount_text(void);     // "X arrow -> RIGHT (red arms)" etc., for the start-up lines

#endif
