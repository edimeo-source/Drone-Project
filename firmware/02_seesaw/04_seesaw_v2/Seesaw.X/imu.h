/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/imu.h
 *  What    : IMU angles/rates and the IMU functions.
 *  Version : seesaw v2.0   |   Date: 2026-11-29
 *  Status  : Replaced Dec 1 by v2.1 (USB only: no Bluetooth, no PDB); the PID and commands are
 *            the same. Built from drone v3.3: same board, wiring and commands, one axis, no
 *            auto-tune. Adds sequences (Q: up to 5 angles in one recorded run), a 40 deg cutoff
 *            (the posts stop the beam at 30) and a stuck-on-a-post stop (3 s). Host tests pass
 *            (98 checks, including a simulated v2 print). Not yet built in MPLAB.
 *  Board   : PIC32MZ2048EFM144 EF Starter Kit, MPLAB X 6.15, XC32, config.bits (120 MHz SYSCLK,
 *            60 MHz PBCLK)
 * ---------------------------------------------------------------------------------------------
 *  J12 PINOUT FOR THIS VERSION  (PIC32MZ EF Starter Kit, J12 header)
 *    IMU LSM6DSO (SPI1 mode 3, CS on pin 16)
 *      3V3 pin 1   GND pin 6   SCL/SCK pin 23 (RD1)   SDA/MOSI pin 37 (RD10)
 *      SDO/MISO pin 7 (RA14)   CS pin 16 (RK1)
 *    IMU on the hub seat: X arrow ALONG THE AXLE, 'L' side toward ESC 1 -> beam angle = roll,
 *      + = LEFT arm up
 *    ESC 1 LEFT arm ... signal J12 pin 11 (RD0 -> OC1)   ground pin 14
 *    ESC 2 RIGHT arm .. signal J12 pin 12 (RF2 -> OC2)   ground pin 20
 *    ESC 3 / 4 outputs  pins 21 / 19 held at 1000 us, nothing plugged in
 *    ESC red 5 V wires . NOT connected
 *    Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
 *      VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
 *      SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
 *    Motor power ...... NO relay (v3.3): battery -> PDB -> ESCs directly; every stop = 1000
 *      us to the ESCs
 *                       (pin 33 RK4 is still driven LOW but nothing is wired to it). Pull the
 *      battery to cut motor power.
 *    PIC power ........ the laptop's USB (the 7805 failed Nov 28; nothing on pin 2)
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
 *    imu_reset_angles()  -  Starts roll and pitch from the accelerometer (gravity) and sets
 *        yaw to 0.
 *    imu_update()  -  Runs every 4 ms: reads the IMU and updates roll, pitch, yaw with the
 *        complementary filter (alpha 0.98).
 * ============================================================================================ */

#ifndef IMU_H
#define IMU_H

// Updated every 4 ms by imu_update() (called from the control interrupt).
// Signs, with the IMU's X arrow pointing to the front and Z up:
//   roll  + = left side up      pitch + = nose up      yaw + = nose turns left
// SEESAW: the IMU sits on the hub seat with its X arrow ALONG THE AXLE and its "L" side toward
// ESC 1, so roll = the beam angle and roll + = LEFT arm up. Pitch stays near 0 (the axle).
extern volatile float roll, pitch, yaw;                  // degrees
extern volatile float roll_rate, pitch_rate, yaw_rate;   // degrees per second, from the gyro
extern volatile float ax, ay, az;                        // accelerometer, g
extern volatile float temp_c;                            // chip temperature, C
extern volatile int imu_error;                           // 1 = the IMU stopped answering

void initSPI(void);
int imu_who_am_i(void);         // should be 0x6C
int initIMU(void);              // writes the settings, returns how many did NOT stick (0 = good)
int imu_calibrate(void);        // board still and level for 2 s, returns 1 if it worked
void imu_reset_angles(void);    // roll/pitch from gravity, yaw = 0
void imu_update(void);          // read + complementary filter, every 4 ms

#endif
