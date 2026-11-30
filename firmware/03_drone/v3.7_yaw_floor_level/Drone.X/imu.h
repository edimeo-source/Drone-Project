/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.7_yaw_floor_level/Drone.X/imu.h
 *  What    : IMU angles, rates and the sign rules in drone terms (roll + = left side up, pitch
 *            + = nose up), whichever way the board is turned, plus the IMU functions.
 *  Version : v3.7   |   Date: 2026-11-30
 *  Status  : Replaced the same day by v3.8 (changing the throttle in flight no longer clears
 *            the integrals); everything below is in v3.8 too. With v3.5 / v3.6 the yaw tune on
 *            the floor tipped the drone onto its props. The simulator's floor can now tip (legs
 *            hold at most (m g - thrust) x L) and showed why: A,4 zeroed RC and PC (lean
 *            offsets too), the yaw auto-tune's stage 2 pushed +/-500 us (two motors at 2000
 *            us), and any yaw push adds lift ((x+y)^2+(x-y)^2 = 2x^2+2y^2). Now: in A,4 roll
 *            and pitch hold it level at 0 (P, D, lean offsets; integrals only while a side
 *            lifts), all four motors lose y^2/(2x) so the yaw push adds no lift, and the yaw
 *            auto-tune is limited to +/-200 us. Simulator: no tip-over in 16 floor runs (worst
 *            tilt 3.8 deg). Host tests pass (51 in tune_test.c). Relay as v3.6. Not yet built
 *            in MPLAB.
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
 *    ESC red 5 V wires . NOT connected (ESCs are powered by the battery/PDB)
 *    Bluefruit SPI Friend (shares SPI1 with the IMU through splitter wires)
 *      VIN pin 17 (+3.3 V: pin 2 is dead on USB power, v3.3)   GND any J12 GND pin (e.g. 9)
 *      SCK pin 23   MOSI pin 37   MISO pin 7   CS pin 40 (RJ3)   IRQ and RST not connected
 *    Motor-power relay . CH1 = J12 pin 33 (RK4), HIGH = motor power ON, LOW/reset = power cut
 *      (back in v3.6)
 *                       relay ground J12 pin 34; battery + -> relay COM -> NO -> plate + pad
 *      (ESCs); rig.h NO_RELAY 0
 *    PIC power ........ the laptop's USB (Bluefruit VIN stays on pin 17)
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
