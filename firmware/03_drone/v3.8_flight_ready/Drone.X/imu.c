/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.8_flight_ready/Drone.X/imu.c
 *  What    : LSM6DSO IMU on SPI1: settings, calibration, then every 4 ms the chip's X / Y
 *            turned into the drone's front / left (rig.h IMU_X_POINTS) and the complementary
 *            filter -> roll, pitch, yaw.
 *  Version : v3.8   |   Date: 2026-11-30
 *  Status  : Replaced Dec 1 by v3.9 (USB only: no relay, no Bluetooth); the flying changes are
 *            the same in v3.9. For the first flights (lift to about 2 ft and hold level). Up to
 *            v3.7 the roll / pitch / yaw integrals only ran while the soft start was done, and
 *            every new B restarted it, so each throttle nudge cleared them for a moment: 6
 *            nudges in the simulator tilted it 3.6 deg. Now they start when the soft start
 *            first reaches T and keep running until the motors stop: 0.45 deg, the same as
 *            hovering without touching T. There is no height sensor: T sets the thrust, not the
 *            height, so the guide holds 2 ft with a tether first, then with the app's T -10 /
 *            -5 / +5 / +10 buttons (app 3.4). Simulator at 2.4 lb: hover within 0.5 deg roll /
 *            pitch, 0.35 deg heading. Host tests pass (52 in tune_test.c). Relay and wiring as
 *            v3.6 / v3.7. Not yet built in MPLAB, not yet flown.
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
 *  FUNCTIONS IN THIS FILE (each has a title block above it): initSPI(), spi_xfer(),
 *    imu_write(), imu_read(), imu_read1(), imu_who_am_i(), write_check(), initIMU(),
 *    imu_read_sample(), imu_calibrate(), to_drone(), imu_mount_text(), gravity_angles(),
 *    imu_reset_angles(), imu_update(), imu_calc()
 * ============================================================================================ */

# include <p32xxxx.h>
# include <xc.h>
# include <stdio.h>
# include <math.h>
# include "imu.h"
# include "uart.h"
# include "delay.h"
# include "rig.h"

// LSM6DSO 6-axis IMU (3-axis gyroscope + 3-axis accelerometer) on SPI1.
// v3.4 (Nov 29): the bracket holds the board turned 90 deg, X arrow to the RED (right) side.
// rig.h IMU_X_POINTS says so ('R'), and imu_calc() turns the chip's X and Y into the drone's
// front and left before any angle is worked out. Before v3.4 the code assumed X = front, so
// "roll" was really the nose going up/down and "pitch" was really the sides.
// Wiring, IMU board -> J12:
//   3V3 -> pin 1     GND -> pin 6
//   SCL -> pin 23    (RD1  = SCK1, the clock)              \  each one is a splitter wire
//   SDA -> pin 37    (RD10 = SDO1, data PIC -> IMU)         >  shared with the Bluefruit
//   SDO -> pin 7     (RA14 = SDI1, data IMU -> PIC)        /   (this contact has been flaky before)
//   CS  -> pin 16    (RK1, low = talking to the IMU; the Bluefruit has its own CS on pin 40)
// Only one CS is ever low, and an unselected chip lets go of MISO, so the two can share it.

// ---- LSM6DSO registers (datasheet DS12140, section 9) ----
#define WHO_AM_I    0x0F    // always reads 0x6C on an LSM6DSO
#define CTRL1_XL    0x10    // accelerometer speed, range, filter
#define CTRL2_G     0x11    // gyro speed, range
#define CTRL3_C     0x12    // reset, BDU, address auto-increment
#define CTRL4_C     0x13    // I2C off, gyro filter on
#define CTRL6_C     0x15    // gyro filter cutoff
#define CTRL8_XL    0x17    // accelerometer filter cutoff
#define CTRL9_XL    0x18    // I3C off
#define OUT_TEMP_L  0x20    // 0x20..0x2D: temperature, gyro X Y Z, accel X Y Z (14 bytes)

// ---- the settings we write ----
#define CTRL1_XL_VAL 0x7A   // accel 833 Hz, +/-4 g, second low-pass filter (LPF2) on
#define CTRL2_G_VAL  0x74   // gyro 833 Hz, +/-500 deg/s
#define CTRL3_C_VAL  0x44   // BDU (both bytes from the same sample) + address auto-increment
#define CTRL4_C_VAL  0x06   // I2C off (SPI only) + gyro low-pass filter LPF1 on
#define CTRL6_C_VAL  0x05   // gyro LPF1 cutoff 49 Hz at 833 Hz (Table 60, FTYPE = 101)
#define CTRL8_XL_VAL 0x60   // accel LPF2 cutoff 833/45 = 18.5 Hz (Table 65, HPCF_XL = 011)
#define CTRL9_XL_VAL 0xE2   // I3C off

#define GYRO_DPS_PER_LSB 0.0175f    // +/-500 deg/s range: 17.5 millidegrees/s per count
#define ACC_G_PER_LSB    0.000122f  // +/-4 g range: 0.122 milli-g per count
#define RAD_TO_DEG       57.29578f
#define DT               0.004f     // the loop runs every 4 ms
#define ALPHA            0.98f      // complementary filter: 98% gyro, 2% gravity

#define CAL_SAMPLES 500     // 500 x 4 ms = 2 s
#define GYRO_STILL  2.0f    // deg/s: a gyro axis that moves more than this (max - min) = not still
#define ACC_STILL   0.05f   // g: same idea for the accelerometer

volatile float roll=0, pitch=0, yaw=0;
volatile float roll_rate=0, pitch_rate=0, yaw_rate=0;
volatile float ax=0, ay=0, az=0;
volatile float temp_c=0;
volatile int imu_error=0;

float gx=0, gy=0, gz=0;                 // gyro this sample, deg/s (offsets removed)
float gx_off=0, gy_off=0, gz_off=0;     // gyro offsets from calibration
float ax_off=0, ay_off=0;               // accel offsets from calibration (level reads 0)
int check_count=0;                      // counts loops between WHO_AM_I checks

// ---------------- SPI1 ----------------
// ---------------------------------------------------------------------------------------------
// void initSPI(void)
//   Sets up SPI1 (pin remaps, mode, clock speed) and the chip-select pin for this version's
//   wiring.
// ---------------------------------------------------------------------------------------------
void initSPI(void)
{
    TRISKbits.TRISK1=0;     // RK1 = CS (pin 16)
    LATKbits.LATK1=1;       // CS high = IMU not selected

    RPD10R=5;               // SDO1 -> RD10 (pin 37)
    SDI1R=13;               // SDI1 <- RA14 (pin 7)
    TRISDbits.TRISD10=0;
    TRISAbits.TRISA14=1;
    LATDbits.LATD1=1;       // SCK1 = RD1 (pin 23), clock idles high
    TRISDbits.TRISD1=0;

    SPI1CON=0;
    SPI1BRG=14;             // 60 MHz / (2 x 15) = 2 MHz (the IMU allows up to 10 MHz)
    SPI1CON=0x8060;         // ON, master, 8-bit, clock idles high (CKP = 1, CKE = 0) = SPI mode 3
}

// ---------------------------------------------------------------------------------------------
// int spi_xfer(int b)
//   One SPI1 byte out, one byte in, with a 50 us timeout that sets imu_error instead of
//   hanging.
// ---------------------------------------------------------------------------------------------
int spi_xfer(int b)         // send one byte, get one byte back at the same time
{
    unsigned int start=(unsigned int)_CP0_GET_COUNT();
    SPI1BUF=b;
    while (!SPI1STATbits.SPIRBF){
        if ((unsigned int)(_CP0_GET_COUNT()-start)>3000u){ // 50 us, not an endless ISR wait
            imu_error=1;
            return 0;
        }
    }
    return SPI1BUF;
}

// ---------------------------------------------------------------------------------------------
// void imu_write(int reg, int val)
//   Writes one LSM6DSO register over SPI (CS low, address with bit 7 = 0, value, CS high).
// ---------------------------------------------------------------------------------------------
void imu_write(int reg, int val)
{
    LATKbits.LATK1=0;       // CS low: start
    spi_xfer(reg);          // address, bit 7 = 0 means write
    spi_xfer(val);
    LATKbits.LATK1=1;       // CS high: done
}

// ---------------------------------------------------------------------------------------------
// void imu_read(int reg, unsigned char *buf, int n)
//   Reads n LSM6DSO registers in a row over SPI (bit 7 = 1 = read; the address
//   auto-increments).
// ---------------------------------------------------------------------------------------------
void imu_read(int reg, unsigned char *buf, int n)
{
    LATKbits.LATK1=0;
    spi_xfer(reg|0x80);     // address, bit 7 = 1 means read
    for (int i=0;i<n;i++){
        buf[i]=spi_xfer(0); // the address steps up by itself (auto-increment)
    }
    LATKbits.LATK1=1;
}

// ---------------------------------------------------------------------------------------------
// int imu_read1(int reg)
//   Reads one LSM6DSO register and returns its value.
// ---------------------------------------------------------------------------------------------
int imu_read1(int reg)
{
    unsigned char v;
    imu_read(reg, &v, 1);
    return v;
}

// ---------------------------------------------------------------------------------------------
// int imu_who_am_i(void)
//   Reads the WHO_AM_I register (an LSM6DSO always answers 0x6C).
// ---------------------------------------------------------------------------------------------
int imu_who_am_i(void)
{
    return imu_read1(WHO_AM_I);
}

// ---------------- settings ----------------
// ---------------------------------------------------------------------------------------------
// int write_check(int reg, int val, char *name)
//   Writes one IMU register, reads it back and prints OK or MISMATCH. 0 = OK, 1 = mismatch.
// ---------------------------------------------------------------------------------------------
// write one register, read it back, print OK or MISMATCH. Returns 0 if OK, 1 if not.
int write_check(int reg, int val, char *name)
{
    char s[80];
    int back;

    imu_write(reg, val);
    back=imu_read1(reg);
    if (back==val){
        sprintf(s, "  %-9s (0x%02X) <- 0x%02X  read back 0x%02X  OK", name, reg, val, back);
        putsU2(s);
        return 0;
    }
    sprintf(s, "  %-9s (0x%02X) <- 0x%02X  read back 0x%02X  MISMATCH", name, reg, val, back);
    putsU2(s);
    return 1;
}

// ---------------------------------------------------------------------------------------------
// int initIMU(void)
//   Resets the LSM6DSO and writes every setting, reading each one back. Returns how many did
//   not stick (0 = all good).
// ---------------------------------------------------------------------------------------------
int initIMU(void)
{
    int bad=0;

    imu_write(CTRL3_C, 0x01);           // software reset: every setting back to power-on values
    delay_ms(10);

    bad=bad+write_check(CTRL3_C,  CTRL3_C_VAL,  "CTRL3_C");
    bad=bad+write_check(CTRL4_C,  CTRL4_C_VAL,  "CTRL4_C");
    bad=bad+write_check(CTRL9_XL, CTRL9_XL_VAL, "CTRL9_XL");
    bad=bad+write_check(CTRL6_C,  CTRL6_C_VAL,  "CTRL6_C");
    bad=bad+write_check(CTRL8_XL, CTRL8_XL_VAL, "CTRL8_XL");
    bad=bad+write_check(CTRL1_XL, CTRL1_XL_VAL, "CTRL1_XL");
    bad=bad+write_check(CTRL2_G,  CTRL2_G_VAL,  "CTRL2_G");

    delay_ms(100);                      // let the sensors and filters settle
    return bad;
}

// ---------------- reading ----------------
// ---------------------------------------------------------------------------------------------
// void imu_read_sample(void)
//   Reads one 14-byte sample (temperature, gyro XYZ, accel XYZ) and converts it to deg C, deg/s
//   and g.
// ---------------------------------------------------------------------------------------------
// One sample = 14 bytes read in one go from 0x20: temperature, gyro X Y Z, accel X Y Z.
// Each value is 2 bytes, low byte first, signed (short = 16-bit signed).
void imu_read_sample(void)
{
    unsigned char b[14];
    short raw;

    imu_read(OUT_TEMP_L, b, 14);

    raw=(short)((b[1]<<8)|b[0]);    temp_c=25.0f+raw/256.0f;     // 256 counts per C, 0 = 25 C
    raw=(short)((b[3]<<8)|b[2]);    gx=raw*GYRO_DPS_PER_LSB-gx_off;
    raw=(short)((b[5]<<8)|b[4]);    gy=raw*GYRO_DPS_PER_LSB-gy_off;
    raw=(short)((b[7]<<8)|b[6]);    gz=raw*GYRO_DPS_PER_LSB-gz_off;
    raw=(short)((b[9]<<8)|b[8]);    ax=raw*ACC_G_PER_LSB-ax_off;
    raw=(short)((b[11]<<8)|b[10]);  ay=raw*ACC_G_PER_LSB-ay_off;
    raw=(short)((b[13]<<8)|b[12]);  az=raw*ACC_G_PER_LSB;
}

// ---------------- calibration ----------------
// ---------------------------------------------------------------------------------------------
// int imu_calibrate(void)
//   Averages the IMU while the drone sits still and level to find the gyro and accel offsets
//   (retries if it moved).
// ---------------------------------------------------------------------------------------------
// Average 2 s of readings while the board sits still and level:
//   gyro offsets   -> a still gyro reads 0
//   accel X, Y     -> "level" reads roll 0, pitch 0 (Z keeps its 1 g)
// If anything moved during the 2 s, it throws the numbers away and tries again (5 tries).
int imu_calibrate(void)
{
    char s[120], t1[16], t2[16], t3[16], t4[16], t5[16];
    float v[5], sum[5], lo[5], hi[5];
    float old[5];
    int i, k, tries;

    if (imu_who_am_i()!=0x6C){
        putsU2("  Calibration skipped: the IMU isn't answering. Check the SDO wire (pin 7).");
        imu_error=1;
        return 0;
    }
    imu_error=0;

    old[0]=gx_off; old[1]=gy_off; old[2]=gz_off; old[3]=ax_off; old[4]=ay_off;

    for (tries=1;tries<=5;tries++){
        gx_off=0; gy_off=0; gz_off=0; ax_off=0; ay_off=0;   // measure the raw values
        for (k=0;k<5;k++){
            sum[k]=0;
            lo[k]=1000000;
            hi[k]=-1000000;
        }

        for (i=0;i<CAL_SAMPLES;i++){
            imu_read_sample();
            v[0]=gx; v[1]=gy; v[2]=gz; v[3]=ax; v[4]=ay;
            for (k=0;k<5;k++){
                sum[k]=sum[k]+v[k];
                if (v[k]<lo[k]) lo[k]=v[k];
                if (v[k]>hi[k]) hi[k]=v[k];
            }
            delay_ms(4);
        }

        // still = every gyro axis moved less than GYRO_STILL and every accel axis less than ACC_STILL
        if (hi[0]-lo[0]<GYRO_STILL && hi[1]-lo[1]<GYRO_STILL && hi[2]-lo[2]<GYRO_STILL &&
            hi[3]-lo[3]<ACC_STILL && hi[4]-lo[4]<ACC_STILL){
            gx_off=sum[0]/CAL_SAMPLES;
            gy_off=sum[1]/CAL_SAMPLES;
            gz_off=sum[2]/CAL_SAMPLES;
            ax_off=sum[3]/CAL_SAMPLES;
            ay_off=sum[4]/CAL_SAMPLES;
            sprintf(s, "  Calibrated. Gyro offsets X %s  Y %s  Z %s deg/s, level offsets X %s  Y %s g",
                    fstr(t1, gx_off, 2), fstr(t2, gy_off, 2), fstr(t3, gz_off, 2),
                    fstr(t4, ax_off, 3), fstr(t5, ay_off, 3));
            putsU2(s);
            return 1;
        }
        sprintf(s, "  It moved (try %d of 5) - hold it still...", tries);
        putsU2(s);
    }

    gx_off=old[0]; gy_off=old[1]; gz_off=old[2]; ax_off=old[3]; ay_off=old[4];
    putsU2("  Never held still - kept the old offsets. Press c to try again.");
    return 0;
}

// ---------------- which way the board is turned (v3.4) ----------------
// The chip measures along ITS OWN X and Y arrows; the PIDs need FRONT and LEFT.
// rig.h IMU_X_POINTS says where the X arrow points. Seen from above (chip side up) the Y arrow
// is always 90 deg counter-clockwise from X, and Z points up. So any arrow-type reading
// (gravity from the accelerometer, a turn rate from the gyro) converts the same way:
//
//   IMU_X_POINTS          front =   left =   (so the Y arrow points)
//   'F' front              +X        +Y       left
//   'R' right (red arms)   +Y        -X       front      <- the drone now (Nov 29 bracket)
//   'L' left (white arms)  -Y        +X       back
//   'B' back (battery)     -X        -Y       right
//
// e.g. 'R': the Y arrow points to the front, so front = +Y; the X arrow points right, so
// left = -X. A 90 deg turn only swaps the two readings and flips one sign: nothing is lost.
#if IMU_X_POINTS!='F' && IMU_X_POINTS!='L' && IMU_X_POINTS!='R' && IMU_X_POINTS!='B'
#error "rig.h: IMU_X_POINTS must be 'F', 'L', 'R' or 'B'"
#endif

// ---------------------------------------------------------------------------------------------
// void to_drone(float x, float y, float *front, float *left)
//   Turns a reading along the chip's X and Y arrows into the drone's front and left, for the
//   way the board sits (rig.h IMU_X_POINTS 'F', 'R', 'L' or 'B').
// ---------------------------------------------------------------------------------------------
void to_drone(float x, float y, float *front, float *left)
{
#if IMU_X_POINTS=='F'
    *front=x;   *left=y;
#elif IMU_X_POINTS=='R'
    *front=y;   *left=-x;
#elif IMU_X_POINTS=='L'
    *front=-y;  *left=x;
#else           // 'B'
    *front=-x;  *left=-y;
#endif
}

// ---------------------------------------------------------------------------------------------
// char *imu_mount_text(void)
//   Returns the IMU mount in words (e.g. 'X arrow -> RIGHT (red arms), Y arrow -> front') for
//   the start-up lines.
// ---------------------------------------------------------------------------------------------
char *imu_mount_text(void)
{
#if IMU_X_POINTS=='F'
    return "X arrow -> FRONT";
#elif IMU_X_POINTS=='R'
    return "X arrow -> RIGHT (red arms), Y arrow -> front";
#elif IMU_X_POINTS=='L'
    return "X arrow -> LEFT (white arms), Y arrow -> back";
#else
    return "X arrow -> BACK (battery), Y arrow -> right";
#endif
}

// ---------------------------------------------------------------------------------------------
// void gravity_angles(float *r, float *p)
//   Roll and pitch from gravity alone, in drone axes: roll = atan2(left, z), pitch =
//   atan2(front, sqrt(left^2 + z^2)).
// ---------------------------------------------------------------------------------------------
// roll and pitch from gravity alone, degrees (only right when the drone is not accelerating)
void gravity_angles(float *r, float *p)
{
    float front, left;

    to_drone(ax, ay, &front, &left);
    *r=atan2f(left, az)*RAD_TO_DEG;                         // + = left side up
    *p=atan2f(front, sqrtf(left*left+az*az))*RAD_TO_DEG;    // + = nose up
}

// ---------------------------------------------------------------------------------------------
// void imu_reset_angles(void)
//   Starts roll and pitch from gravity, in drone axes (rig.h IMU_X_POINTS), and sets yaw to 0.
// ---------------------------------------------------------------------------------------------
void imu_reset_angles(void)
{
    float r, p;

    imu_read_sample();
    gravity_angles(&r, &p);
    roll=r;
    pitch=p;
    yaw=0;
}

// ---------------- every 4 ms (from the control interrupt) ----------------
// ---------------------------------------------------------------------------------------------
// void imu_update(void)
//   Runs every 4 ms: imu_read_sample() (the professor's imu()), then imu_calc() (calc());
//   checks WHO_AM_I once a second.
// ---------------------------------------------------------------------------------------------
// The professor's board: imu() -> calc(). imu_read_sample() is imu(), imu_calc() is calc().
void imu_update(void)
{
    imu_read_sample();      // imu(): the 14 bytes from the chip
    imu_calc();             // calc(): drone axes, then the complementary filter

    // once a second, make sure the IMU still answers (the SDO wire on pin 7 has been flaky)
    check_count++;
    if (check_count>=250){
        check_count=0;
        if (imu_who_am_i()!=0x6C) imu_error=1;
    }
}

// ---------------------------------------------------------------------------------------------
// void imu_calc(void)
//   The math on the last sample (the professor's calc()): chip axes -> drone axes, rates (roll
//   = turn about the front axis, pitch = minus the turn about the left axis), then the 98 / 2
//   complementary filter and yaw.
// ---------------------------------------------------------------------------------------------
void imu_calc(void)
{
    float g_front, g_left, roll_acc, pitch_acc;

    // rates in drone terms. A turn about the FRONT axis lifts the left side (that is roll);
    // a turn about the LEFT axis dips the nose, so pitch (nose up = +) is minus that rate.
    to_drone(gx, gy, &g_front, &g_left);
    roll_rate=g_front;      // + = left side going up
    pitch_rate=-g_left;     // + = nose going up
    yaw_rate=gz;            // + = nose turning left (counter-clockwise seen from above)

    // angles from gravity alone (only right when not accelerating, so they get just 2%)
    gravity_angles(&roll_acc, &pitch_acc);

    // complementary filter: 98% (last angle + rate x dt) for smooth and fast,
    //                        2% gravity so it can never drift away
    roll=ALPHA*(roll+roll_rate*DT)+(1.0f-ALPHA)*roll_acc;
    pitch=ALPHA*(pitch+pitch_rate*DT)+(1.0f-ALPHA)*pitch_acc;

    yaw=yaw+yaw_rate*DT;    // no gravity reference for yaw, so it drifts slowly (z zeros it)
    if (yaw>180.0f) yaw=yaw-360.0f;
    if (yaw<-180.0f) yaw=yaw+360.0f;
}
