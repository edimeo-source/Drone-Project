/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/03_drone/v3.4_imu_x_right/Drone.X/tuner.h
 *  What    : Tuner functions, the shared run state (step test or auto-tune recording) and the
 *            auto-tune hooks for the 4 ms loop.
 *  Version : v3.4   |   Date: 2026-11-29
 *  Status  : The bracket holds the IMU with its X arrow to the red (right) side; v3.3 assumed X
 *            = front, so it read the nose going up/down as roll and the sides as pitch, and
 *            each PID drove the wrong pair of motors. rig.h IMU_X_POINTS 'R' + imu.c turn the
 *            chip's X and Y into the drone's front and left first. Nothing else changed (same
 *            commands, phone app 3.2, PC tuner v9). Host tests pass (132 checks, including a
 *            hand-tilted drone with the IMU turned all 4 ways). Built and run on the dowel Nov
 *            29-30: pitch and roll right, the auto-tune gains held level, but at a 15 deg
 *            target it bounced around the target. Replaced by v3.5 (fine tuner, yaw).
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
 *    tuner_command()  -  Runs one tuner command: A axis, K/KR/KP gains, S/SR/SP targets, R
 *        step test, G hold, M manual, B throttle, U soft start, O motor +/-, F lean offsets, AT
 *        / ATS / ATR auto-tune, Z, C, X, L.
 *    tuner_set_ble_output()  -  Chooses where tuner replies go: 1 = phone (Bluetooth), 0 =
 *        PC (USB).
 *    tuner_reply()  -  Sends a reply to whichever link sent the command (phone or PC).
 *    tuner_help()  -  Lists the tuner commands (v3.3 adds AT / ATS / ATR and F / FR / FP).
 *    axis_name()  -  Returns ROLL, PITCH or BOTH for axis 1, 2 or 3.
 *    tuner_send_live()  -  Sends one live D line: graphed angle and target, + side, P/I/D,
 *        - side, then roll and pitch.
 *    tuner_send_run()  -  Sends the recording to the PC, one D line per call (t from the
 *        step; an auto-tune has no pre-step part).
 *    tuner_send_run_phone()  -  Sends the recording to the phone when the Bluetooth queue
 *        has room; RUN_BEGIN carries dec (an auto-tune sends every 4th sample) and kind.
 *    tuner_run_is_phone()  -  1 if the step test in progress was started from the phone.
 *    tuner_run_kind()  -  0 if the last recording was a step test, 1 if it was an
 *        auto-tune.
 *    tuner_at_apply()  -  Sends the gains of all 3 rules (ATG), applies the chosen rule's
 *        gains and lean offset to the tuned axis, then replies AR / AP, FF, ATRULE.
 *    tuner_at_report()  -  From main() when an auto-tune ends: ATRES (or ATFAIL) to whoever
 *        started it, a plain-words copy to PuTTY, then the recording goes out.
 *    tuner_at_record_on()  -  From the 4 ms loop: the auto-tune reached the throttle, start
 *        recording.
 *    tuner_at_end()  -  From the 4 ms loop: the auto-tune finished, close the recording.
 *    round_i()  -  Rounds a float to the nearest int.
 *    tuner_setpoint_step()  -  Runs every 4 ms in a step test: waits for the soft start,
 *        holds the start angle 1 s, then steps the selected axis (an auto-tune keeps its own
 *        target).
 *    tuner_record()  -  Runs every 4 ms while a step test or an auto-tune records: stores
 *        roll, pitch, both targets, the 4 ESC pulses, RC, PC and the graphed P/I/D (auto-tune:
 *        relay command, bias, rate).
 * ============================================================================================ */

#ifndef TUNER_H
#define TUNER_H

extern volatile int display_on;     // 1 = PuTTY data lines
extern volatile int live_on;        // 1 = D lines for the PID tuner (never while recording)
extern volatile int run_state;      // 0 none, 1 step: holding the start angle, 2 step: recording,
                                    // 3 auto-tune: spinning up, 4 auto-tune: recording
extern volatile int data_complete;  // professor's flag: 1 = the recording is full, main() sends it
extern volatile int run_stopped;    // 1 = the motors went off during a step test, main() ends it

void tuner_command(char *line);     // one line from the tuner, like "K,2.5,0,0.4" or "A,1"
void tuner_set_ble_output(int enabled);     // 1 = replies go to the phone (set around a phone command)
void tuner_reply(const char *text);         // reply to whichever link sent the command
void tuner_help(void);              // list the tuner commands
const char *axis_name(int a);       // 1 = "ROLL", 2 = "PITCH", 3 = "BOTH"
void tuner_send_live(void);         // one D line (main, every 8 ms while live and NOT recording)
void tuner_send_run(void);          // main: send the recording to the PC, ONE line per call (while data_complete = 1)
void tuner_send_run_phone(void);    // main: send the recording to the phone, 8 (or 4) samples per line
int tuner_run_is_phone(void);       // 1 = the last step test came from the phone
int tuner_run_kind(void);           // 0 = the last run was a step test, 1 = an auto-tune
void tuner_at_apply(void);          // apply rule at_rule from the last good auto-tune (gains + lean offset)
void tuner_at_report(void);         // main: an auto-tune finished - report it, then send its recording
void tuner_at_record_on(void);      // 4 ms ISR: auto-tune at the throttle, start recording
void tuner_at_end(void);            // 4 ms ISR: auto-tune finished, the recording is complete
int round_i(float v);               // nearest whole number (for the short phone lines)
void tuner_setpoint_step(void);     // from the 4 ms interrupt, before the PIDs
void tuner_record(void);            // from the 4 ms interrupt, after the PIDs: data[i] = ...

#endif
