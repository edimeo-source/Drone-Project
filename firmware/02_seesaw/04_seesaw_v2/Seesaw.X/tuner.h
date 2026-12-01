/* =============================================================================================
 *  ELC275 DRONE PROJECT  -  Ethan DiMeo
 *  File    : firmware/02_seesaw/04_seesaw_v2/Seesaw.X/tuner.h
 *  What    : Seesaw tuner functions and the shared run state (step test or sequence).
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
 *    tuner_command()  -  Runs one seesaw command: K/KR gains, S target, R step test, Q
 *        sequence, G hold, M manual, B throttle, U soft start, O motor +/-, F lean offset, Z,
 *        C, X, L, A (one axis), AT (refused: drone only).
 *    tuner_set_ble_output()  -  Chooses where tuner replies go: 1 = phone (Bluetooth), 0 =
 *        PC (USB).
 *    tuner_reply()  -  Sends a reply to whichever link sent the command (phone or PC).
 *    tuner_help()  -  Lists the seesaw commands.
 *    tuner_send_live()  -  Sends one live D line: angle, target, ESC 1, P/I/D, ESC 2, roll,
 *        pitch.
 *    tuner_send_run()  -  Sends the recording to the PC, one D line per call (t from the
 *        first step), so commands still work meanwhile.
 *    tuner_send_run_phone()  -  Sends the recording to the phone when the Bluetooth queue
 *        has room: every 1st / 2nd / 4th sample with one point exactly at t = 0; a sequence
 *        adds its angles to RUN_BEGIN.
 *    tuner_run_is_phone()  -  1 if the step test in progress was started from the phone.
 *    round_i()  -  Rounds a float to the nearest int.
 *    tuner_setpoint_step()  -  Runs every 4 ms in a run: waits for the soft start, holds
 *        the first angle 1 s, then steps to each next angle every ms (step test or sequence).
 *    tuner_record()  -  Runs every 4 ms while a run records: stores the beam angle, target,
 *        both ESC pulses, RC and P/I/D; at the end the motors stop and the data is ready.
 * ============================================================================================ */

#ifndef TUNER_H
#define TUNER_H

extern volatile int display_on;     // 1 = PuTTY data lines
extern volatile int live_on;        // 1 = D lines for the PC tuner (never while recording)
extern volatile int run_state;      // 0 none, 1 holding the start angle, 2 recording
extern volatile int data_complete;  // professor's flag: 1 = the recording is full, main() sends it
extern volatile int run_stopped;    // 1 = the motors went off during a run, main() ends it

void tuner_command(char *line);     // one line from the tuner, like "K,2.5,0,0.4" or "Q,3000,0,15,-15,0"
void tuner_set_ble_output(int enabled);     // 1 = replies go to the phone (set around a phone command)
void tuner_reply(const char *text);         // reply to whichever link sent the command
void tuner_help(void);              // list the tuner commands
void tuner_send_live(void);         // one D line (main, every 8 ms while live and NOT recording)
void tuner_send_run(void);          // main: send the recording to the PC, ONE line per call (while data_complete = 1)
void tuner_send_run_phone(void);    // main: send the recording to the phone, 8 samples per line
int tuner_run_is_phone(void);       // 1 = the last run came from the phone
int round_i(float v);               // nearest whole number (for the short phone lines)
void tuner_setpoint_step(void);     // from the 4 ms interrupt, before the PID
void tuner_record(void);            // from the 4 ms interrupt, after the PID: data[i] = ...

#endif
