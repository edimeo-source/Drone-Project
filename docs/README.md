# Docs

| File | What |
|---|---|
| [`PINOUT.md`](PINOUT.md) | J12 pinout now, and for every version. |
| [`wiring/complete_wiring.png`](wiring/complete_wiring.png) | Whole-drone wiring diagram (also PDF). |
| [`wiring/actual_wiring.png`](wiring/actual_wiring.png) | Real-parts wiring of the power/relay board (Nov 19). |
| [`wiring/power_kill_wiring.png`](wiring/power_kill_wiring.png) | Power + relay kill schematic, top view and J12 table. |
| [`wiring/src/`](wiring/src) | Python that draws those diagrams. |
| [`pinout_sheets/`](pinout_sheets) | The printable J12 pinout pages (seesaw, Nov 15, and drone, Nov 18). Download and open in a browser. |
| [`history/PINOUT_AND_PLAN_2026-11-15.md`](history/PINOUT_AND_PLAN_2026-11-15.md) | The Nov 15 pinout and build plan (why the IMU CS moved to pin 16). |
| [`history/README_FOR_INTEGRATION_2026-11-20.md`](history/README_FOR_INTEGRATION_2026-11-20.md) | Notes given to the partner for the Bluetooth merge (Nov 20). |

Power/relay notes (Nov 19):

- The relay contacts are rated 10 A.
- Hover is about $4\times 4.4\ \text{A}=17.6\ \text{A}$. Fly on a 30 A (or larger) relay module. The 10 A one is for low-throttle bench tests only.
- The battery now plugs in with separate bullet leads (no XT60, Nov 24).
- **Nov 28-29:** the 7805 failed (open, no short) and the relay came out. Since v3.3 the battery feeds the ESCs directly, the kit runs on the laptop's USB, and the Bluefruit takes 3.3 V from J12 pin 17.
- **Nov 29:** with v3.3 flashed, the app showed pitch and roll swapped: the IMU bracket holds the board with its X arrow to the red (right) side. v3.4 fixes it in software (`rig.h` `IMU_X_POINTS 'R'`).
- **Nov 30:** v3.4 held level on the dowel but bounced around a 15 deg target. v3.5 adds the fine tuner and the yaw PID (same wiring). The relay was fixed the same day: v3.6 uses it again. Then the yaw tune on the floor tipped it over: v3.7 holds it level while it turns. v3.8 gets it ready for the first tethered flights.
- **Dec 1:** the drone and the seesaw go **USB only** (drone v3.9, seesaw v2.1): no relay, no Bluetooth, no PDB. The PIC32 + IMU run on the laptop's USB and the PC tuners run everything. Seesaw v3.0 (same day) runs the drone's code, so the seesaw gets the auto-tune and the fine tuner.
