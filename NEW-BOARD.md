# Uplift on the CM4 controller board

This branch is for the CM4 controller board only. It does not run on the old Pi: use `master` there.

**Status: compiled and logic-tested on a PC, never run on hardware.** Do the first tests with the motors
disconnected from the platform.

## What is different from `master`

| | `master` (old Pi) | This branch |
|---|---|---|
| GPIO | pigpio | libgpiod 2 (`BoardIO`) |
| Motor power | always on | relays: GPIO12 allows them, GPIO18 must be pulsed by the control loop or they open in about 0.2 s |
| Saved positions | `towerPositions.txt` | FRAM on the board (`PositionStore`). The text file is not read |
| No saved position | taken as 0 | must be homed first |
| GPIO24 | shutdown button | power-fail warning: save, don't shut down |
| E-stop | not seen by the program | stops and forgets every move; the motors are set up again after release |
| Two rocker inputs at once | one wins | stop until everything is released |
| Rocker held at start-up | moves | ignored until released |

The phone app's commands, the motor tuning, the limit-switch settings and the motor CAN IDs (driver cab 0,
passenger cab 1, driver tail 2, passenger tail 3) are unchanged.

## Why motor power matters so much

The relays supply the Krakens themselves. Every E-stop press, power dip or relay drop makes them restart and
report position 0. So the program never goes straight back to moving (`MotorSupervisor.hpp`):

1. Relays off for at least 1 s, E-stop released for 0.5 s.
2. Relays on, wait 2 s for the motors to start.
3. Configure each motor and send it its saved position.
4. Check that all four report those positions.
5. Ready. Nothing moves until a new rocker, fob or phone command.

If a motor restarts by itself, drops off CAN or its position jumps, the relays open and this starts again.
A relay-driver fault or a FRAM that doesn't work stays off until the E-stop is pressed and released (for the
FRAM, until the program is restarted).

## Position unknown (new board, blank FRAM)

Only **holding DECK DOWN** works. All four corners lower slowly, together, until each reaches its own bottom
limit switch; then the positions are set to 0 and normal use starts. The other rocker directions and the phone
do nothing until then. **All four bottom switches must work.** If a side falls behind for 3 s, or a switch is
not found within full travel, it stops with a fault.

Homing keeps the platform only as level as it was when it started. Level it first if it is badly tilted.

## Power cut during a move

The motors are cut and the position saved when the cab switch opens. The motors can coast a little after that,
so the log then says the position may be slightly off. Lowering or raising fully corrects it.

## Build

Needs Phoenix 6 (2025 season), sdbus-c++ 1.x and `libgpiod-dev` 2.x. The build also compiles
`tests/logic_tests.cpp`, which checks the E-stop, power, rocker and homing rules inside the compiler: if a
rule is broken, the build fails.

For the CM4 image (branch `os-image`), check this branch out in the folder `UPLIFT_SRC` points to.

## Bench test, in this order

Motors NOT connected to the platform. Watch the log with `journalctl -u uplift -f`.

1. No motor power wiring: rockers, fob and E-stop change the `[STATE]` lines as expected.
2. Check the CAN IDs in Phoenix Tuner X against the table above.
3. Motors powered: the log reaches "position unknown". Hold DECK DOWN: all four turn slowly, the same way as a
   normal "down". Close each bottom limit switch by hand: only that motor stops. Check this one carefully.
4. After homing, try up, down, twist and the phone. Release stops at once; two inputs at once stop.
5. Press the E-stop mid-move and release it: nothing moves until a new command, and the positions are the same
   as before.
6. Hold a rocker while releasing the E-stop: nothing moves.
7. `sudo pkill -STOP uplift` mid-move: the relays open within about 0.2 s. (`sudo pkill -CONT uplift` after.)
8. Switch the cab switch off and on, still and mid-move: the positions come back.
9. Unplug one motor's CAN, then its power: everything stops.

## Not done yet

* Sleep after 30 min idle (10 min with the E-stop pressed)
* Status lights, rocker backlights and buzzer. The log is the only status for now
* Telling the phone app about the E-stop, faults and homing; the 300 ms phone keep-alive; Bluetooth bonding.
  These need changes in the phone app too
