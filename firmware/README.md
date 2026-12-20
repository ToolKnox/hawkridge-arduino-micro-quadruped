# Micro Quadruped firmware (Arduino Uno)

Firmware written by Hawkridge, not by the original designer. Compile- and unit-tested; not yet run on a physical build.

It drives the twelve MG90S servos of the Arduino Micro Quadruped Robot from an Arduino Uno with a Sensor Shield V5.
You control it with short text commands from the Arduino IDE Serial Monitor. Licence: MIT (see `LICENSE`).

## Files

| File | What it is |
|---|---|
| `micro_quadruped/micro_quadruped.ino` | the sketch you upload: serial port, EEPROM and servo pulses |
| `micro_quadruped/quad_config.h` | settings you may change: servo pins, zero angles, directions, link lengths, speeds, limits |
| `micro_quadruped/quad_core.h` | the robot logic: leg kinematics, creep gait, commands, safety rules |
| `host-tests/` | unit tests that run on a PC (`make -C firmware/host-tests`) |
| `.github/workflows/firmware.yml` | runs the tests and compiles for the Uno on GitHub |

## Flashing

1. Install the Arduino IDE 2 from arduino.cc. In Boards Manager, install "Arduino AVR Boards". In Library Manager,
   install "Servo" by Arduino. Tested versions: arduino:avr 1.8.8, Servo 1.3.0, arduino-cli 1.5.1.
2. Open `firmware/micro_quadruped/micro_quadruped.ino`.
3. Tools > Board > Arduino Uno, pick the port, click Upload.
4. Tools > Serial Monitor: 115200 baud, line ending "Newline" (or "Both NL & CR").

Command line alternative:

```
arduino-cli core install arduino:avr@1.8.8
arduino-cli lib install "Servo@1.3.0"
arduino-cli compile --fqbn arduino:avr:uno firmware/micro_quadruped
arduino-cli upload --fqbn arduino:avr:uno -p <port> firmware/micro_quadruped
```

After a reset the robot prints one line, for example
`Hawkridge Micro Quadruped 1.0.0 | calibration: defaults (no valid EEPROM record) | servos off | Type ? for help`.

## Pins

| Leg | hip1 (body) | hip2 (upper leg) | knee | Servo numbers |
|---|---|---|---|---|
| front right | D4 | D3 | D2 | 0, 1, 2 |
| front left | D7 | D6 | D5 | 3, 4, 5 |
| back right | D10 | D8 | D9 | 6, 7, 8 |
| back left | D13 | D12 | D11 | 9, 10, 11 |

D0/D1 stay free for USB serial. D13 also lights the Uno's on-board LED; it flickers with the back-left hip servo.

## Commands

One command per line, upper or lower case.

| Command | What it does | Reply |
|---|---|---|
| `?` | command list and the current step, speed, height and servo state | text |
| `STAND` | servos on (one after another), body at the walking height | `OK STAND` |
| `WALK n` | walk forward n gait cycles (1-20, default 4), then stand | `OK WALK n`, later `DONE` |
| `BACK n` | walk backward n cycles (1-20, default 4), then stand | `OK BACK n`, later `DONE` |
| `STOP` | stop a walk (any key does the same) | `OK STOP` |
| `STEP mm` | stride per cycle, 10-40 mm (default 30) | `OK STEP mm` |
| `SPEED s` | 1 slow to 5 fast (default 3) | `OK SPEED s` |
| `HEIGHT mm` | body height 45-70 mm (default 60); moves now if the robot is standing | `OK HEIGHT mm` |
| `REST` | lower the body to 45 mm, then servos off (limp) | `OK REST` |
| `ASSEMBLY` | hip servos to 90 degrees, knees to the straight-leg end of their travel, for fitting the horns | `OK ASSEMBLY` |
| `ZERO` | every servo to its stored zero (legs straight down) | `OK ZERO` |
| `Z` | list the twelve zeros and directions | 12 lines |
| `Z i deg` | set the zero of servo i (0-11) to deg (0-180) and move it there (servos must be on) | `OK Z i deg` |
| `DIR i +1` / `DIR i -1` | turning direction of servo i | `OK DIR i +1` |
| `SAVE` | store zeros and directions in EEPROM | `OK SAVE` |
| `DEFAULTS` | back to the original zeros and directions (not stored until `SAVE`) | `OK DEFAULTS` |

Errors start with `ERR`: `ERR cmd` (unknown command), `ERR arg` (missing or malformed number), `ERR range` (value
out of range), `ERR attach` (servos are off), `ERR pose` (the height or stride cannot be reached; nothing moves),
`ERR busy` (a move is still running), `ERR long` (line longer than 32 characters). Events: `EV STOP` when a key stops
a walk, `EV IDLE REST` when the robot rests by itself.

## How it walks

A creep gait, one leg at a time: the body shifts over the middle of the three feet that stay down, the free leg lifts
20 mm and swings forward two thirds of the stride, then sets down with the last third. Forward the legs go front right,
back left, front left, back right; backward the order and direction are reversed. The first cycle starts with half
strides and the last cycle ends with half strides, so the feet walk in a diagonal stagger and line up again at the end;
then the body is centred and the robot stands. Joint angles come from the foot positions (3-joint inverse kinematics
per leg). Every walk is checked against the reach, the joint limits and the 0-180 degree servo range before the first
servo moves; a walk that does not fit answers `ERR pose`.

## Safety rules in the firmware

- Servos are off at power-up; nothing moves until `STAND`, `WALK`, `BACK`, `ZERO` or `ASSEMBLY`.
- Servos switch on one at a time, 120 ms apart, each with its pulse already set to the requested pose.
- No servo moves faster than 3 degrees per 10 ms, including `Z` and `ZERO`.
- A walk always ends: after the cycles you asked for (20 at most), on `STOP`, or on any key. A raised foot is set down
  first, the lagging legs swing up level, and the robot stands. Closing the Serial Monitor resets most Unos, and the
  robot boots limp.
- Joint limits: hip1 zero +/- 40 degrees, hip2 zero +/- 80, knee bends 0-150 degrees from zero and never the other way.
- After 5 minutes without a command the robot lowers itself and switches the servos off (`EV IDLE REST`).

## Power

Servo power comes from a separate 5 V adapter (5 A or more) on the Sensor Shield V5 terminal with the SEL jumper
removed; the Uno runs from USB. Plug in the USB cable first, then the 5 V adapter.

## Tests

```
make -C firmware/host-tests
```

They check the kinematics round trip, the zero/direction mapping, limits and reach, the gait sequence and stride
split, stopping at every point of a walk, the walk limit, the command parser, the rate limit, the attach order,
the EEPROM record, idle rest and the `millis()` rollover.
