# Arduino Micro Quadruped Robot with 12 Servos

![Photo of the finished micro quadruped robot standing on its four 3D printed legs, with an Arduino Uno and servo shield on its back](images/cover.jpg)

A palm-sized four-legged walking robot. Each leg has three MG90S micro servos (two at the hip, one at the knee), and an Arduino Uno with a servo shield rides on its back. The firmware works out the joint angles from foot positions (inverse kinematics) and walks with a creep gait: it shifts the body over three feet, lifts the fourth, and sets it down further forward. You stand it up, walk it forward or back and set your own step length and speed from the Arduino Serial Monitor.

Remix of [Arduino Powered Micro Quadruped](https://www.instructables.com/Arduino-Powered-Micro-Quadruped/) by Technovation, updated/refurbished for modern use. Print files unchanged.

## Install and build guide

The firmware the guide flashes is in `firmware/micro_quadruped/` (written by Hawkridge, MIT licence, see `firmware/README.md` for every command). It compiles for the Arduino Uno and passes its host unit tests in `firmware/host-tests/` (GitHub Actions runs both on every change), but it has not been run on a physical build by Hawkridge. The 9 print files are in `print-files/`. The files attached to the original Instructable (print files and the author's step photos) are in `source/upstream/`.

The robot is a palm-sized four-legged walker. Each leg has three MG90S micro servos: hip1 sits in the body and swings the leg out to the side, hip2 swings the leg forward and back, and the knee bends the lower leg. An Arduino Uno with a Sensor Shield V5 rides on top. The servos run from their own 5 V adapter; the Uno runs from its USB cable, so the robot walks on a tether, like the original.

Firmware written by Hawkridge, not by the original designer. Compile- and unit-tested; not yet run on a physical build. You send it short commands from the Arduino IDE Serial Monitor.

### 1. Flash the Uno first

1. Install the Arduino IDE (version 2) from arduino.cc. In Tools > Board > Boards Manager install "Arduino AVR Boards"; in the Library Manager install "Servo" by Arduino. Tested with Arduino AVR Boards 1.8.8 and Servo 1.3.0.
2. Download this repository (Code > Download ZIP), unzip it and open `firmware/micro_quadruped/micro_quadruped.ino`. The other two files in that folder open as tabs: `quad_config.h` holds the pins, zero angles and speeds, `quad_core.h` the walking logic.
3. Connect the Uno with its USB cable. Select Tools > Board > Arduino Uno and the new port, then click Upload.
4. Open Tools > Serial Monitor, set 115200 baud and "Newline". Press the Uno's reset button: the robot prints one line that starts with `Hawkridge Micro Quadruped 1.0.0` and ends with `Type ? for help`. Type `?` and press Enter to list the commands.

The servos stay limp after power-up. They only move after `ASSEMBLY`, `ZERO`, `STAND`, `WALK` or `BACK`, and they switch on one after another, 120 ms apart. Every command answers with a line that starts with `OK` or `ERR`; `firmware/README.md` lists all of them.

### 2. Print the parts

PLA, 0.4 mm nozzle, 0.1-0.2 mm layers, 2 perimeters, 40 percent infill. About 20 hours in total. No supports are needed for the links and covers; check the body in your slicer.

| File | Print | Use |
|---|---|---|
| body.stl | 1 | holds the four hip1 servos |
| wire cover.stl | 1 | lid of the body; the Uno screws onto it |
| leg1.stl | 4 | lower leg, holds the knee servo |
| leg2.stl | 4 | link between hip2 and knee |
| leg2 cover.stl | 4 | clamps the two horns in leg2 |
| leg3.stl | 2 | hip bracket, holds the hip2 servo |
| leg3 cover.stl | 2 | clamps the hip1 horn in leg3 |
| leg3 mirror.stl | 2 | hip bracket, mirrored |
| leg3 cover mirror.stl | 2 | cover for the mirrored bracket |

That is 22 parts. The plain and mirrored leg3 parts are the left and right versions.

### 3. Check the servos

Twelve MG90S servos. Each bag has three horns and screws. Keep the single-arm horns, the small horn centre screws and the two mounting screws per servo. Before you build a servo into a leg, turn its output shaft gently by hand through its travel: replace any servo that grinds or sticks.

### 4. Build the four leg2 links

1. Press a single-arm horn into each of the two pockets of a leg2 part. The horn hubs sit in the round openings at the ends.
2. Lay the leg2 cover on top so its holes line up with the horn arms.
3. Drive four M2 x 8 mm self-tapping screws through the cover, the horn arms and into leg2 (two per horn). The screws cut their own thread; stop when the head is snug.

Make four.

### 5. Fit the knee servos into leg1

Push a servo into the slot of each leg1 part and fasten it with the two mounting screws from its bag. Make four. Leave the horns off the output shafts for now.

### 6. Build the four hip brackets

1. Press a single-arm horn into the leg3 part.
2. Pass the leads of a leg1 knee servo and of one more servo (this becomes hip2) through the wire slot between leg3 and its cover.
3. Fit the leg3 cover with two M2 x 8 mm screws through the cover, the horn and into leg3.
4. Push the hip2 servo into the pocket on leg3 and fasten it with its two mounting screws.

Build two with leg3 + leg3 cover and two with leg3 mirror + leg3 cover mirror. Lay them out as two mirror-image pairs, one pair for each side.

### 7. Mount the body servos

Fit the four hip1 servos into the body and screw them in **from the inside** with their mounting screws. Screws from the outside would hit the legs. Route the leads up through the body.

### 8. Electronics on the wire cover

1. Put four M3 x 10 mm screws up through the Uno's mounting holes into the wire cover and fasten them underneath with M3 nuts.
2. Plug the Sensor Shield V5 onto the Uno.
3. Remove the SEL jumper next to the shield's 2-pin power terminal.
4. Set the multimeter to continuity. With nothing plugged in, touch the terminal's + screw (VCC) and the Uno's 5V header pin: it must **not** beep. If it beeps, the servo rail is still joined to the Uno 5 V. Do not connect the adapter: find the right jumper, or bend the shield's 5V pin aside before plugging it on, as the original designer did.
5. Cut two 10 cm leads (red and black, 22 AWG) and strip 6 mm at each end. Red: DC jack adapter + to the shield terminal VCC. Black: DC jack adapter - to the shield terminal GND.
6. Plug the 5 V adapter into the wall and into the jack adapter. Measure across the shield terminal: about 5 V, positive on VCC. Unplug it again.

### 9. Wire the servos

Plug each servo into the G/V/S header of its pin: brown lead to G, red to V, orange to S. The firmware uses exactly these pins (they are listed in `firmware/micro_quadruped/quad_config.h`); the servo numbers in brackets are the ones the `Z` and `DIR` commands use.

| Leg | hip1 (body) | hip2 (leg3) | knee (leg1) |
|---|---|---|---|
| front left | D7 (3) | D6 (4) | D5 (5) |
| front right | D4 (0) | D3 (1) | D2 (2) |
| back left | D13 (9) | D12 (10) | D11 (11) |
| back right | D10 (6) | D8 (7) | D9 (8) |

Label each lead with a strip of tape before you plug it in. Bundle the leads with small cable ties so no lead crosses a joint. Fit the wire cover on the body with four M3 x 10 mm screws in the corner holes; they cut their own thread.

### 10. Fit the legs at the right angles

1. Plug in the USB cable first, then the 5 V adapter.
2. In the Serial Monitor, send `ASSEMBLY` (reply `OK ASSEMBLY`). The servos switch on one after another and hold every hip1 and hip2 servo at 90 degrees and every knee at the straight-leg end of its travel (164, 3, 15 and 175 degrees).
3. Join each leg: the leg3 horn goes on its hip1 servo, the free end of leg2 goes on the knee servo of leg1, and its other end on the hip2 servo. Fit them so that the leg hangs **straight down** and the hip1 bracket is square to the top of the body. Secure each horn with its centre screw.
4. Send `ZERO`. Look at each leg from the front and the side. If a joint is a little off, send `Z i deg` with the servo number and a new angle (for example `Z 4 95`, reply `OK Z 4 95`), one or two degrees at a time; the servo moves there slowly. `Z` lists all twelve values, one line per servo, for example `Z 0 RF hip1 D4 zero 83 dir +1`. Servo numbers: 0-2 front right (hip1, hip2, knee), 3-5 front left, 6-8 back right, 9-11 back left.
5. Send `SAVE` (reply `OK SAVE`) to keep the values in the Uno's EEPROM. After the next reset the first line says `calibration: EEPROM`. `DEFAULTS` brings back the original values until you `SAVE` again.

### 11. First walk

Put the robot on a table with room in front. Keep a hand near it.

- `STAND` raises the body to the walking height (60 mm). Reply `OK STAND`.
- `WALK 2` walks two gait cycles forward, then stands: reply `OK WALK 2`, and `DONE` when it stands again. `BACK 2` walks backward. Without a number it walks 4 cycles; 20 is the most one command allows.
- `STEP 20` sets a shorter stride (10-40 mm, default 30), `SPEED 2` a slower pace (1-5, default 3), `HEIGHT 55` a lower body (45-70 mm); a standing robot moves to the new height at once.
- `STOP`, or any key sent while it walks, stops it (`EV STOP`): a raised foot is set down, the feet that lag behind step up level, and the robot stands and prints `DONE`. A key sent while it is still getting up for a walk cancels that walk: it only stands.
- `REST` lowers the body to 45 mm and lets the servos go limp. The robot also does this by itself after 5 minutes without a command (`EV IDLE REST`). Unplug the 5 V adapter when you are done.

The gait moves one leg at a time, in the order front right, back left, front left, back right: the body first shifts over the other three feet, then the free leg lifts 20 mm, swings forward and sets down. The first cycle starts with two half steps and the last ends with two, so the feet walk in a diagonal stagger and line up again at the end. Before the first servo moves, the firmware checks the whole walk against the leg reach and joint limits; if the stride and height do not fit (for example `STEP 40` at `HEIGHT 70`) it answers `ERR pose` and nothing moves.

### Troubleshooting

- **Uno resets when the servos move:** the servo rail is still joined to the Uno 5 V. Repeat the continuity check in section 8.
- **A leg twitches or a servo buzzes while standing:** a joint is pressed against its end stop. Adjust its zero with `Z i deg` and `SAVE`.
- **Robot drifts sideways or tips while walking:** check that each hip1 bracket is square to the body at `ZERO`, lower `STEP` and `SPEED`, and walk on a flat, non-slip surface.
- **A servo moves the wrong way:** it is mounted the other way round. `DIR i -1` (or `+1`) flips it; then `SAVE`.
- **Nothing moves:** check that the adapter is plugged in, that every brown lead is on G, and that `?` shows the servos as attached after `STAND`.
- **`ERR pose`:** the requested height or stride cannot be reached; use a shorter `STEP` or a lower `HEIGHT`.
- **`ERR busy`:** a move is still running; wait for it to finish (or for `DONE`) and send the command again.
- **`ERR attach`:** `Z i deg` needs the servos on; send `ZERO` first.
- **The robot goes limp when you open the Serial Monitor:** opening the port resets most Unos, and the firmware always starts with the servos off. Send `STAND` again.

## Bill of Material and build guide (PDF)

- **Bill of Material (web page):** [open in the browser](https://toolknox.github.io/hawkridge-arduino-micro-quadruped/bill-of-material.html) - click straight through to each part.
- More Hawkridge builds: [browse every project with its parts list](https://toolknox.github.io/?utm_source=github&utm_medium=readme&utm_campaign=arduino-micro-quadruped)
- [Bill of Material (PDF)](docs/Arduino%20Micro%20Quadruped%20Robot%20with%2012%20Servos%20-%20Bill%20of%20Material.pdf) - every part to buy, with shop links.
- [Build Guide (PDF)](docs/Arduino%20Micro%20Quadruped%20Robot%20with%2012%20Servos%20-%20Build%20Guide.pdf)

## Repository contents

- `firmware/` - Hawkridge's own Arduino Uno firmware (MIT, `firmware/LICENSE`): the sketch `micro_quadruped/` (`micro_quadruped.ino`, `quad_config.h` with pins, zero angles and speeds, `quad_core.h` with the kinematics and gait), host unit tests in `host-tests/` and a README with the pin map and Serial Monitor commands.
- `print-files/` - the 9 print files (STL) this build uses: body, wire cover, leg1, leg2, leg2 cover, leg3, leg3 cover and their mirrored versions, unchanged from the original.
- `source/upstream/` - the files attached to the original Instructable (`published 2021-07-19`): the 9 STL files in `files/` and the author's step photos in `images/`. The author's Arduino code is not included because it has no licence.
- `docs/` - this build guide as Markdown and PDF, the Bill of Material PDF, the upstream file manifest with hashes, the Instructable record and its licence record.
- `.github/workflows/firmware.yml` - the firmware check (host tests + Uno compile).
- `images/` - cover image.

## Credits and license

Original design, files and photos: Technovation, Arduino Powered Micro Quadruped - https://www.instructables.com/Arduino-Powered-Micro-Quadruped/ (Instructable `published 2021-07-19`).

Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0) - see `LICENSE.md`. The original Instructable, its print files and photos were published by Technovation under CC BY-NC-SA 4.0 (Instructables licence record in `docs/upstream-license.txt`). This remix is shared under the same licence: credit the original author, non-commercial use only, and share changes under the same terms. The firmware in `firmware/` was written new by Hawkridge and is MIT licensed (`firmware/LICENSE`); the original code linked from the article has no licence and is not included.

Changes in this repository: new firmware written by Hawkridge (inverse kinematics and a creep gait, Serial Monitor commands to stand, walk forward or back, stop and rest, zero-angle calibration stored in EEPROM, staggered servo start-up, a pose check before any walk and an idle rest; compile- and unit-tested, not yet run on a physical build), a separate 5 V servo supply through a Sensor Shield V5 instead of a bent shield pin, a Bill of Material with US-available parts and every screw size on its own row, and a rewritten build guide. Print files unchanged.
