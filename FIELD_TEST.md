# Cascade skills field test

## One autonomous for every field

There is now **one** autonomous. Tape marks or real goals, the 144 in practice field or a 140.41 in VEX competition field: the same moves, the same speeds and the same checks run everywhere. What you practise on tape is exactly what runs at a competition.

## Choosing a run on the Brain

The **AUTON** screen opens with **Full 9 - Right** and **Auto** selected. Tap a route before enabling autonomous. A checkmark and a turquoise highlight show the selection immediately. No confirmation tap is needed. Use the usual competition or Skills controls to start the run.

![Simulated Brain screen showing the six autonomous presets and three field size options](auton-selector.png)

| Screen button | Start | Finish |
| --- | --- | --- |
| Full 9 - Right | Preload at toggle 1, turn right to A | Four on A, four on B, toggle 2, then black |
| Loader only (6) | Empty claw facing A, three pins already on A | P4 through P9, ending on black |
| Preload left or right | Preload at toggle 1, turn toward the chosen side | Stop after A1 |
| 3 pins left or right | Same as preload, then collect the two floor pins | Back 4 in off A3, lower the lift and complete the goal orbit. Stop before loader 1 |

Left and right are from the robot’s perspective at the start. Only the short openings have a mirrored route. For all starts except loader practice, set the lift fully down and square the rear against toggle 1, with the claw facing into the field. For loader practice, start halfway between A and the second floor pin with the lift down.

The orbit turns only as far as needed to face parallel to the starting wall. **3 pins right** and **Full 9** aim for +90° and use ports 5 and 7 when they can see the wall. **3 pins left** aims for −90° using the tracked heading because those two sensors face away from the starting wall.

**Field size** uses inches between the inside faces of the walls. Choose **Auto** to measure at toggle 1, **144** for the practice field or **140.41** for the competition field. In loader practice, Auto assumes 144 because the starting position prevents a wall-to-wall measurement.

**Field map** opens the live map. Tap **AUTON** on the map to change the selection while disabled or in free drive without field control. Tap elsewhere on the map for diagnostics, then tap again to return. Autonomous opens the map and locks in the run and field size. Restarting the program restores the defaults. The color swatch shows the existing `teamColor` setting.

## Full Skills sequence

1. **Before anything moves**, Auto checks the width using port 4 and port 7 or 5. If the measurement fails, the program warns and uses 140.41 inches. Select the correct fixed size for your next run if needed.
2. It places every mark from that field: Goal A, Goal B, both floor pins, the loader pickup, black and toggle 2 (see the table below).
3. It sets toggle 1, drives straight forward to A's line, turns right and drives straight into A to score the preload square. Pin 1 and pin 2 each get one turn and one straight drive. After A3 it backs 4 in straight off A (measured by the tracking wheel), squares to the wall with ports 5/7, scores loader 1 on A, builds B with loaders 2–5, then takes loader 6 across to toggle 2 and black.
4. It never pushes against a goal. It stops on the mark and releases, so it works the same with tape or real goals. Every goal exit backs the first 4 in almost straight with the lift up (the claw slides off a real stack), and the lift only lowers once the tracking wheel has measured those 4 in.
5. Nothing stops the run. Every problem (a missed reading, a slow or jammed lift, a stalled claw or intake, a drive that can't move, a dead motor or sensor) shows a WARN on the controller, the step that hit it ends early with the drive stopped, and the route carries on with the next step. A stalled lift stops pushing and holds where it is.

### Field marks

Distances are from the **inside faces** of the loader wall and the side wall. A field between the two sizes gets positions in between.

| Point | Practice field (144 in) | VEX field (140.41 in) |
| --- | --- | --- |
| Starting chassis center at toggle 1 | 7.875, 69 | 7.875, 69 |
| Goal A | 24, 48 | 23.11, 46.66 |
| Goal B | 48, 24 | 46.66, 23.11 |
| Pin 1 (floor) | 48, 48 | 46.66, 46.66 |
| Pin 2 (floor, mat junction) | 24, 24 | 23.11, 23.11 |
| Loader pickup (roller midpoint) | 3.74, 11 | 3.74, 11.44 |
| Loader turn spot (port 6 reads the taught 130 mm) | about 13.1 from the side wall | same |
| Crossing to toggle 2 (robot center) | 9.75 from the side wall | same |
| Toggle 2 contact | 72, 0 | 70.2, 0 |
| Black goal | 72, 72 | 70.2, 70.2 |

The VEX-field numbers come from the VEX field drawing. Check Goal A and Goal B on a competition field before trusting them: measure each from the loader wall and the side wall. If they differ, change the competition values in `mark(...)` at the top of `autonomous()`.

### What was tested

- **Standard simulator, `sh tests/run.sh`, all passing:** the full route on the practice field (7 scenarios), the full route on a VEX field (the same 7 plus a 494-run sweep with up to 3% turn error and sensor dropouts, and about 30 fault scenarios: blocked or frozen sensors, toggle failures, lift, claw, intake and drive faults), and the loader-only practice start (15 scenarios plus 378 harsh runs).
- **Realistic simulator (speed-up and braking limits, sensor delay, skid, noise), 120 runs per field:** practice field average 50.0 s, VEX field 49.2 s, slowest 51.9 s. No run stopped; every run scored all 9. One practice-field run and two VEX-field runs missed one pickup or score by 3–4.4 in; everything else was within 3 in.
- **Goal clearance:** while backing off and turning near A, the goal center never came closer than 4.1 in to the chassis sides, back or front corners. Passing B on the way to toggle 2, the closest was 0.4–0.9 in in the harshest runs (3% turn error) and about 2 in or more normally.
- None of this has run on the robot yet. Acceleration and braking are still estimates; your braking measurement will tighten them.

### Loading the program

Open the **skills** folder in VS Code with the VEX extension. Build and download to the selected V5 slot. The project uses SDK V5_20240802_15_00_00.

## What the robot does, in order

These are the distances requested at the start of each drive and the relative turns requested in a nominal SK6 simulation. On the real robot each request depends on the measured position. Turns are from the robot's current heading, so left and right follow the front claw. The drive can brake roughly half an inch early going forward or 0.85 inches early in reverse. Backing from A with a valid rear reading uses a 0.40-inch braking allowance. Wall clearance and guide contact can shorten a move further. The times mark simulated releases.

### First red goal A

1. **Toggle 1 and pin 1, preload, 3.08 s.** Start facing into the field with the rear roller at toggle 1. Raise the lift to 7.5 inches while trying to set the toggle red. Check the starting position. Drive forward 14.75 inches, turn right 88°, drive forward 13 inches and nudge forward up to 0.75 inch. Lower to 0 and release.
2. **Pin 2, first floor pickup, 7.62 s.** Back up 13 inches. Start the intake, turn left 56° and drive forward 23.4 inches to the floor piece across from A. Raise to 10 inches and wait 0.10 s. Turn right 126° and drive forward 14.4 inches to A. Nudge up to 2.5 inches, lower to 4 inches and release.
3. **Pin 3, mat junction.** Back straight 16.25 inches from A2. Keep the lift up for the first 4 inches, then lower it while reversing. Start the intake, turn directly toward the junction and drive forward, slowing for the final 8 inches. Keep intaking for 0.16 s at the pin. Raise to 14.5 inches on the return to A, then lower to 10.5 inches and release.
4. **Orbit and pin 4, loader feed 1, 18.87 s.** Back straight 4 inches off A, then lower the lift while pivoting parallel to the shared starting wall. In Full 9, continue back about 29 inches past the mat junction using port 6. Turn left 90° and drive forward 11.5 inches into the loader for a cup with a pin. Raise to 21 inches, back out 10.5 inches, turn right 92°, drive forward 28.3 inches to A and nudge up to 2.5 inches. Lower to 17 inches and release.

### Second red goal B

5. **Pin 5, feed 2, 24.68 s.** Back 31.2 inches from A, lowering after the first 4 inches. Turn left 90° and drive forward 10.5 inches for a bare pin. Raise to 7.5 inches, back 10.5 inches, turn right 156° and drive diagonally forward 19.2 inches toward B. Nudge up to 2.5 inches, lower to 0 and release.
6. **Pin 6, feed 3, 30.21 s.** Back diagonally toward the loader turn for up to 21.3 inches. The wall check ended this move at 20.2 inches in the simulation. Turn left 152°, drive forward 11.7 inches and take a nested cup and pin. Raise to 10 inches, back out 10.5 inches, turn right 157° and drive forward 19.2 inches to B. Nudge up to 2.5 inches, lower to 4 inches and release.
7. **Pin 7, feed 4, 35.61 s.** Repeat pin 6's drives and turns. Lower the lift after the first 4 inches of reverse. Take another cup with a pin, raise to 14.5 inches and release at 10.5 inches on B.
8. **Pin 8, feed 5, 41.01 s.** Repeat that same trip with one more cup and pin. Raise to 21 inches and release at 17 inches on B.

### Toggle 2 and midfield black

9. **Pin 9, feed 6.** Back up to 21.3 inches from B, lowering after 4 inches. Turn left 152° and drive forward 11.7 inches to take a bare pin. Raise to 10 inches. Keep facing the loader and reverse 58.1 inches past B. Turn right 86° and back 3.5 inches to put the rear roller at toggle 2. Try to set it red. In the nominal run that finished at 46.58 s.
10. **Final release, 48.69 s.** Correct about 3° right, drive forward 54.3 inches to the midfield black goal, nudge up to 2.5 inches, lower to 6 inches and release. Brake and display the release counts and toggle results.

Each loader pickup keeps the intake running 0.15 s after arrival. The lift starts up, then the robot waits 0.12 s before backing out. The claw reverses at 100% for 0.50 s on the preload and 0.28 s on every other release. A toggle gets up to 2.2 s to confirm red, including a slower retry. If the color never confirms, the robot flags that toggle and continues unless there is a separate fault.

**Checking the preload release.** Tap the Brain map for diagnostics. The fourth row shows `A1rev` followed by the degrees the claw motor turned in reverse. A reading below 15° triggers a claw warning. A positive reading confirms motor movement, but the pin can still be stuck. A position warning alone allows the preload to eject. If the approach was also blocked, the robot skips that release.

## Editing a pin

In `src/main.cpp`, search for `void autonomous(void)`. Each P1–P9 section lists that pin’s moves. P1 is the preload, P2 is the first floor pickup, and P3 is the second. The numbers on the Brain match these sections.

**3 pins right** and **Full 9** use the same P1–P3 commands and goal orbit. **3 pins left** uses the same adjustments and mirrors the Y direction for the two floor pickups. The preload presets stop after P1. Choose the [run on the Brain](#choosing-a-run-on-the-brain) before starting.

### Adjusting one point

The first pair of numbers on a pickup or score line is the **{X, Y} adjustment in inches** from the field mark. With `{0, 0}` the robot aims at the original mark. Positive X goes away from the starting wall. Positive Y goes left when facing forward at the start. On a score line, the second pair gives the lift clearance and release heights in inches.

| To change | Edit in `autonomous()` |
| --- | --- |
| First floor pickup 1 inch closer to the starting wall | In P2 change `bot.pickUpFloor1({-5, 0}, 3)` to `bot.pickUpFloor1({-6, 0}, 3)`. The 3 adds travel along the approach. |
| Third loader pickup 1 inch toward +Y | In P6 change `bot.pickUpFromB(3, {0, 0})` to `bot.pickUpFromB(3, {0, 1})`. |
| B2 score 1 inch closer to the starting wall | In P6 change `bot.scoreAtB(2, {0, 0}, {10, 4})` to `bot.scoreAtB(2, {-1, 0}, {10, 4})`. The lift still clears at 10 inches and releases at 4. |
| Turn 1 inch farther from the side wall on loader visit 1 | In P4 change the last number in `bot.pickUpFromA(1, {0, 0}, 0)` to `1`. This adds 25.4 mm to the port 6 stop distance. |

### Other settings

- **P1** uses a first-drive adjustment of −5 inches and a 500 ms claw reverse. Later scores default to 280 ms.
- **P2 and P3** each use the first number in `backUp` for the straight reverse. To adjust the P3 target, edit the {X, Y} offsets in `bot.pickUpFloor2({0, 0})`. Recheck corner clearance at Goal A if shortening the reverse.
- **P4 through P9** use the loader visit number first on pickup lines. The first number in `scoreAtB` is the stack level. Each call can have its own adjustment.
- **P9** uses `blackLift` for both crossing and scoring. The final numbers in `crossToToggle2` and `scoreBlack` set the crossing lane’s wall gap and the drive off the toggle.
- For advanced adjustments, `pickUpFromB` accepts an optional offset from the start of the return curve and an X distance from the corner. `scoreA4` and `scoreAtB` accept an optional loader exit offset from the corner. The shared field marks live in `setFieldMarks` above the routine.

Rebuild and download after editing the code. Switching presets on the Brain requires no rebuild.

## Check lift travel before running autonomous

1. In driver control with the lift fully down, tap and release **Y**. This zeros the encoders, shows both motor angles and makes **R1** raise and **R2** lower slowly. Keep clear of the moving lift and rollers.
2. Check that the angles increase together. Measure actual claw travel from the bottom. At the current scale, 7 inches should read about 296° on each motor. **X teaches the 7-inch position** for this program run. Only press it at a measured 7 inches. Leave it alone during the clearance check.
3. Use a real three-pin stack and a fourth cup with a pin nested in it. Check the cup can pass above the top pin and lower onto it without the claw hitting the stack. The planned fourth approach is **21 inches or 888°** and the release is **17 inches or about 719°**. These are estimates. Stop raising before binding or reaching a mechanical limit. If travel is insufficient, skip the full run and record both angles and the measured heights.
4. Lower fully and restart the program after measuring to exit slow mode. A restart restores the scale in `src/main.cpp`. Autonomous zeros the lift wherever it starts, so always start fully lowered.

| Destination | Approach travel | Release travel |
| --- | ---: | ---: |
| A or B, pin 1 | 7.5 in | 0 in |
| A or B, pin 2 | 10 in | 4 in |
| A or B, pin 3 | 14.5 in | 10.5 in |
| A, pin 4 (loader 1) | 21 in | 15 in |
| A, pin 5 (loader 2) | 27.5 in | 23.5 in |
| Black | 10 in | 6 in |

The route scores five on A (preload, floor pins 1 and 2, loader 1 and 2), three on B (loader 3 to 5) and black (loader 6). A5's heights are estimates: measure them before relying on that score, and lower them in `autonomous()` if the lift can't travel that far.

All values are provisional claw travel from the lowered position. The program checks both encoders before the scoring drive and again at release. It holds each upper release height until the robot has backed away 4 inches. A jam, large motor mismatch or missed height can stop the route. Verify the lower placements too.

## Loader card

Start with empty goals, one red/yellow preload and the two floor pickups. This plan assumes each floor pickup carries a cup with a pin. Use the red loader. The robot cannot tell whether a pin arrived or whether it has a cup.

| Feed | Prepare | Destination |
| --- | --- | --- |
| 1 | Cup with a pin nested in it | A, pin 4 |
| 2 | Bare pin | B, pin 1 |
| 3, 4, 5 | One cup with a nested pin each time | B, pins 2, 3 and 4 |
| 6 | Bare pin | Black, after the second toggle |

Each upper pin needs a cup between it and the previous pin. A red optical reading alone cannot establish a score. After the robot moves away, check that each toggle is fully seated on red. Check the visible pin halves and the robot's final position in midfield. See the [V5RC Override manual](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d) rules SC2–SC6, SG11 and RSC2–RSC4.

## Field checks

1. Place the robot square on its usual mark with the rear at the first toggle. Photograph the top row of raw millimeters. Zero means no valid return. The rear sensor can be too close to the wall to report.
2. Select **3 pins right** and run the opening from the same spot three times. It stops automatically after the orbit. Record the third release time, which way either pickup missed, the A3 roller coordinates and the orbit result.
3. With only loader 1 staged, test through A4 and disable after backing clear. Verify the fourth cup actually nested and the retreat left the stack upright. Check the aligner's tolerance for sideways error.
4. For the full run, prepare all six feeds. Watch the first turn to the loader, the approach to B, both tall stacks, the crossing behind B and the last toggle. Photograph the results screen and record a side view of each fourth placement. If a run stops, record the first failed leg.

## Loader wall resets

The [VEX field drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/FieldElementLocations.png) puts toggle 1 and the red loader on the **same starting wall**. The nominal loader center is 3.74 inches into the field and 11.44 inches from the perpendicular side wall. The code retains the team's starting frame, with the starting wall at X −7.875 and side wall at Y −69. Verify the starting offset and the actual pickup depth on your field.

With the robot disabled, square the front claw to the loader. The modeled gap between the **left** chassis edge and side wall is about **4.32 inches**. Ports 5 and 7 should read roughly **118 and 130 mm** respectively. These are extrapolations from the 200 and 400 mm calibrations. Check them on the actual robot. The raw readings differ even when parallel.

| Travel | Sensor | What it measures |
| --- | --- | --- |
| Facing A, forward and reverse | Left pair, 5 and 7 | X from the starting wall |
| Backing from A to the turn | Rear, 6 | Remaining distance, braking and the Y reset on both trips |
| Facing the loader, forward and reverse | Left pair, 5 and 7 | Y and angle from the side wall |
| Forward to A or black | Rear, 6 | Progress from the perpendicular wall after the turn |
| Diagonal to B | Rear, 6 and left pair, 5 and 7 | X and heading when the beams see the starting wall |
| Diagonal to and from B | Right, 4 | Y from the angled beam and room to turn on the return |
| Backing past B with pin 9 | Left pair, 5 and 7 | Y from the side wall |
| Backing to toggle 2 | Rear, 6 | A close, consistent reading can shorten the final reverse |
| Facing black from toggle 2 | Left pair, 5 and 7 | X from the starting wall when visible |

On both reverses from A, the rear beam faces the **perpendicular wall**. The turn mark puts the chassis center 11.44 inches from that wall, or about 3.57 inches from the rear edge. The robot starts braking about 0.40 inches before that mark. On the nominal simulation the edge gap was about 3.95 inches at braking. With the robot square, expect roughly 90 mm raw on port 6 there. Check this with a tape measure because the near-range calibration uses measurements made at 200 and 400 mm. The numerical target is set by `loader.y`. Change `rearBrakeLead` in `src/main.cpp` to adjust when the robot starts braking.

The controller checks the rear range against tracking-wheel travel and uses three consistent readings. A brief loss of the beam uses the last correction and the tracker for up to 2.5 inches. A longer gap falls back to odometry. The display shows **P6 2/2** if both reverses finished with recent port 6 fixes. Check the clearance of the rear corner throughout the turn.

On the side walls, three consistent readings can correct a coordinate by up to 2 inches. At the loader the controller also checks the angle using seven valid paired samples. On other legs it can estimate drift over at least 5 inches of travel. The tracking wheel measures forward travel. No front sensor confirms the pickup depth. With a missing view the robot can continue on odometry, so watch clearance closely.

## Aligning the claw on the way to a goal

After backing out of the loader, the chassis turns to the target. The drive recomputes the bearing and distance to the goal after each accepted position correction. Port 6 measures the wall behind the robot. No sensor directly detects the goal in front of the claw.

- **A4** uses the growing rear distance to correct Y. The two left readings correct X and the change in side distance over several inches helps estimate heading.
- **B1–B4** use ports 5 and 7 just after the turn, while both angled beams are still in range. Their difference estimates the angle to the starting wall. Near the corner the controller requires the left pair to corroborate a rear measurement of X. Port 4 supplies Y.
- **Black** uses the same wall directions as A4. Rear corrections start after the first 10 inches to clear toggle 2.

A correction from the rear beam requires three consistent measurements, forward tracker motion and a growing range. Missing or rejected readings leave the controller using the remaining valid sensors and wheel tracking. Corrections finish before the straight push against the guide.

## Monte Carlo localization

`include/field_mcl.h` keeps 300 possible robot poses (position and heading) spread around the estimate. Every pose update moves them with the wheels. Every 40 ms each one is scored by how well the four distance sensors match the four walls in `field::practiceMap`. Readings of zero, beams that hit a wall at a shallow angle (where they slide along or pass through clear walls) and walls more than 72 inches away are ignored. A short reading counts as something in front of the wall, not as proof the pose is wrong.

The filter does not overwrite the EKF. Each update it nudges the EKF toward the cloud's average by at most 0.15 inch and 0.25 degrees, about 3.7 inches per second, so a large error is pulled back in over a second or two instead of being thrown away. After each resample, 3% of the poses are redrawn widely around the EKF estimate so the cloud can recover. The Brain shows **MCL fixes/updates** at the end of a run.

**The map must match your field.** The sensors see walls, not tape. If the practice walls or tape are not where `practiceMap`, `seam1`, `seam2` and `loader` say, the robot will place itself correctly against the walls and still go to the wrong tape spot.

In simulation, with the start 8 inches off, the B stops landed within 0.1 inch and every loader pickup within 0.5 inch, against 8 inches before the rebuild.

## Taught readings and soft stops

The `taught` block near the top of `src/main.cpp` holds raw readings measured on the practice field: port 6 at the loader turn spot (130 mm), and ports 5 and 7 at the pickup (150 mm, port 5 reading 4 mm more when square). Re-measure them if the field changes.

There are no emergency stops: a turn that comes up short, a drive that does not move, a heading check, a tracking-wheel glitch, a slow or jammed lift, a stalled claw or intake, an unplugged motor or a lost encoder all log a warning, and the route continues from where the robot actually is. With a lost sensor the robot keeps driving on what's left (the drive encoders or the tracking wheel), so it can be far off. The **controller screen** keeps the last warning on row 2 and the step on row 3.


### Two readings still to teach

Both are sensor 6 (port 6, the rear sensor), read from the Brain's top row with the lift down. Put them in the `taught` block at the top of `src/main.cpp`. While a value is 0 that move stops on the filtered position instead, so the code runs either way.

| Setting | Where to put the robot | Simulator estimate |
| --- | --- | ---: |
| `rearAtFirstTurn` | Set to 420, calculated for a straight wall with the rear edge 16.1 in from the loader wall (robot center on A's row). The practice field's wall bows in there, so a reading taught on it (460) is not used. The first drive stops on this reading and then resets the robot's position from it. | 420 mm (set) |
| `rearAtA` | Facing 90 degrees (claw toward A, parallel to the loader wall), rollers exactly on A's tape. Used for A4. | about 826 mm |

### Loader to Goal B without stopping

On pins 5 to 8 the robot backs out of the loader at full speed to 4 in past the turn spot, without braking, then turns right (6 V at most) and starts driving toward B as soon as it points within 70 degrees of it. Below 12 degrees, and once the lift is at clearance, the normal B approach takes over with the same sensors and stop. It never drives toward B before the lift is up. In simulation this took the run from 52.2 s to 48.3 s with the same B accuracy, and the closest corner stayed 2.5 in or more from the side wall.

### Goal B back to the loader without stopping

On pins 6 to 9 the robot backs off B along the diagonal, stops backing 12 in before the turn spot without braking, then turns left (6 V at most) while driving down onto the pickup line, 11 in from the side wall. Below 12 degrees, roughly along the line and with the lift down, the normal loader entry takes over: the rollers steer onto the line and ports 5 and 7 square the robot, held within 4 degrees of the filter's heading so a slightly wrong taught square value cannot tilt the entry. The stop facing the loader to read the wall is skipped on these trips. With both directions curved the simulated run takes about 46 s, against 52.2 s before.

### Leaving toggle 2 for black

The toggle 2 approach backs the rear into the side wall. Turning toward black from there drags: the wheels count rotation the chassis never makes, and in simulation that left the heading estimate up to 6 degrees off for the long drive, so the robot drifted and swerved at the end. The robot now rolls 3 in straight off the wall before it turns. Pin 1's A2 score also rolls onto A's tile line first, so A2 lands square.

### Robustness settings (from the realistic simulation)

- **Braking:** `brakeDecel` (220 in/s^2) in `src/main.cpp` sets how early every tape stop brakes, using stop distance = speed^2 / (2 x brakeDecel). Measure your robot: drive straight at full speed, brake, and measure how far it rolls; brakeDecel = speed^2 / (2 x distance). Too high makes it roll into the loader wall; too low only stops it a little early.
- **Sensor delay:** `SENSOR_LATENCY` (0.055 s) is how late a distance reading describes the robot. The wall filter scores readings at where the robot was then. The desktop simulator has no delay, so `tests/run.sh` builds with 0.
- **Port 6 stops:** a reading is only trusted after three in a row agree with each other and with the robot's motion, and later readings more than 2 in off what the motion predicts are ignored. This stops one bad return (a pin, a hand) from ending a reverse early.
- **Wall filter corrections:** each correction moves only its own coordinate, so a slightly late sideways reading cannot drag the forward position along with it.
- **Toggle 2 to black (tape):** one curve to the right of the pin at (72, 48), into black on the 135 degree diagonal.
- **Orbit:** on tape a failed square-up at A3 warns and the route continues.

### Speed settings

- Final approaches use `approachVolts()`: 2.2 V plus 0.9 V per inch left, with a 1.6 V floor (was 1.35 V + 0.68 V/in, 1.1 V floor). The last part of every loader entry keeps the old gentle taper, because the loader wall is right in front of the rollers.
- The lift rises while the robot drives to a goal. The robot only holds if the lift is still below clearance in the last 14 in.
- Fixed pauses: 40 ms after starting the lift (was 100-120 ms) and 100 ms of intake at the loader (was 150 ms).
- No small (under 10 degree) straightening turns before backing out; steering corrects instead.
- Turns stay at 6 V.
- Floor pins (pin 1, pin 2) slow down only for the last 4 in instead of 10 in; the ratchet claw takes them at walking pace.
- Wall readings only correct the direction they measure. With only the side wall in view (backing out of the loader), the along-wall position comes from the tracking wheel alone. Before this, the filter could drag it up to 6 in and cause occasional 5-10 in misses at B and the loader.

In the realistic simulation these took the run from 56.0 s to 52.5 s on average; the opening's straight drives to the floor pins take it to about 50.4 s.

### Opening path

**Claw during a carry.** After every pickup (pin 1, pin 2 and all six loader pins) the claw keeps intaking all the way to the goal. It never stops or reverses until the release spin at the goal. The preload is not picked up, so it is unchanged.

**First straight and floor pin 1.** The third argument of `scorePreload` shortens the drive by 5 inches. Port 6 stops at 293 mm instead of 420 mm on the practice field. The last argument of `pickUpFloor1` adds 3 inches along the pickup approach. Zero removes the corresponding adjustment.

**Loader to B: back up, turn, drive in on the diagonal.** On each B trip the robot backs straight out along the loader line until B is 45 degrees off (the turn spot: about 25 in back, center about 37 in from the loader wall and at least 13 in from the side wall). It turns in place to face B, then drives straight into B's corner at about 45 degrees. The trip back reverses along the same line to the turn spot, then curves onto the loader line and in, without stopping. `scoreAtB`'s fourth number (`backTrim`, default 0) moves the turn spot further back (+) or closer (-), which makes the angle shallower or steeper.

**Slower carries to the goals.** The drives that carry a loader pin to its goal (A4, A5, B1-B3, the crossing to toggle 2 and black) run at `carryScale` (0.8, next to `pinSlowInches` in `src/main.cpp`) of their old power, so the raised lift shakes less. The realistic simulation now finishes in about 55-57 s, so there is little time left to slow them further: below about 0.75 the run may not reach black before 60 s.

**Bad sensor readings are ignored instead of followed.** `sensorGateInches` (4 in, near `warn()` in `src/main.cpp`) is how far a distance-sensor reading may disagree with the wheels (tracking wheel and drive encoders) and still stop, steer or reset the robot. Beyond that, the reading is ignored and the robot carries on with its wheels. This covers the port 6 stop on the first straight and the position reset after it, the port 6 turn spot leaving A, and the rear range on the B and toggle 2 reverses. The gradual field filter uses twice that (8 in), because it only moves the position 0.15 in per update. When a reading is ignored, the Brain shows `Ignored <sensor> <difference> in` and the log has a `SENSOR_IGNORED` line. Lower the number to trust the wheels more; raise it if the walls need to fix more wheel slip.

**Pin 1 and pin 2 open-claw approach (trial).** On the way to pins 1 and 2, the claw spins in reverse at 6 V (open), then switches to full intake 1.5 in before the claw reaches the pin, so the reversing rollers don't push the pin away. `pin1IntakeLead` in `pickUpFloor1` and `pin2IntakeLead` in `pickUpFloor2` set that switch distance for each pin: raise it if the pin gets pushed before it's grabbed, lower it toward 0 to switch closer to the pin. `openClawVolts` near `collectPin` sets the reverse power for both. The loader pickups intake from the start (no open approach).

**Loader trips from A turn exactly 90 degrees and drive straight in.** After backing out of A to the port 6 turn spot (130 mm, about 12.7 in from the side wall), the robot turns left to face the loader, takes the wall reading, then squares up to within 1 degree and drives straight in on the line it stopped on. It no longer angles about 4 degrees to slide onto the 11 in pickup line, so on loader trips 1 and 2 the claw meets the loader about 1.7 in out from its center (toward the field). The `{X, Y}` numbers in `pickUpFromA` move that pickup if needed. Trips from B still curve onto the 11 in line.

**Fixes after the next real-field run.**
- The preload was not released: with the claw stopping 2 in past the goal center, the robot center is only 6 in away, so an ordinary 2 in sideways offset read as about 20 degrees and the release check skipped it ("skip release" on the controller). The check now asks how far the goal sits to the side of the claw's line: up to 2.5 in (and within 27 degrees) releases.
- Pin 1: the claw drives 3 in further (the last argument of `pickUpFloor1`).
- The earlier approach to floor pin 2 risked hitting B. The current P3 pickup turns toward the junction immediately after backing straight off A. It uses wall readings while moving and skips the old diagonal reverse and stationary wall check.

**Fixes from the IMG_2250 real-field run.**
- A2 released short: when the robot reached a goal before the lift was at height, it waited about 14 in out, and the drive's stall check ended the drive after 0.45 s, so the pin was released there. Waiting for the lift no longer counts as a stall; the robot finishes the drive once the lift is up.
- An earlier approach missed the second floor pin by about 5 inches sideways. Check the roller midpoint against the junction on the first runs of the direct approach, especially if the wheels slip.

**Fixes from the IMG_2248 real-field run.**
- The first straight now drives along the heading the robot already has. Before, it aimed at a fixed point; when the start estimate was an inch or a degree off, the robot turned on the spot first (the "right side forward" swing).
- Every goal stop is 2 in deeper (`GOAL_DEPTH = 2`): the rollers stop 2 in past the goal center, so the claw sits over a real goal post. The old physical-goal route used the same stop.
- During that earlier test the pin trims and extra approach distance were set to zero because they were taken from a run with the first-drive error, and in IMG_2248 they made the claw clip both pins and knock them over. The last 8 in into each floor pin are slow again (it was 4 in, fast enough to knock a standing pin over).
- After the first straight's port 6 stop, the position correction uses the middle of five readings, and only if they agree. A single glitched reading could shift the whole opening by several inches.

After the first drive the Brain's diagnostics page (tap the screen) shows `Drive1 trk X enc Y P6 Z`: inches measured by the tracking wheel, inches by the drive encoders, and port 6 in mm. They should agree within about an inch. If `trk` is well below `enc` (for example 16 against 25), the tracking wheel is skipping or lifting on the launch: check its spring and that it touches the mat. The USB log has the same numbers as `FIRST_DRIVE`.

A1 is approached square, as before. The floor pins and the rest of A use one turn and one straight drive each:

1. Drive straight forward from the start wall to A's line, turn right once to face A and drive straight in, so A1 lands square.
2. Back 10 in straight out of A, turn to face pin 1 and drive straight at it.
3. Turn at the pickup and drive straight into A2, about 10 degrees off the tile row.
4. Back 16.25 in straight out of A2, turn to face floor pin 2 at the mat junction, then drive forward to pick it up.
5. Turn and drive straight up into A3. The orbit then squares the robot to 90 degrees before the loader trips.

Test the opening with **3 pins right** or **3 pins left**. Watch the chassis corner nearest A as the robot turns for P3. With the 16.25-inch reverse and direct pickup, the median time from the second release to the third pickup was 2.6 seconds in simulations with 55 ms of sensor delay. Check clearance and timing on the real field.

`rearAtFirstTurn` stops the first forward drive; the A3 approach is slightly angled, so `rearAtA` only stops the A4 approach.

In the realistic simulation the whole run averages about 50.4 s on the practice field and 49.7 s on a VEX field (slowest 52.2 s) of the 60 s.

## Checking the third pickup and the first loader trip

At the third pickup, look straight down at the **midpoint between the two claw rollers**. It should be over the mat intersection one tile toward the loader from A. The robot starts facing up in the test clip, so an opening that misses high needs a correction toward the starting wall.

On tape the roller mark is X 16.125, Y −45 inches, with 8 inches of reach. With physical goals it is X 14.75, Y −45 inches, with a commanded reach of 7.6 inches to allow for stopping tolerance. Both modes run the intake for another 160 ms. The position printed on the Brain comes from odometry. Use the actual roller location to check that estimate. For an isolated pickup adjustment, change `thirdPin` inside `autonomous()` and leave `loaderTurn` alone.

After A2 the tracker must measure 4 inches of straight reverse before the chassis turns or the lift lowers. The robot then aims for the pickup. An ordinary turn that binds briefly gets one braked retry for the remaining angle. A persistent jam or a substantial reversal ends the run.

After A3 the target is **90°**, horizontal in the test video and parallel to the starting wall. Ports 5 and 7 determine whether to pivot left or right when the readings agree. A nearly square approach needs very little movement. The tracker checks the first 4 inches of reverse at the release height. The chassis continues straight past the junction at Y −45. On tape the port 6 target is 130 mm. With physical goals the loader lane is at Y −57.56. The robot then turns **left to 180°** and approaches the loader forward. The final 5 inches use a 2 V limit. The wall clearance check can end the reverse slightly early.

## What happens after a miss

The nine sections in `autonomous()` run in order. A short pickup, a passed waypoint or a move that times out after making progress can log a warning and hand the next command the current position. A stalled launch gets one braked retry when there is room. If the goal is out of reach or the aim is wrong, the robot skips the release and keeps the later pin numbers. A skipped release can leave the previous pin in the claw. Check the actual stack.

The checks below, in `namespace recovery` and the drive helpers, identify close approaches. A larger miss can still continue with a warning.

| Situation | What qualifies as close |
| --- | --- |
| Turn to the next drive | After one retry, the remaining error is at most 8° and the robot has turned at least 3° the right way and reduced the error. The drive steers out the rest. |
| Turn point or other chassis waypoint | It has braked within 2 inches and the tracker confirms at least 2 inches of travel in the requested direction. |
| Pickup | The same travel check passes, the robot is within 1 inch of the requested reach and within 8° of the approach angle. At the loader it must also be within 1 inch of the lane centerline. A release can still be empty if the claw missed. |
| Lift at pickup or release | The normal target is within 0.20 inches. Both motors can settle within 0.35 inches for 150 ms. Clearance above a stack still requires 0.20 inches. The lift wait allows up to 1.4 seconds. |
| Return to A with pin 2 or 3 | The drive has up to 1.4 seconds and allows 0.32 seconds without progress. |
| Seated at a goal | Up to 20° of bearing error as before, or up to 27° when the estimated sideways offset is at most 1.5 inches. The goal must still be within 10 inches. |

A short reading too early on a loader return causes a brake and a fresh check. Three clear readings allow the reverse to resume once. A blocked turn, a stuck guide or drive, reversed rotation, loss of encoder feedback, an unsafe orbit, a failed lift clearance check or a jammed mechanism can still hold the motors for the rest of the run. Competition disable and the 60-second limit remain in effect.

## If the robot stops

Since the merge, most rows below are warnings that let the run continue (the controller shows WARN and the reason). The guide-related messages (guide blocked, orbit against the guide) come from the old physical-goal route and no longer occur. A STOP now means a hardware fault: drive stalled, intake stalled, claw stalled, lift stalled or unequal, a missing encoder or sensor.

Use 60-second Skills mode. Watch for **P4 reverse parallel to wall** and then **P4 left turn / loader 1**. If a step fails, photograph the entire screen before restarting, including the bottom row, STOP reason, elapsed time and port readings.

| Brain message | Meaning |
| --- | --- |
| STOP 5, 6 or 7 turn | Check the bottom row. These legs return pin 2, leave A2 and aim for pin 3 respectively. Check for binding or wheels turning in opposite directions to the requested turn. |
| STOP 6 guide blocked | The tracking wheel did not confirm a straight 4-inch exit after A2. |
| SK6 A3 release | The third roller release command is starting. |
| SK6 turn | The displayed angles are travel so far and the requested change. The turn can maintain up to 3.2 V of differential drive against the guide. |
| SK6 parallel / estimated | The pair on ports 5 and 7 or the drive encoders finished the turn. |
| SK6 clear first | The turn only partly finished. The wall pair confirmed progress and a suitable exit angle. The robot backs clear before completing the correction. |
| STOP 8 orbit | The turn failed the motion or heading checks. Check the guide for binding and the view from ports 5 and 7. The SK6 row gives the turn result. |
| STOP 9 guide blocked | The tracker did not confirm a straight 4-inch exit. Check for a snag and verify the tracking wheel is on the mat. |
| STOP 9 loader heading | The robot cleared the guide but could not align closely enough with the loader lane. |
| rear blocked / side blocked | Port 6 or 4 repeatedly measured too little room for a turn, or saw the wall unexpectedly early. Check the reading and the robot's actual clearance. |
| Auton mode ended | The Brain saw autonomous mode end before the routine returned. Check the elapsed time, competition mode and enable state. |

The guide can slide the chassis sideways as it pivots. Three stable wall pairs can correct up to 4 inches of sideways displacement at the end of the orbit. During ordinary lane travel, the tighter 2-inch gate still applies. On a partial turn, the robot checks a fresh set of five wall pairs while braked. It needs evidence of at least 3° of rotation toward parallel and a projected sideways departure of at most 1.25 inches over the 4-inch exit.

USB STOP gives elapsed seconds, leg, active step and the reason the routine ended. RECOVER means the robot accepted a small error and continued. DRIVE_MISS shows leg, status, remaining inches, heading error in degrees and tracker travel. MODE_END indicates that the competition mode ended early.

USB STEP shows the active pin and action. TURN_RETRY gives the leg, measured turn and residual angle. ORBIT_START shows the measured wall error and heading correction. ORBIT records give elapsed seconds, result, requested turn, measured turn, remaining error and peak turn voltage. ORBIT_X gives the new X coordinate and correction. A3_ROLLERS gives the estimated and target X/Y values.

## Reading the Brain

| Display | Meaning |
| --- | --- |
| Start X Y H | Accepted startup axes. A dash means the nominal value was used. A flush start may show -YH. |
| A1, A2, A3 | Elapsed times for the first three releases. |
| Goals P6 and P5+7 | Loader practice only. Each count covers six scoring drives, A4, four on B and black. A smaller count means fewer drives received a usable wall reading. |
| Rear P6 or trk | Estimated rear edge gap at the brake command. The count shows how many A reverses used a recent port 6 fix. |
| MCL | Coordinate corrections followed by particle updates. Zero corrections can mean the wall readings already agree. |
| CHECK pins | The release count is short. Look for WARN in the USB log. |
| A3 rollers | Estimated roller coordinates at the end of the third intake. |
| Wall 6/6 | All six completed loader approaches used at least one wall reset. A smaller count can indicate an obstructed view or an incomplete run. Check the individual LANE records. |
| A3 before the first loader trip | Signed Y correction from ports 5 and 7. The rear gap replaces it on the first loader reverse. |
| SK6 | Orbit status and turn measurements remain visible after the opening. |
| P1 through P9 | The current pickup, score or transition. A STOP leaves this line visible. |
| A4 B4 Black1 | Nine release cycles with roller movement. A missed pickup can still produce a release cycle. Count the actual pins on the field. |
| T1 red T2 red | The optical sensor at each station saw red for at least 120 ms with the roller braked. Each station gets up to 2.2 seconds including one slower retry. |
| CHECK toggles | A question mark shows which station lacked a stable red reading. The route continues after an optical timeout. |
| STOP | Record the leg number and reason. Check the indicated tracker, drive encoders, claw, lift or alignment before repeating. |

Legs 1–8 cover the opening. Legs 9–28 cover the first five loader trips in groups of four. Legs 29–33 cover the final loader trip, lane, toggle and black goal. A turn between legs can report the previous leg number.

## Tuning and logs

- For a repeatable startup bias, compare several square starts with `startMM` in `include/start_pose.h`. Use median raw values in port order 4, 5, 6, 7. Keep the rear inset if port 6 reads zero at contact.
- Provisional mount offsets and wall locations are in `include/wall_sensors.h`. Goal centers, loader positions, reach and lift heights are in `autonomous()` in `src/main.cpp`. The shared `fourthClearance` constant also feeds the driver calibration display. Correct repeatable measurement errors before tuning PID gains.
- GOAL gives the leg, combined sensor mask, accepted groups, position correction in inches and yaw change in degrees for the added return checks. The side-wall corrections appear in LANE. Legs 12, 16, 20, 24, 28 and 33 are the six scoring drives.
- REAR gives the leg, range source, fix count, estimated chassis center distance at braking and target center distance in inches. MCL gives the leg, particle update count, sensor mask, resample count and X/Y corrections in inches.
- WARN identifies the leg and the reason for continuing. FINISH shows elapsed seconds, final leg, release count and warning count. STOP shows an interlock that held the motors.
- USB logs include START, POSE, SEAT, INTAKE, RELEASE and TOGGLE. RELEASE gives time, goal number (1 for A, 2 for B, 3 for black), level, left and right lift angles and roller travel in degrees. TOGGLE gives time, station, status, attempt and roller travel.
- LANE gives leg number, reverse flag, intended heading, sensor mask, reset count, cumulative position correction in inches and heading correction in degrees. The six loader entries are legs 10, 14, 18, 22, 26 and 30. A zero count means that leg used no sideways wall reset.
- In POSE, X and Y are inches, heading is degrees and sigma is modeled uncertainty. Add the sensor bits 1, 2, 4 and 8 for ports 4, 5, 6 and 7 respectively. A mask of 10 means both left sensors contributed.

## Reproducing the checks

Run `sh tests/run.sh` with a C++11 compiler. Use `TRACE=1 sh tests/run.sh` for the full console trace. The script checks localization and all seven tape opening cases before the alternate starts. It stops at the first failed assertion.

### Earlier physical-field results

The following table and stress tests describe the old physical-goal route, which was merged into the one route above. See the opening simulation above for the current tape build.

| Simulated case | Third release | Finish | Toggle result |
| --- | ---: | ---: | --- |
| Nominal | 12.63 s | 48.69 s | Both red |
| Drive 10% slower | 13.44 s | 52.28 s | Both red |
| Drive 25% slower | 15.28 s | 59.82 s | Both red |
| Both need a retry | 13.73 s | 50.77 s | Both red |
| Drive 10% slower, lift 30% slower, noisy walls, both retry | 15.35 s | 57.01 s | Both red |
| Bind after clearing A2 | 13.09 s | 49.15 s | Both red |
| Guide binds after 6° | 12.63 s | 49.23 s | Both red |
| Wheels slip after 6° | 12.63 s | 49.13 s | Both red |
| 250 ms pause returning pin 2 | 12.85 s | 48.91 s | Both red |
| First drive ends 1.63 inches short | 12.83 s | 48.89 s | Both red |
| Loader approach ends 0.87 inches short | 12.63 s | 49.01 s | Both red |
| Lift stays 0.30 inches above zero | 13.05 s | 50.15 s | Both red |
| One stuck, one brief flash | 14.53 s | 52.37 s | Both flagged |

Of 645 full-route simulations that reached the end, 644 attempted all nine releases. Three of those correctly flagged deliberately unconfirmed toggles. One additional run skipped a blocked B4 placement, completed toggle 2 and black, and reported eight releases. Separate fault tests check braking on persistent obstructions, a bound guide, lost tracking and mechanism faults.

With the Y estimate shifted by ±3.5 inches on both reverses from A, the simulated center was 11.76–11.79 inches from the wall halfway through the turn. Further tests included a frozen or missing rear sensor, a temporary obstruction, a stuck launch, and 1.8 inches of untracked lateral movement on each floor approach.

In 494 runs with 2% travel slip, a turn scale of 97–103% and varying sensor dropout timing, the largest third-pickup roller error was 1.57 inches. Across those 2,964 loader entries, peak sideways error was 0.75 inches and peak heading error was 2.29°. For the scoring approaches from the loader, the largest sideways release errors were 0.18 inches at A and 0.58 inches at B. In 104 trials combining guide contact, friction or partial turns with varying turn scale and sensor noise, the first loader entry missed sideways by up to 0.35 inches and 1.29°.

The smallest modeled clearance between the rectangular chassis and the side wall was **0.81 inches**. Clearance past B on the final crossing reached **1.29 inches**. Measure protruding mechanisms separately and check the first turn before trying a full-speed run.

The simulator assumes the loader is ready and does not model the Brain’s computation time. At 25% lower drive speed the time margin was only 0.18 seconds. Pin capture, cup nesting, stack stability, physical clearances, timing and toggle seating still need a field test.
