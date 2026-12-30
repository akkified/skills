# Match toggle controls

Set `teamColor` near the top of `src/main.cpp` to `"red"`, `"blue"` or `"yellow"`, then rebuild and download. This changes the color the rear roller seeks in autonomous and all three sensors seek in driver control. It does not mirror or replace the Skills route.

## Driver controls

| Button | Action |
| --- | --- |
| A | Switch automatic assist off or on. It starts on. |
| Down | Tap to turn the facing toggle to the team color. It spins in the usual direction until the color shows, then stops. |
| B | Tap for a timed attempt in the opposite direction. |
| Down + B | Stop the motor and prevent another automatic attempt on this pass. |
| Up | Hold for 0.6 seconds to reset the position as described below. |

Roller power comes from `toggleVoltsRed` (12 V) and `toggleVoltsOther` (10 V, for blue and yellow) near `teamColor` in `src/main.cpp`; autonomous uses the same numbers. The three rollers share the motor on port 9. The motor turns all three together. In automatic mode, the roller facing a mapped toggle supplies the only color reading used. The controller shows LEFT (port 2), RIGHT (port 1), or REAR (port 8). The driver keeps full control of steering, speed, lift and claw.

A **Down** tap works like a B tap in the other direction. It works with or without a map, and even with A switched off. If the toggle already shows the team color, nothing spins. Otherwise the roller spins until the color shows, confirms it for 120 ms, and stops. It gives up after 2.2 s, and holding Down longer doesn't extend that. Another tap starts a fresh try. There is no longer a hold-for-full-speed override. After a two-button cancel, release both buttons before trying again.

Automatic attempts require a nearby, illuminated face showing a different color for 40 ms. The motor brakes when it sees the selected color and checks for 120 ms of stable color. Loss of the selected reading brakes the motor immediately. A brief gap can resume on the same sensor. Automatic and B attempts last at most 2.2 seconds. A B tap can start before the roller reaches a toggle, even without a position estimate.

## Two triggers: map and wall

The assist has two ways to know a roller is at a toggle. Either one can start an attempt, and both feed the same color check, timers and buttons.

1. **Wall + color (first priority):** the distance sensor on that roller's side says the chassis edge is within `toggleWallGap` (3.0 in) of a wall, and that roller's optical sensor sees a toggle face. Right roller: port 4. Left roller: port 7, or port 5 if 7 has no reading; when both read they must agree on an angle under 30°. Rear roller: port 6. This needs no map, so it keeps working after the map is lost.
2. **Map (second priority):** the field position estimate (encoders, tracking wheel and the distance sensors matched to the field) says the roller is in the middle 25.8 in of a wall. This is the original automatic system. It catches a toggle the side sensor can't see, such as when that sensor has no reading or the left rail is too angled.

When both report a contact on different sides, the wall trigger's side is used. A running attempt keeps going if either source still sees that side, so one dropping out mid-turn doesn't stop the roller. The controller shows **AUTO** when the map is usable and **WALL** when only the wall trigger is available.

The wall trigger can't tell a toggle from anything else colored right against a wall, such as a pin or another robot. The 40 ms wrong-color check, the 2.2 s limit and Down + B limit the damage.

Driver control uses the field size autonomous measured. Without an autonomous in this program run, it uses the size picked on the Brain; **Auto** there means the 140.41 in field.

## Position and recovery

The driver starts with the last measured autonomous pose and encoder readings. A missed waypoint is fine if tracking stayed accurate. Wheel slip or an impact can still cause position error. Driver control uses the field size described above.

- **AUTO** means position tracking is available. **LOCK** means the attempt ended. Leave the toggle area for a quarter second before trying again automatically.
- **WALL** means the map isn't usable, but the wall + color trigger still works.
- **NO MAP** means automatic starts are suspended (no map and no distance sensors). Manual controls still work. Wall readings can restore a stale estimate. A missing start or encoder discontinuity needs a reset.
- **OFF** means A disabled automatic starts. **MAN** indicates a manual attempt. **COLOR?** means the team color setting needs correction.

To reset, place the rear roller squarely against the **center** of any toggle with the claw facing into the field. Stop, center the sticks and hold Up until **RESET OK** appears. The rear optical sensor must see the face. Release Up. The reset treats that wall as the starting wall because the four toggle locations are rotationally symmetric.

## First field check

1. Check the side optical centers. The starting estimates are 2 inches from the back edge on each side. Adjust `leftRollerFromBack` and `rightRollerFromBack` if needed. The rear roller is assumed centered.
2. Try a slow pass with a toggle already on the chosen color. Confirm the controller names the facing side and the motor stays stopped. Repeat on the other side and rear.
3. Try a different color, then check that the roller stops and that the toggle stays seated after driving away. The optical sensor confirms color only. A fast pass can end before the face finishes turning.
4. Test Down + B and A before using assist in a match. If the displayed side is wrong after a collision, switch assist off, recalibrate at a toggle and re-enable it.

The robot checks the roller position against the center 25.8 inches of each wall with a 30° alignment limit. The starting gap allowance is −2.5 to +3.5 inches for odometry and mounting error. Field reference — [VEX Override Game Manual, Appendix A and Toggle definition](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.2.pdf?v=860f770d).

## Desktop check

From the skills directory, run the focused driver test with a C++11 compiler. It uses virtual devices. The physical roller offsets and response time still need a field test.

```sh
c++ -std=c++11 -O1 -Wall -Wextra -Werror -Itests/host -Iinclude tests/driver_toggle_test.cpp -o /tmp/cascade-driver-test
/tmp/cascade-driver-test
```
