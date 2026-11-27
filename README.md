# COGS 300 Robot — Team Nameless

Arduino code for our robot in COGS 300 (Designing and Understanding Cognitive Systems) at UBC. It starts with basic motor control, then builds up feedback-controlled wall following and IR line following. These come together in a full tournament run: line following, a wall maze, then finding and touching an object.

## Hardware

| Part | Details |
|---|---|
| Board | Arduino Uno |
| Motors | 2 DC motors on an H-bridge driver (PWM speed via `enA`/`enB`, direction via `in1`–`in4`) |
| Distance sensing | 2× HC-SR04 ultrasonic: one on the side, one at the front on a servo |
| Line sensing | 3 IR reflectance sensors (left, middle, right) |
| Actuation | 180° servo that pans the front ultrasonic |
| Input | Push button to start and stop the robot and to switch course sections |
| Tools | Arduino IDE, Serial Monitor |

### Pin map (current: `tournament/fullCourse`)

| Function | Pins |
|---|---|
| Left motor | `enA` 6, `in1` 8, `in2` 7 |
| Right motor | `enB` 3, `in3` 5, `in4` 4 |
| Side ultrasonic (now mounted on the **left**) | trig A4, echo A5 |
| Front ultrasonic (on servo) | trig 10, echo 11 |
| Servo | 9 |
| IR sensors | left A2, middle A1, right A0 |
| Button | 2 |

The wiring changed during the term, so older sketches use different pins. For example, the Lab 03 and Lab 05 sketches use `enA` 9 and an ultrasonic on 10/11. Check the top of each sketch before uploading.

## Repository layout

Each sketch lives in its own folder, and the folder has the same name as its `.ino` file. The Arduino IDE needs this: it compiles every `.ino` in a folder together, so two full sketches in one folder won't build.

```
motor-control/motorControl/
wall-following/wallFollowing/
wall-following/wallFollowingPID/
line-following/lineFollowing/
tournament/fullCourse/            ← current competition sketch
tournament/fullCourseRightWall/
tournament/objectDetection/
```

Sketches that use the servo need the `Servo` library (Library Manager → Servo).

---

## Lab 03 — Motor control

PWM control of both motors through the H-bridge. Each motor gets a direction (two direction pins) and a speed (0–255 on the enable pin). Higher-level moves are built on top of that, and the robot is driven from the Serial Monitor.

| Sketch | Description |
|---|---|
| `motorControl` | Forward, backward, turn left/right while driving, turn in place, stop. Default speed 200/255. |

| Key | Action |
|---|---|
| `w` / `s` | Forward / backward |
| `a` / `d` | Turn left / right while driving |
| `q` / `e` | Turn left / right in place |
| `x` | Stop |

## Lab 05 — Follow-me and wall following

A single HC-SR04 ultrasonic sensor drives two closed-loop behaviours:

- **Follow-me (`m`)**: the sensor faces forward. A P-controller (`Kp = 8`) drives forward or backward to stay **15 cm** from the object in front. A ±2 cm deadband stops it from twitching, and a minimum speed of 80 stops the motors from stalling.
- **Wall following (`f`)**: the sensor faces right. The distance error from a **25 cm** set point is turned into a steering correction: the left wheel speeds up and the right wheel slows down when the robot is too far from the wall. Readings are capped at 100 cm, so a missing echo doesn't produce a huge error.

The PID version adds a second ultrasonic sensor that faces forward, and handles corners:

- **Tuned PID:** `Kp = 3`, `Kd = 0.8`, correction capped at ±35, set point 15 cm.
- **Inside corners:** a wall closer than 30 cm ahead makes the robot pivot left until the way is clear.
- **Outside corners:** if the right wall is gone (more than 35 cm for 3 readings in a row), the robot arcs right until it finds the wall again.
- **Jump rejection:** a sudden jump of more than 15 cm in the right reading is ignored unless it repeats 3 times.
- **Button:** a debounced button on pin 2 starts and stops the robot.

| Sketch | Description |
|---|---|
| `wallFollowing` | Lab 5 version (Oct 16): follow-me + P wall following, one ultrasonic |
| `wallFollowingPID` | Later version (Oct 29): tuned PID, front + right sensors, inside/outside corner handling, start button |

## Line following

Three IR sensors (left, middle, right) read the tape as on or off. The robot uses a small state machine:

- **TRACKING:** steers by which sensors see the tape. If the middle sensor and one side sensor see it, the robot curves gently. If only an outer sensor sees it, the robot makes a sharp pivot with the inner wheel turning backwards.
- **PIVOTING:** at a 90° corner, the robot commits to the turn until the middle sensor finds the line again. It remembers a brief flash of a side sensor for 800 ms, so it can still turn the right way if it overshoots. For a while after the corner, it ignores the sensor on the side it came from, so it doesn't steer back onto the old line and go in circles.
- **SEARCHING:** if the line is lost completely, the robot backs up and sweeps left and right. Only the middle sensor ends the search.

Encoders on A3/A4 report wheel speed (ticks per second) over Serial for tuning.

| Sketch | Description |
|---|---|
| `lineFollowing` | IR line following with 90° corner handling (`l` to start). Also includes the follow-me and wall-following modes. |

---

## Robot tournament

The tournament course has three sections, run in order by one sketch:

1. **Line following:** follow the tape, which ends inside the walled area.
2. **Wall maze:** a 90° right turn into the maze, then wall following past a fork, a triangular obstacle and a U-turn, up to a white finish line across the path.
3. **Object detection:** past the white line, find the largest of three objects and drive into it.

### How `fullCourse` works

- **Switching sections:** the robot only goes forward through the sections (line → wall → object).
  - Line → wall: the button switches section (`manualLineToWall = true`). An automatic trigger is also built in: once the side sensor sees a wall within 30 cm, the end of the line triggers the turn.
  - Wall → object: the switch is automatic when all 3 IR sensors see the white finish line.
- **Wall section, left wall following:** after the hardcoded 90° right turn, the robot follows the **left** wall with its own PID. Following the left wall never enters the dead end at the fork, so no fork logic is needed. This replaced the earlier right-wall plan, which used a servo sweep to choose a path at the fork (still available with `useLeftWallSection = false`).
- **Course knowledge:**
  - **Triangle skip:** after two left turns, the triangle is ahead. Instead of following the wall around it, the robot turns right 35° and drives straight past the triangle and the U-turn.
  - **Object guess:** the largest object is about 30° left. The robot uses this as a fallback if the sweep finds nothing.
- **Object detection with the servo:**
  1. The robot drives into the area first (entry drive), so the objects are closer and the walls fall outside the sweep.
  2. It stays still while the servo sweeps the front sensor from 90° right to 90° left in 10° steps.
  3. Neighbouring readings within 10 cm of each other are grouped as one object. Readings closer than 15 cm are ignored (the robot's own parts, or walls right beside it).
  4. The robot picks the **widest** object, turns to face it, and drives in chunks, re-aiming with narrow ±20° sweeps on the way.
- **Run log without a laptop:** the wall section writes phase changes and sensor readings to EEPROM every 200 ms. The log survives unplugging. After the run, send `p` to print it. The onboard LED lights once the robot thinks it is past the fork.

| Key | Action |
|---|---|
| `g` | Start the full course |
| `h` | Wall section only (guided moves, 3 s delay to unplug USB) |
| `k` | Left wall following only |
| `o` | Object detection only |
| `p` | Print the EEPROM run log from the last run |
| `v` | Servo sweep test: the robot stays still and prints what it sees |
| `t` | Turn 90° left (calibrate `msPerDegLeft`) |
| `m` / `f` / `l` | Toggle follow-me / wall following / line following |
| `w a s d q e`, `x` | Manual drive, stop |

Button: press 1 starts line following, press 2 turns right into the wall section, press 3 starts object detection, and any press during object detection stops the robot.

| Sketch | Description |
|---|---|
| `fullCourse` | **Current sketch.** Line → left wall following (triangle skip) → servo object detection, with EEPROM run log. |
| `fullCourseRightWall` | Last known-working full course using right wall following. Object detection turns the whole car instead of using a servo. Fallback if the servo version fails. |
| `objectDetection` | Object detection work (Kayla): the full-course base with the object section developed further. |

### Results

| Section | Time |
|---|---|
| Line following | _TBD_ |
| Wall maze | _TBD_ |
| Object detection | _TBD_ |
| **Full course** | _TBD_ |

---

## Older versions

Superseded full-course variants (`full-course`, `full_course_v2`, `full_course_guided_wall-obj`, `hardcoded_servo`) were removed in the restructure. They are kept at the `pre-restructure` tag:

```
git show pre-restructure:src/hardcoded_servo.ino
```

## Working on this repo

- **Don't make a new file for each attempt.** Edit the sketch in place and commit. Git keeps every version, and `git log -p <file>` shows what changed.
- To try something risky, use a branch: `git switch -c try-something`. Merge it if it works, or delete it if it doesn't.
- Run `git pull --rebase` before you push.
- Add a new sketch as `<topic>/<sketchName>/<sketchName>.ino` and add it to the tables above.
