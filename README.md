# COGS 300 Robot — Team Nameless

Arduino code for our COGS 300 (UBC) robot, from basic motor control up to the full tournament course.

Board: **Arduino Uno**. Sketches that use the servo need the `Servo` library (Library Manager → Servo).

## Layout

Each sketch lives in its own folder, and the folder has the same name as its `.ino` file. The Arduino IDE needs this: it compiles every `.ino` in a folder together, so two full sketches in one folder won't build.

```
motor-control/   wall-following/   line-following/   tournament/
  <sketchName>/<sketchName>.ino
```

### Motor control (Lab 03)

| Sketch | Description |
|---|---|
| `motorControl` | Drive forward/back, turn left/right, turn in place from Serial (`w a s d q e`, `x` stop) |

### Wall following (Lab 05)

| Sketch | Description |
|---|---|
| `wallFollowing` | Lab 5 version: ultrasonic follow-me (`m`) and right wall following (`f`) |
| `wallFollowingPID` | Tuned PID wall following with corner handling |

### Line following

| Sketch | Description |
|---|---|
| `lineFollowing` | IR line following, improved for sharp corners (`l` to start) |

### Tournament

| Sketch | Description |
|---|---|
| `fullCourse` | **Current sketch.** Full course: line → wall section (left wall following, fork handling) → servo object detection. Logs the wall section to EEPROM. |
| `fullCourseRightWall` | Last known-working full course using right wall following (fallback) |
| `objectDetection` | Object detection section on its own |

`fullCourse` serial commands:

| Key | Action |
|---|---|
| `g` | Start the full course |
| `o` | Object detection only |
| `h` | Wall section only (guided moves) |
| `k` | Left wall following only |
| `p` | Print the EEPROM run log from the last run |
| `v` | Servo sweep test (robot stays still) |
| `t` | Turn 90° left (calibrate `msPerDegLeft`) |
| `m` / `f` / `l` | Toggle follow-me / wall follow / line follow |
| `w a s d q e`, `x` | Manual drive, stop |

## Older versions

Superseded full-course variants (`full-course`, `full_course_v2`, `full_course_guided_wall-obj`, `hardcoded_servo`) were removed. They are kept at the `pre-restructure` tag:

```
git show pre-restructure:src/hardcoded_servo.ino
```

## Working on this repo

- **Don't make a new file for each attempt.** Edit the sketch in place and commit. Git keeps every version, and `git log -p <file>` shows what changed.
- To try something risky, use a branch: `git switch -c try-something`. Merge it if it works, or delete it if it doesn't.
- Run `git pull --rebase` before you push.
- Add a new sketch as `<topic>/<sketchName>/<sketchName>.ino` and add a row to the tables above.
