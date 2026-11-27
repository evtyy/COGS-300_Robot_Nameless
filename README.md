# COGS 300 Robot: Team Nameless

An autonomous Arduino robot built for COGS 300 (Designing and Understanding Cognitive Systems) at UBC. Over the term it went from open-loop motor control to a full tournament run: follow a line, navigate a wall maze, then find and touch the largest object.

**Stack:** C++ (Arduino) · Arduino Uno R3 · H-bridge + PWM · 2× HC-SR04 ultrasonic · 3 IR reflectance sensors · servo-mounted scanning sensor

## The Robot

<!-- Robot photo: save it as media/robot.jpg (or change the path below) -->
<img src="media/car.jpg" alt="Our robot" width="500"/>

### Line following

<!-- Line following clip: on github.com, edit this README and drag the .mp4
     into this spot. GitHub uploads it and inserts a link that plays inline.
     Replace the line below with that link.
     (Or convert the clip to a GIF, save it as media/line-following.gif and use:
     <img src="media/line-following.gif" alt="Line following" width="500"/>) -->
_Line following clip goes here_

## Highlights

- **PID wall following** with corner handling and noise rejection
- **State machine line follower** that handles sharp 90° corners, not just curves
- **Servo scanning object detection** that groups distance readings into objects and targets the widest
- **One sketch runs the whole tournament course** as a set of modes switched by sensor events

## Labs

### Lab 03: Motor Control
*Open-loop control, PWM*

All movement is built on one `setMotors(left, right)` function (direction pins + 0–255 PWM speed, negative = reverse), driven from the Serial Monitor. Without sensing, the same command behaves differently on different floors and battery levels, which motivates the closed-loop labs.

`motor-control/motorControl`

### Lab 05: Follow-Me and Wall Following
*Closed-loop feedback, P and PID control*

- **Follow-me:** a P-controller holds 15 cm from the object ahead, with a deadband to stop twitching.
- **Wall following:** distance error from the set point becomes a steering correction. The PID version (`Kp 3`, `Kd 0.8`, capped correction) adds a front sensor for inside corners, arcs around outside corners, and ignores one-off jumps in the readings.

`wall-following/wallFollowing` · `wall-following/wallFollowingPID`

### Lab 06: Line Following
*Reactive control, finite state machines*

Reacting only to the current reading fails at 90° corners: the side sensors flash for a moment, then all three read black. The fix adds memory and commitment:

- **TRACKING** steers gently or sharply depending on which sensors see the tape.
- **PIVOTING** commits to a corner until the middle sensor finds the line, using a side flash remembered for 800 ms. It briefly ignores the old side so the robot doesn't circle back onto the line it came from.
- **SEARCHING** backs up and sweeps in widening swings.

`line-following/lineFollowing`

### Object Detection
*Active sensing, scanning*

A servo sweeps the front ultrasonic across the scene. Neighbouring readings at similar distances are grouped into objects, each object's width is estimated from distance × angle span, and the robot turns to the widest and approaches in short chunks with small re-aim sweeps. The wide ultrasonic beam blurs nearby objects together, so the robot drives in before scanning and scores only the readings near each object's closest point.

`tournament/objectDetection` (Kayla)

## Robot Tournament

**Course:** line following → a wall maze with a dead-end fork, a protruding triangle and a U-turn → find and touch the largest of three objects.

`tournament/fullCourse` runs it as modes that only move forward (line → wall → object). The wall-to-object switch is automatic when all three IR sensors hit the white line.

**Wall maze: what we tried**

| Approach | Outcome |
|---|---|
| Right wall following | Always took the dead-end path at the fork |
| Fully timed path | Broke with small timing or battery changes |
| Servo sweep at the fork to pick the middle path | Chose the wrong opening when the robot was tilted |
| **Left wall following (final)** | Following the left wall never enters the dead end |

What made left wall following reliable:

- **Fixed side sensor, servo facing forward.** Turning the servo to glance ahead stopped the left motor and swerved the robot into the wall.
- **"No echo" means unknown, not "wall gone".** Angled toward a wall, the ultrasonic gets no echo. Treating that as an opening turned the robot further into the wall.
- **Capped arcs** around wall ends, so a pointed corner can't spin the robot all the way round.
- **Course knowledge where sensors fall short:** a hardcoded 90° turn into the maze, and after two left turns the robot skips straight past the triangle and the U-turn.

**Object detection:** drive in, sweep ±70° in 10° steps (median of 3 readings each), pick the widest object, approach, and confirm contact with three readings under 10 cm.

| Sketch | Description |
|---|---|
| `fullCourse` | Current competition sketch |
| `fullCourseRightWall` | Fallback: right wall following, no servo |
| `objectDetection` | Object detection development |

**Results:** _TBD_

## Project Structure

```
motor-control/motorControl/        Lab 03
wall-following/wallFollowing/      Lab 05
wall-following/wallFollowingPID/   Lab 05, PID + corners
line-following/lineFollowing/      Lab 06
tournament/fullCourse/             competition sketch
tournament/fullCourseRightWall/    fallback
tournament/objectDetection/
```

## Running a Sketch

Open the sketch's `.ino` in the Arduino IDE, install the `Servo` library if the sketch uses it, select **Arduino Uno**, and upload. Serial Monitor runs at 115200 baud (9600 for `motorControl`). The wiring changed during the term, so check the pin constants at the top of each sketch.

Built for COGS 300 at the University of British Columbia.
