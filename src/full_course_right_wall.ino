#include <Arduino.h>

// =====================================================
// MOTOR PINS
// =====================================================

// LEFT MOTOR
const int enA = 6;
const int in1 = 8;
const int in2 = 7;

// RIGHT MOTOR
const int enB = 3;
const int in3 = 5;
const int in4 = 4;


// =====================================================
// ULTRASONIC PINS
// =====================================================

// RIGHT ultrasonic
const int rightTrigPin = A4;
const int rightEchoPin = A5;

// FRONT ultrasonic
const int frontTrigPin = 10;
const int frontEchoPin = 11;


// =====================================================
// IR SENSOR
// =====================================================

const int leftIRPin = A2;
const int middleIRPin = A1;
const int rightIRPin = A0;


// =====================================================
// BUTTON
// =====================================================

const int buttonPin = 2;

bool running = false;

int lastButtonReading = HIGH;
int buttonState = HIGH;

unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 30;


// =====================================================
// ENCODERS
// =====================================================

const int leftEncoderPin = A3;
const int rightEncoderPin = A4;

int lastLeftEncoderState = LOW;
int lastRightEncoderState = LOW;

unsigned long leftEncoderCount = 0;
unsigned long rightEncoderCount = 0;


// =====================================================
// ENCODER TELEMETRY
// =====================================================

unsigned long lastTelemetryTime = 0;
const unsigned long telemetryInterval = 100;

unsigned long lastLeftCount = 0;
unsigned long lastRightCount = 0;

float leftTicksPerSecond = 0.0;
float rightTicksPerSecond = 0.0;


// =====================================================
// MOTOR SETTINGS
// =====================================================

// Normal driving
const int baseSpeed = 85; // 180

// Manual control
const int motorSpeed = 180;

// PID motor limits
const int minMotorSpeed = 60; // 120
const int maxMotorSpeed = 110; // 220

// Normal manual turn
const int turnSpeed = 160;

// Faster corner turning
const int cornerSpinSpeed = 170;

// Wall-following corner turn speed (old working code used 170 with turnSpeed;
// scaled down to match today's slower wall speeds)
const int wallTurnSpeed = 80;

// Motor trim
const float leftTrim = 1.0;
const float rightTrim = 1.0;


// =====================================================
// ULTRASONIC SETTINGS
// =====================================================

const float maxDistance = 100.0;


// =====================================================
// WALL FOLLOWING
// =====================================================

// Desired distance from right wall
const float wallSetPoint = 10.0;   // was 15


// =====================================================
// INSIDE CORNER
// =====================================================

// Detect front wall early
const float frontCornerDistance = 30.0;   // old working value

// Consider front clear after turn
const float frontClearDistance = 35.0;    // old working value

// Faster minimum turn
const unsigned long insideMinTurnTime = 220;

// Safety timeout
const unsigned long insideMaxTurnTime = 1800;   // old working value


// =====================================================
// OUTSIDE CORNER
// =====================================================

// Wall disappeared
const float rightWallLostDistance = 35.0;  // old working value

// Require 3 readings (old working value)
const int wallLostRequired = 3;

int wallLostCount = 0;

// New wall detected
const float rightWallFoundDistance = 30.0;

// Faster minimum turn
const unsigned long outsideMinTurnTime = 500;   // old working value

// Safety timeout
const unsigned long outsideMaxTurnTime = 2000;  // old working value


// =====================================================
// CORNER COOLDOWN
// =====================================================

unsigned long cornerCooldownUntil = 0;


// =====================================================
// PID
// =====================================================

const float Kp = 3.0;
const float Ki = 0.0;
const float Kd = 0.8;

const float maxCorrection = 35.0;   // old working value

float integral = 0.0;
float previousError = 0.0;

unsigned long lastPIDTime = 0;

// Reject sudden jumps in the right sensor (from the old working code)
float lastGoodRight = 15.0;
int jumpCount = 0;
const float maxJump = 15.0;
const int jumpConfirm = 3;


// =====================================================
// MODES
// =====================================================

bool followWall = false;
bool followMe = false;
bool followLine = false;
bool followObject = false;


// =====================================================
// MODE SWITCHING  (line -> wall -> object)
// =====================================================

// true = robot moves through the sections by itself (button start)
bool autoMode = false;

// LINE -> WALL: line gone for this long AND a right wall is close
const unsigned long lineLostToWallTime = 2000;  // ms with no IR sensor on tape
const float wallDetectDistance = 45.0;          // cm, right OR front wall closer than this
const int wallSeenRequired = 2;                 // consecutive close-wall readings
const unsigned long wallCheckInterval = 100;    // ms between ultrasonic checks

// WALL -> OBJECT: the white finish line across the path.
// All 3 IR sensors see tape this many checks in a row.
const int finishLineRequired = 2;
int finishLineCount = 0;

// After a switch, wait this long before switching again
const unsigned long modeSwitchCooldown = 1000;

unsigned long lastLineSeenTime = 0;
unsigned long lastWallSeenTime = 0;
unsigned long lastModeSwitch = 0;
unsigned long lastWallCheck = 0;
int wallSeenCount = 0;


// =====================================================
// OBJECT DETECTION (no servo: the whole car turns)
// =====================================================

// Sweep = turn in small steps, stop, read front distance.
// One step = turn for sweepStepTime, then stop for sweepSettleTime.
const int sweepTurnSpeed = 110;              // pivot PWM while sweeping
const unsigned long sweepStepTimeLeft  = 70;  // ms turning per LEFT step
const unsigned long sweepStepTimeRight = 80;  // ms turning per RIGHT step
const unsigned long sweepSettleTime = 60;    // ms stopped before reading

// Steps to each side of center.
// Calibrate wideHalfSteps so it turns about 90 degrees (full sweep = 180).
const int wideHalfSteps = 20;     // first search
const int narrowHalfSteps = 3;    // re-aim while approaching

const float objectDetectRange = 90.0;     // cm, ignore anything farther
const float touchDistance = 6.0;          // cm, close enough: final push
const unsigned long touchPushTime = 250;  // ms forward after reaching touchDistance

const int objectDriveSpeed = 110;
const unsigned long driveChunkTime = 700; // ms to drive before re-aiming
const float objectLostJump = 25.0;        // cm jump while driving = drifted off

bool objectFound = false;   // have a target: use the narrow sweep
bool objectDone = false;    // touched it


// =====================================================
// LINE FOLLOWING
// =====================================================

// CHANGE TO HIGH if your test shows:
// white tape = 1
const int WHITE = LOW;

// Line-following motor speeds
const int lineBaseSpeed   = 75;   // straight
const int lineGentleFast  = 85;   // middle + side on tape
const int lineGentleSlow  = 58;
const int lineSharpFast   = 90;   // only outer sensor on tape
const int lineSharpSlow   = -30;  // inner wheel reverses: tight pivot
const int lineSearchSpeed = 95;   // unused
const int lineCreepSpeed  = 65;   // unsure, creep forward

// Remember which direction the line was last seen
// -1 = left
//  0 = center
//  1 = right
int lastLineDirection = 0;

// ---------- 90 degree corner handling ----------

// Latched side detection: remembers even a short flash
int sideSeen = 0;                 // -1 left, 1 right, 0 none
unsigned long sideSeenTime = 0;
const unsigned long cornerMemory = 800;   // ms a flash stays valid

// Line states
const int TRACKING  = 0;
const int PIVOTING  = 1;   // committed corner turn
const int SEARCHING = 2;   // no idea where line is
int lineState = TRACKING;
int pivotDir = 0;
unsigned long stateStart = 0;

const int cornerPivotSpeed = 90;

// ---------- Widening pan ----------
// When the line is lost, the robot pans left/right with each swing wider
// than the last, until the MIDDLE sensor finds the line:
//   swing 1: 1 unit toward guessed side
//   swing 2: back past center to 2 units on the other side
//   swing 3: back past center to 3 units on the first side
//   swing 4: back past center to 4 units on the other side
// One "unit" = panBaseTime ms of spinning.
const unsigned long panBaseTime = 800;        // normal corner / search
const unsigned long correctionPanBase = 400;  // after spinning past a corner
const int panMaxSwings = 4;                   // then give up and stop

unsigned long pivotPanBase = panBaseTime;
bool pivotIsCorrection = false;

// Short reverse pulse to kill spin momentum when the line is found
const unsigned long brakeTime = 40;

// Pivots shorter than this are small corrections: no brake
const unsigned long minBrakePivotTime = 250;

// After a corner pivot, ignore the old-side sensor for this long
const unsigned long cornerExitTime = 1200;

// Pivots longer than this count as a corner (start ignoring old line)
const unsigned long minCornerPivotTime = 120;
unsigned long cornerExitUntil = 0;
int cornerExitDir = 0;

// Search when no side was seen: back up, then widening pan (left first)
const int reverseSpeed = 100;
const unsigned long reverseTime = 200;

// Throttled debug
unsigned long lastLineDebug = 0;


// =====================================================
// FOLLOW ME
// =====================================================

const float Kp_front = 8.0;

const int followMe_set_point = 15;

const int deadband = 2;

const int minSpeed = 80;


// =====================================================
// MOTOR CONTROL
// =====================================================

void setMotors(int leftSpeed, int rightSpeed) {

  // LEFT MOTOR
  if (leftSpeed > 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  else if (leftSpeed < 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  int leftPWM = constrain(int(abs(leftSpeed) * leftTrim), 0, 255);
  analogWrite(enA, leftPWM);


  // RIGHT MOTOR
  if (rightSpeed > 0) {
    digitalWrite(in3, HIGH);
    digitalWrite(in4, LOW);
  }
  else if (rightSpeed < 0) {
    digitalWrite(in3, LOW);
    digitalWrite(in4, HIGH);
  }
  else {
    digitalWrite(in3, LOW);
    digitalWrite(in4, LOW);
  }

  int rightPWM = constrain(int(abs(rightSpeed) * rightTrim), 0, 255);
  analogWrite(enB, rightPWM);
}


// =====================================================
// BASIC MOVEMENT
// =====================================================

void forward() {
  setMotors(motorSpeed, motorSpeed);
}

void driveForward(int speed) {
  setMotors(speed, speed);
}

void backward() {
  setMotors(-motorSpeed, -motorSpeed);
}

void driveBackward(int speed) {
  setMotors(-speed, -speed);
}

void turnLeft() {
  setMotors(turnSpeed / 2, turnSpeed);
}

void turnRight() {
  setMotors(turnSpeed, turnSpeed / 2);
}

void spinLeft() {
  setMotors(-turnSpeed, turnSpeed);
}

void spinRight() {
  setMotors(turnSpeed, -turnSpeed);
}

// Faster corner spin LEFT
void cornerSpinLeft() {
  setMotors(-80, 80);
}

// Faster corner spin RIGHT
void cornerSpinRight() {
  setMotors(90, 35);
}

void stopRobot() {
  setMotors(0, 0);
}


// =====================================================
// BUTTON
// =====================================================

bool buttonPressed() {

  int reading = digitalRead(buttonPin);

  if (reading != lastButtonReading) {
    lastDebounceTime = millis();
  }

  lastButtonReading = reading;

  if (millis() - lastDebounceTime > debounceDelay) {
    if (reading != buttonState) {
      buttonState = reading;
      if (buttonState == LOW) {
        return true;
      }
    }
  }

  return false;
}


// =====================================================
// BASIC ULTRASONIC
// =====================================================

float readDistance(int trigPin, int echoPin) {

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 7000);

  // No echo
  if (duration == 0) {
    return maxDistance;
  }

  float distance = duration * 0.0343 / 2.0;

  if (distance > maxDistance) {
    distance = maxDistance;
  }

  return distance;
}


// =====================================================
// MEDIAN OF THREE
// =====================================================

float median3(float a, float b, float c) {

  if ((a >= b && a <= c) || (a <= b && a >= c)) {
    return a;
  }

  if ((b >= a && b <= c) || (b <= a && b >= c)) {
    return b;
  }

  return c;
}


// =====================================================
// FRONT SENSOR
// =====================================================

float readFrontDistance() {
  return readDistance(frontTrigPin, frontEchoPin);
}


// =====================================================
// SAFE FRONT SENSOR
// Take 3 readings, use CLOSEST for collision avoidance.
// =====================================================

float readFrontSafe() {

  float a = readFrontDistance();
  delay(6);

  float b = readFrontDistance();
  delay(6);

  float c = readFrontDistance();

  return min(a, min(b, c));
}


// =====================================================
// RIGHT SENSOR
// =====================================================

float readRightDistance() {
  return readDistance(rightTrigPin, rightEchoPin);
}


// =====================================================
// FILTERED RIGHT SENSOR
// =====================================================

float readRightFiltered() {

  float a = readRightDistance();
  delay(6);

  float b = readRightDistance();
  delay(6);

  float c = readRightDistance();

  return median3(a, b, c);
}


// =====================================================
// RESET PID
// =====================================================

void resetPID() {
  integral = 0.0;
  previousError = 0.0;
  lastPIDTime = millis();
  lastGoodRight = wallSetPoint;
  jumpCount = 0;
}


// =====================================================
// NORMAL WALL FOLLOWING
// =====================================================

void wallFollowStep(float rightDistance) {

  unsigned long now = millis();

  float dt = (now - lastPIDTime) / 1000.0;

  if (dt <= 0) {
    return;
  }

  lastPIDTime = now;

  // Positive error = too far from right wall
  // Negative error = too close
  float error = rightDistance - wallSetPoint;

  // P
  float P = Kp * error;

  // I
  integral += error * dt;
  integral = constrain(integral, -100.0, 100.0);
  float I = Ki * integral;

  // D
  float derivative = (error - previousError) / dt;
  float D = Kd * derivative;

  previousError = error;

  // Correction
  float correction = P + I + D;
  correction = constrain(correction, -maxCorrection, maxCorrection);

  // Motor speeds
  int leftSpeed = baseSpeed + int(correction);
  int rightSpeed = baseSpeed - int(correction);

  leftSpeed = constrain(leftSpeed, minMotorSpeed, maxMotorSpeed);
  rightSpeed = constrain(rightSpeed, minMotorSpeed, maxMotorSpeed);

  setMotors(leftSpeed, rightSpeed);

  // Debug
  Serial.print("NORMAL | right=");
  Serial.print(rightDistance);
  Serial.print(" correction=");
  Serial.print(correction);
  Serial.print(" L=");
  Serial.print(leftSpeed);
  Serial.print(" R=");
  Serial.println(rightSpeed);
}


// =====================================================
// WALL FOLLOWING + CORNERS
// Logic restored from the old working wall-follow code (MyRobot-V1).
// Speeds use today's slower values.
// =====================================================

// INSIDE CORNER: wall in front. Stop, pivot left in place until front is clear.
void handleInsideCorner() {

  Serial.println("INSIDE CORNER -> turning LEFT");

  stopRobot();
  delay(100);

  unsigned long startTime = millis();

  while (true) {

    if (buttonPressed()) {
      running = false;
      stopRobot();
      return;
    }

    float frontClear = readFrontDistance();
    Serial.print("Turning left, front: ");
    Serial.println(frontClear);

    if (frontClear >= frontClearDistance) {
      break;
    }

    setMotors(-wallTurnSpeed, wallTurnSpeed);   // pivot left in place
    delay(40);

    if (millis() - startTime > insideMaxTurnTime) {
      break;
    }
  }

  stopRobot();
  delay(100);

  wallLostCount = 0;
  resetPID();
  cornerCooldownUntil = millis() + 600;
}

// OUTSIDE CORNER: right wall gone. Drive past the edge, arc right until wall found.
void handleOutsideCorner() {

  Serial.println("OUTSIDE CORNER -> turning RIGHT");

  wallLostCount = 0;

  driveForward(baseSpeed);
  delay(250);

  unsigned long startTime = millis();

  while (true) {

    if (buttonPressed()) {
      running = false;
      stopRobot();
      return;
    }

    float rightWall = readRightFiltered();
    Serial.print("Looking for right wall: ");
    Serial.println(rightWall);

    if (rightWall < rightWallFoundDistance && millis() - startTime > outsideMinTurnTime) {
      lastWallSeenTime = millis();
      break;
    }

    setMotors(wallTurnSpeed, wallTurnSpeed / 2);   // arc right
    delay(40);

    if (millis() - startTime > outsideMaxTurnTime) {
      break;
    }
  }

  stopRobot();
  delay(100);

  wallLostCount = 0;
  resetPID();
}

void wallFollowWithCorners() {

  // Single front reading, filtered right reading (old working code)
  float frontDistance = readFrontDistance();
  delay(10);

  float rightDistance = readRightFiltered();
  delay(10);

  // Ignore sudden one-off jumps in the right sensor
  if (fabs(rightDistance - lastGoodRight) > maxJump) {
    jumpCount++;

    if (jumpCount < jumpConfirm) {
      Serial.print("GLITCH ignored: ");
      Serial.println(rightDistance);
      rightDistance = lastGoodRight;
    }
    else {
      jumpCount = 0;
      lastGoodRight = rightDistance;
    }
  }
  else {
    jumpCount = 0;
    lastGoodRight = rightDistance;
  }

  if (rightDistance < rightWallLostDistance || frontDistance < frontCornerDistance) {
    lastWallSeenTime = millis();
  }

  Serial.print("front: ");
  Serial.print(frontDistance);
  Serial.print("  right: ");
  Serial.println(rightDistance);

  // CASE 1: INSIDE CORNER
  if (frontDistance < frontCornerDistance) {
    handleInsideCorner();
    return;
  }

  // Just finished an inside corner: don't treat far readings as a lost wall
  if (millis() < cornerCooldownUntil && rightDistance > rightWallLostDistance) {
    wallLostCount = 0;
    driveForward(baseSpeed);
    return;
  }

  // CASE 2: OUTSIDE CORNER
  if (rightDistance > rightWallLostDistance) {
    wallLostCount++;
  }
  else {
    wallLostCount = 0;
  }

  if (wallLostCount >= wallLostRequired) {
    handleOutsideCorner();
    return;
  }

  // CASE 3: wall drifting away but not confirmed lost: steer gently right
  if (rightDistance > rightWallLostDistance) {
    setMotors(baseSpeed + 15, baseSpeed - 15);
    return;
  }

  // NORMAL WALL FOLLOWING
  wallFollowStep(rightDistance);
}


// =====================================================
// FOLLOW ME
// =====================================================

void followMeStep() {

  float currentDistance = readFrontSafe();

  if (currentDistance >= maxDistance) {
    stopRobot();
    Serial.println("NO TARGET");
    delay(20);
    return;
  }

  float error = currentDistance - followMe_set_point;
  float output = Kp_front * error;

  int speed = 0;

  if (abs(error) > deadband) {

    speed = constrain(int(output), -255, 255);

    if (speed > 0 && speed < minSpeed) {
      speed = minSpeed;
    }

    if (speed < 0 && speed > -minSpeed) {
      speed = -minSpeed;
    }
  }

  setMotors(speed, speed);
  delay(20);
}


// =====================================================
// UPDATE ENCODERS
// =====================================================

void updateEncoders() {

  int leftState = digitalRead(leftEncoderPin);
  int rightState = digitalRead(rightEncoderPin);

  // Count LOW -> HIGH transition
  if (leftState == HIGH && lastLeftEncoderState == LOW) {
    leftEncoderCount++;
  }

  if (rightState == HIGH && lastRightEncoderState == LOW) {
    rightEncoderCount++;
  }

  lastLeftEncoderState = leftState;
  lastRightEncoderState = rightState;
}


// =====================================================
// PRINT ENCODER TELEMETRY
// =====================================================

void printEncoderTelemetry() {

  unsigned long now = millis();

  if (now - lastTelemetryTime < telemetryInterval) {
    return;
  }

  unsigned long dt = now - lastTelemetryTime;

  unsigned long leftNewTicks = leftEncoderCount - lastLeftCount;
  unsigned long rightNewTicks = rightEncoderCount - lastRightCount;

  leftTicksPerSecond = leftNewTicks * 1000.0 / dt;
  rightTicksPerSecond = rightNewTicks * 1000.0 / dt;

  // CSV: time,left total,right total,left speed,right speed
  Serial.print(now);
  Serial.print(",");
  Serial.print(leftEncoderCount);
  Serial.print(",");
  Serial.print(rightEncoderCount);
  Serial.print(",");
  Serial.print(leftTicksPerSecond);
  Serial.print(",");
  Serial.println(rightTicksPerSecond);

  lastLeftCount = leftEncoderCount;
  lastRightCount = rightEncoderCount;
  lastTelemetryTime = now;
}


// =====================================================
// IR SENSOR TEST
// =====================================================

void printIRSensors() {

  int leftIR = digitalRead(leftIRPin);
  int middleIR = digitalRead(middleIRPin);
  int rightIR = digitalRead(rightIRPin);

  Serial.print("IR | L=");
  Serial.print(leftIR);
  Serial.print(" M=");
  Serial.print(middleIR);
  Serial.print(" R=");
  Serial.println(rightIR);
}


// =====================================================
// LINE FOLLOWING
// =====================================================

void resetLineState() {
  lastLineDirection = 0;
  sideSeen = 0;
  lineState = TRACKING;
  cornerExitUntil = 0;
}

void pivot(int dir) {
  if (dir < 0) setMotors(-cornerPivotSpeed, cornerPivotSpeed);
  else         setMotors(cornerPivotSpeed, -cornerPivotSpeed);
}

// Direction to spin at time t of a widening pan.
// Swing k ends at (k+1)^2 * base, so each swing is longer than the last
// and passes back through center. Returns 0 when all swings are done.
int panDir(unsigned long t, int startDir, unsigned long base) {
  int k = 0;
  while ((unsigned long)(k + 1) * (k + 1) * base <= t) {
    k++;
    if (k >= panMaxSwings) return 0;
  }
  return (k % 2 == 0) ? startDir : -startDir;
}

// Commit to a corner: ignore the old-side sensor for a while
void startCornerExit(int dir) {
  cornerExitDir = dir;
  cornerExitUntil = millis() + cornerExitTime;
  lastLineDirection = dir;
}

// Stop the spin quickly so the robot does not rotate past the line
void brakePivot(int dir) {
  pivot(-dir);
  delay(brakeTime);
  stopRobot();
  delay(30);
}

void lineFollowStep() {

  bool L = (digitalRead(leftIRPin)   == WHITE);
  bool M = (digitalRead(middleIRPin) == WHITE);
  bool R = (digitalRead(rightIRPin)  == WHITE);

  unsigned long now = millis();

  // Debug every 100 ms
  if (now - lastLineDebug > 100) {
    lastLineDebug = now;
    Serial.print("LINE ");
    Serial.print(L);
    Serial.print(M);
    Serial.print(R);
    Serial.print(" dir=");
    Serial.print(lastLineDirection);
    Serial.print(" side=");
    Serial.print(sideSeen);
    Serial.print(" state=");
    Serial.print(lineState);
    Serial.print(" exit=");
    Serial.println(now < cornerExitUntil ? cornerExitDir : 0);
  }

  // 101 = straddling a corner (old line on one side, new on the other).
  // Commit to the turn direction we already had, even without a pivot.
  if (L && !M && R && now >= cornerExitUntil) {
    int d = (lastLineDirection != 0) ? lastLineDirection : sideSeen;
    if (d != 0) startCornerExit(d);
  }

  // Just after a corner pivot, the sensor on the OLD side still sees
  // the line we came in on. Ignore it so the robot doesn't steer back
  // onto it and drive in circles.
  if (now < cornerExitUntil) {
    if (cornerExitDir > 0) L = false;   // turned right: ignore left
    else                   R = false;   // turned left: ignore right
  }

  // Latch any one-sided detection, even a single-loop flash
  if (L && !R) { sideSeen = -1; sideSeenTime = now; }
  if (R && !L) { sideSeen = 1;  sideSeenTime = now; }

  // ---------- PIVOTING: keep turning until middle finds the line ----------
  if (lineState == PIVOTING) {

    unsigned long t = now - stateStart;
    int dirNow = panDir(t, pivotDir, pivotPanBase);

    // Middle found the line: resume tracking.
    // Brake only after a real corner pivot, not a tiny wiggle correction.
    if (M) {
      int spinDir = (dirNow != 0) ? dirNow : pivotDir;
      if (t > minBrakePivotTime) {
        brakePivot(spinDir);
      }
      // Any pivot longer than a tiny wiggle counts as a corner.
      // An overshoot correction is not a new corner.
      if (!pivotIsCorrection && t > minCornerPivotTime) {
        startCornerExit(spinDir);
      }
      lineState = TRACKING;
      sideSeen = 0;
      return;
    }

    if (dirNow != 0) {
      pivot(dirNow);              // widening left/right pan
    }
    else {
      lineState = SEARCHING;      // still nothing: back up and pan again
      stateStart = now;
    }
    return;
  }

  // ---------- SEARCHING: back up, sweep left, sweep right ----------
  if (lineState == SEARCHING) {
    // Only the middle sensor ends the search. A side sensor touching
    // a line mid-sweep is ignored so the robot finishes its sweep.
    unsigned long t = now - stateStart;
    int dirNow = (t < reverseTime) ? 0 : panDir(t - reverseTime, -1, panBaseTime);

    if (M) {
      if (dirNow != 0) {
        brakePivot(dirNow);
      }
      lineState = TRACKING;
      sideSeen = 0;
      return;
    }
    else {
      if (t < reverseTime)  setMotors(-reverseSpeed, -reverseSpeed);
      else if (dirNow != 0) pivot(dirNow);
      else                  stopRobot();   // gave up
      return;
    }
  }

  // Centered or intersection: go straight.
  // Keep lastLineDirection so a 90 degree corner that flashes
  // past a side sensor is still remembered when the line is lost.
  if ((M && !L && !R) || (L && M && R)) {
    setMotors(lineBaseSpeed, lineBaseSpeed);
    return;
  }

  // Slightly left: gentle left
  if (L && M && !R) {
    setMotors(lineGentleSlow, lineGentleFast);
    lastLineDirection = -1;
    return;
  }

  // Slightly right: gentle right
  if (!L && M && R) {
    setMotors(lineGentleFast, lineGentleSlow);
    lastLineDirection = 1;
    return;
  }

  // Far left: sharp left
  if (L && !M && !R) {
    setMotors(lineSharpSlow, lineSharpFast);
    lastLineDirection = -1;
    return;
  }

  // Far right: sharp right
  if (!L && !M && R) {
    setMotors(lineSharpFast, lineSharpSlow);
    lastLineDirection = 1;
    return;
  }

  // ---------- LOST: decide corner pivot or blind search ----------
  if (!L && !M && !R) {

    stateStart = now;
    pivotPanBase = panBaseTime;
    pivotIsCorrection = false;

    // Just finished a corner and lost the line: the robot spun past it,
    // so the line is on the old (ignored) side. Swing back briefly.
    if (now < cornerExitUntil) {
      lineState = PIVOTING;
      pivotDir = -cornerExitDir;
      pivotPanBase = correctionPanBase;
      pivotIsCorrection = true;
      pivot(pivotDir);
    }
    // A side sensor flashed recently: that is the corner direction
    else if (sideSeen != 0 && now - sideSeenTime < cornerMemory) {
      lineState = PIVOTING;
      pivotDir = sideSeen;
      pivot(pivotDir);
    }
    // Otherwise use the last steering direction (curves)
    else if (lastLineDirection != 0) {
      lineState = PIVOTING;
      pivotDir = lastLineDirection;
      pivot(pivotDir);
    }
    // No clue: back up and sweep both ways
    else {
      lineState = SEARCHING;
      setMotors(-reverseSpeed, -reverseSpeed);
    }
    return;
  }

  // L + R without M (101): robot is straddling a corner.
  // Turn toward the side we were already turning to.
  int d = (lastLineDirection != 0) ? lastLineDirection : sideSeen;
  if (d > 0) {
    setMotors(lineSharpFast, lineSharpSlow);
  }
  else if (d < 0) {
    setMotors(lineSharpSlow, lineSharpFast);
  }
  else {
    setMotors(lineCreepSpeed, lineCreepSpeed);
  }
}


// =====================================================
// OBJECT DETECTION
// =====================================================

// Wait but keep checking the button. Returns false if stopped.
bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (buttonPressed()) {
      running = false;
      autoMode = false;
      followObject = false;
      stopRobot();
      Serial.println("STOP");
      return false;
    }
  }
  return true;
}

// Turn one sweep step. dir: -1 left, 1 right
bool sweepStep(int dir) {
  if (dir < 0) setMotors(-sweepTurnSpeed, sweepTurnSpeed);
  else         setMotors(sweepTurnSpeed, -sweepTurnSpeed);
  if (!waitMs(dir < 0 ? sweepStepTimeLeft : sweepStepTimeRight)) return false;
  stopRobot();
  return waitMs(sweepSettleTime);
}

bool turnSteps(int dir, int n) {
  for (int i = 0; i < n; i++) {
    if (!sweepStep(dir)) return false;
  }
  return true;
}

// Turn left `half` steps, then step right across 2*half steps,
// reading the front sensor at every stop.
// Returns index of the closest reading (0 = far left, 2*half = far right),
// -1 if nothing in range, -2 if stopped by the button.
// The robot ends the sweep at the far right (index 2*half).
int sweepForClosest(int half, float &bestDist) {

  if (!turnSteps(-1, half)) return -2;

  int best = -1;
  bestDist = maxDistance;

  for (int i = 0; i <= 2 * half; i++) {

    float d = readFrontSafe();

    Serial.print("SWEEP step=");
    Serial.print(i - half);   // negative = left of center
    Serial.print(" dist=");
    Serial.println(d);

    if (d < objectDetectRange && d < bestDist) {
      bestDist = d;
      best = i;
    }

    if (i < 2 * half) {
      if (!sweepStep(1)) return -2;
    }
  }

  return best;
}

// Drive toward the object for one chunk, then stop so we can re-aim
void driveTowardObject(float startDist) {

  float closest = startDist;
  unsigned long t0 = millis();

  driveForward(objectDriveSpeed);

  while (millis() - t0 < driveChunkTime) {

    if (buttonPressed()) {
      running = false;
      autoMode = false;
      followObject = false;
      stopRobot();
      Serial.println("STOP");
      return;
    }

    float d = readFrontDistance();

    // Close enough: push in to touch, then stop for good
    if (d <= touchDistance) {
      driveForward(objectDriveSpeed);
      delay(touchPushTime);
      stopRobot();
      objectDone = true;
      Serial.println("OBJ: TOUCHED");
      return;
    }

    // Distance jumped up: we drifted off the object, re-aim
    if (d > closest + objectLostJump) {
      Serial.println("OBJ: lost while driving, re-aim");
      break;
    }

    if (d < closest) closest = d;

    delay(15);
  }

  stopRobot();
}

// One full cycle: sweep, face the closest object, drive a bit
void objectDetectionStep() {

  if (objectDone) {
    stopRobot();
    return;
  }

  int half = objectFound ? narrowHalfSteps : wideHalfSteps;

  float dist;
  int best = sweepForClosest(half, dist);

  if (best == -2) return;   // stopped by button

  if (best < 0) {
    if (objectFound) {
      // Lost it in the narrow sweep: do a wide sweep from here
      Serial.println("OBJ: lost, wide sweep");
      objectFound = false;
    }
    else {
      // Nothing in the front half: keep turning right to look behind
      Serial.println("OBJ: nothing found, turning around");
      turnSteps(1, wideHalfSteps);
    }
    return;
  }

  Serial.print("OBJ: closest at step ");
  Serial.print(best - half);
  Serial.print(" dist=");
  Serial.println(dist);

  // Robot is at the far right (index 2*half): turn back left to the best index
  if (!turnSteps(-1, 2 * half - best)) return;

  objectFound = true;
  driveTowardObject(dist);
}


// =====================================================
// MODE SWITCHING  (line -> wall -> object)
// =====================================================

void clearModes() {
  followLine = false;
  followWall = false;
  followMe = false;
  followObject = false;
}

void startLineMode() {
  clearModes();
  followLine = true;
  resetLineState();
  lastLineSeenTime = millis();
  lastModeSwitch = millis();
  wallSeenCount = 0;
  Serial.println("MODE: LINE FOLLOWING");
}

void startWallMode() {
  clearModes();
  followWall = true;
  wallLostCount = 0;
  cornerCooldownUntil = 0;
  resetPID();
  lastWallSeenTime = millis();
  lastModeSwitch = millis();
  finishLineCount = 0;
  Serial.println("MODE: WALL FOLLOWING");
}

void startObjectMode() {
  clearModes();
  followObject = true;
  objectFound = false;
  objectDone = false;
  stopRobot();
  lastModeSwitch = millis();
  Serial.println("MODE: OBJECT DETECTION");
}

bool anyLineSensor() {
  return digitalRead(leftIRPin)   == WHITE ||
         digitalRead(middleIRPin) == WHITE ||
         digitalRead(rightIRPin)  == WHITE;
}

// Called every loop in full-course mode.
// The course only goes forward: line -> wall -> object.
void autoSwitchModes() {

  unsigned long now = millis();

  if (now - lastModeSwitch < modeSwitchCooldown) {
    return;
  }

  // ---------- LINE -> WALL: line gone for a while and a right wall is close ----------
  if (followLine) {

    if (anyLineSensor()) {
      lastLineSeenTime = now;
      wallSeenCount = 0;
      return;
    }

    // Short line losses (corners, wiggles) are normal: ignore them
    if (now - lastLineSeenTime < lineLostToWallTime) return;

    // Only check the ultrasonic every 100 ms (it is slow)
    if (now - lastWallCheck < wallCheckInterval) return;
    lastWallCheck = now;

    // Check BOTH sensors: after the line search the robot may be
    // facing any direction, so the wall may be in front, not on the right.
    float right = readRightFiltered();
    delay(10);
    float front = readFrontSafe();

    Serial.print("SWITCH CHECK | right=");
    Serial.print(right);
    Serial.print(" front=");
    Serial.println(front);

    if (right < wallDetectDistance || front < wallDetectDistance) wallSeenCount++;
    else                                                          wallSeenCount = 0;

    if (wallSeenCount >= wallSeenRequired) {
      startWallMode();
    }
  }

  // ---------- WALL -> OBJECT: white line across the path (111) ----------
  else if (followWall) {

    bool L = (digitalRead(leftIRPin)   == WHITE);
    bool M = (digitalRead(middleIRPin) == WHITE);
    bool R = (digitalRead(rightIRPin)  == WHITE);

    if (L && M && R) finishLineCount++;
    else             finishLineCount = 0;

    if (finishLineCount >= finishLineRequired) {
      stopRobot();
      Serial.println("FINISH LINE: all 3 sensors on tape");
      startObjectMode();
    }
  }

  // OBJECT is the last section: stay there
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  // Motor pins
  pinMode(enA, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);

  pinMode(enB, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  // Right ultrasonic
  pinMode(rightTrigPin, OUTPUT);
  pinMode(rightEchoPin, INPUT);

  // Front ultrasonic
  pinMode(frontTrigPin, OUTPUT);
  pinMode(frontEchoPin, INPUT);

  // IR sensors
  pinMode(leftIRPin, INPUT);
  pinMode(middleIRPin, INPUT);
  pinMode(rightIRPin, INPUT);

  // Button
  pinMode(buttonPin, INPUT_PULLUP);

  // Encoders: disabled. Setting A4 as INPUT here would break the
  // front ultrasonic trig pin (A4).
  // pinMode(leftEncoderPin, INPUT);
  // pinMode(rightEncoderPin, INPUT);
  // lastLeftEncoderState = digitalRead(leftEncoderPin);
  // lastRightEncoderState = digitalRead(rightEncoderPin);

  // Serial
  Serial.begin(115200);

  Serial.println("t_ms,left_count,right_count,left_ticks_s,right_ticks_s");

  stopRobot();
  resetPID();

  Serial.println("ROBOT READY");
  Serial.println("Button or g: full course (line -> wall -> object)");
  Serial.println("o: object detection only");
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  // updateEncoders();   // disabled: A4 is the front ultrasonic trig pin

  // Disabled while line following: Serial output slows the loop.
  // printEncoderTelemetry();
  // printIRSensors();


  // ===================================================
  // BUTTON START / STOP (LINE FOLLOWING)
  // ===================================================

  if (buttonPressed()) {

    running = !running;

    if (running) {

      autoMode = true;
      startLineMode();

      Serial.println("START FULL COURSE");
    }
    else {

      autoMode = false;
      clearModes();

      stopRobot();

      Serial.println("STOP");
    }
  }


  // ===================================================
  // SERIAL CONTROLS
  // ===================================================

  if (Serial.available() > 0) {

    char command = Serial.read();

    // Any manual command turns auto mode off (sensor tests don't)
    if (command != 'u' && command != 'i' && command != 'g' && command != 'o') {
      autoMode = false;
      followObject = false;
    }

    // FULL COURSE
    if (command == 'g') {
      running = true;
      autoMode = true;
      startLineMode();
      Serial.println("START FULL COURSE");
    }

    // OBJECT DETECTION ONLY (test this section by itself)
    else if (command == 'o') {
      running = true;
      autoMode = false;
      startObjectMode();
    }

    // FOLLOW ME
    else if (command == 'm') {

      followMe = !followMe;
      followWall = false;
      followLine = false;

      if (followMe) {
        running = true;
        Serial.println("FOLLOW ME ON");
      }
      else {
        running = false;
        stopRobot();
        Serial.println("FOLLOW ME OFF");
      }
    }

    // WALL FOLLOW
    else if (command == 'f') {

      followWall = !followWall;
      followMe = false;
      followLine = false;

      if (followWall) {
        running = true;
        wallLostCount = 0;
        cornerCooldownUntil = 0;
        resetPID();
        Serial.println("WALL FOLLOW ON");
      }
      else {
        running = false;
        stopRobot();
        Serial.println("WALL FOLLOW OFF");
      }
    }

    // LINE FOLLOW
    else if (command == 'l') {

      followLine = !followLine;
      followWall = false;
      followMe = false;

      if (followLine) {
        running = true;
        resetLineState();
        Serial.println("LINE FOLLOW ON");
      }
      else {
        running = false;
        stopRobot();
        Serial.println("LINE FOLLOW OFF");
      }
    }

    // FORWARD
    else if (command == 'w') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      forward();
    }

    // BACKWARD
    else if (command == 's') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      backward();
    }

    // LEFT
    else if (command == 'a') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      turnLeft();
    }

    // RIGHT
    else if (command == 'd') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      turnRight();
    }

    // SPIN LEFT
    else if (command == 'q') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      spinLeft();
    }

    // SPIN RIGHT
    else if (command == 'e') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      spinRight();
    }

    // STOP
    else if (command == 'x') {
      running = false;
      followWall = false;
      followMe = false;
      followLine = false;
      stopRobot();
    }

    // ULTRASONIC SENSOR TEST
    else if (command == 'u') {

      float front = readFrontSafe();
      delay(10);
      float right = readRightFiltered();

      Serial.print("FRONT: ");
      Serial.print(front);
      Serial.print(" cm   RIGHT: ");
      Serial.print(right);
      Serial.println(" cm");
    }

    // IR SENSOR TEST (one reading)
    else if (command == 'i') {
      printIRSensors();
    }
  }


  // ===================================================
  // FULL COURSE: decide which section we're in
  // ===================================================

  if (running && autoMode) {
    autoSwitchModes();
  }


  // ===================================================
  // RUN
  // ===================================================

  if (running && followWall) {
    wallFollowWithCorners();
  }
  else if (running && followMe) {
    followMeStep();
  }
  else if (running && followLine) {
    lineFollowStep();
  }
  else if (running && followObject) {
    objectDetectionStep();
  }
}
