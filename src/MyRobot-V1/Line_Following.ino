#include <Arduino.h>

// =====================================================
// MOTOR PINS
// =====================================================

// LEFT MOTOR
const int enA = 9;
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
const int rightTrigPin = 10;
const int rightEchoPin = 11;

// FRONT ultrasonic
const int frontTrigPin = 12;
const int frontEchoPin = 13;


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
const int baseSpeed = 180;

// Manual control
const int motorSpeed = 180;

// PID motor limits
const int minMotorSpeed = 120;
const int maxMotorSpeed = 220;

// Normal manual turn
const int turnSpeed = 160;

// Faster corner turning
const int cornerSpinSpeed = 170;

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
const float wallSetPoint = 15.0;


// =====================================================
// INSIDE CORNER
// =====================================================

// Detect front wall early
const float frontCornerDistance = 38.0;

// Consider front clear after turn
const float frontClearDistance = 45.0;

// Faster minimum turn
const unsigned long insideMinTurnTime = 220;

// Safety timeout
const unsigned long insideMaxTurnTime = 1100;


// =====================================================
// OUTSIDE CORNER
// =====================================================

// Wall disappeared
const float rightWallLostDistance = 32.0;

// Require 2 readings
const int wallLostRequired = 2;

int wallLostCount = 0;

// New wall detected
const float rightWallFoundDistance = 30.0;

// Faster minimum turn
const unsigned long outsideMinTurnTime = 220;

// Safety timeout
const unsigned long outsideMaxTurnTime = 1200;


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

const float maxCorrection = 40.0;

float integral = 0.0;
float previousError = 0.0;

unsigned long lastPIDTime = 0;


// =====================================================
// MODES
// =====================================================

bool followWall = false;
bool followMe = false;
bool followLine = false;


// =====================================================
// LINE FOLLOWING
// =====================================================

// CHANGE TO HIGH if your test shows:
// white tape = 1
const int WHITE = LOW;

// Line-following motor speeds
const int lineBaseSpeed   = 83;   // straight (was 75)
const int lineGentleFast  = 94;   // middle + side on tape (was 85)
const int lineGentleSlow  = 64;   // (was 58)
const int lineSharpFast   = 99;   // only outer sensor on tape (was 90)
const int lineSharpSlow   = -33;  // inner wheel reverses: tight pivot (was -30)
const int lineSearchSpeed = 95;   // unused
const int lineCreepSpeed  = 72;   // unsure, creep forward (was 65)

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

const int cornerPivotSpeed = 100;

// Pivot toward the guessed side first; if the line is not found,
// swing back the other way (past the start) before giving up.
const unsigned long firstSweepTime  = 1100;  // ms toward guessed side
// Second sweep (other way) runs until 3x the first sweep time

// After a corner, if the robot spun past the new line, the line ends up
// on the OLD side (which is ignored). Swing back that way briefly first.
const unsigned long overshootSweepTime = 450;

unsigned long pivotFirstTime = firstSweepTime;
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

// Search when no side was seen
const int reverseSpeed = 100;
const unsigned long reverseTime    = 200;   // back up first
const unsigned long sweepLeftTime  = 800;   // then sweep left (cumulative)
const unsigned long sweepRightTime = 2000;  // then sweep right (cumulative)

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
  setMotors(80, 180);
}

// Faster corner spin RIGHT
void cornerSpinRight() {
  setMotors(180, 80);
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
// FAST INSIDE CORNER
// quick stop -> short reverse -> spin left -> forward
// =====================================================

void handleInsideCorner() {

  Serial.println("===== INSIDE CORNER =====");

  // 1. QUICK STOP
  stopRobot();
  delay(40);

  // 2. SHORT BACKUP
  driveBackward(150);
  delay(100);

  // 3. FAST LEFT SPIN
  unsigned long turnStart = millis();

  while (true) {

    if (buttonPressed()) {
      running = false;
      stopRobot();
      return;
    }

    float frontClear = readFrontSafe();
    unsigned long turnTime = millis() - turnStart;

    Serial.print("LEFT | front=");
    Serial.print(frontClear);
    Serial.print(" time=");
    Serial.println(turnTime);

    // Must turn enough AND front must be clear
    if (turnTime > insideMinTurnTime && frontClear > frontClearDistance) {
      break;
    }

    cornerSpinLeft();
    delay(10);

    // Safety timeout
    if (turnTime > insideMaxTurnTime) {
      Serial.println("Inside timeout");
      break;
    }
  }

  // 4. IMMEDIATELY FORWARD
  driveForward(155);
  delay(80);

  wallLostCount = 0;
  resetPID();

  cornerCooldownUntil = millis() + 250;
}


// =====================================================
// FAST OUTSIDE CORNER
// forward -> spin right -> forward
// =====================================================

void handleOutsideCorner() {

  Serial.println("===== OUTSIDE CORNER =====");

  wallLostCount = 0;

  // 1. MOVE SLIGHTLY PAST EDGE
  driveForward(150);
  delay(70);

  // 2. FAST RIGHT SPIN
  unsigned long turnStart = millis();

  while (true) {

    if (buttonPressed()) {
      running = false;
      stopRobot();
      return;
    }

    float rightWall = readRightFiltered();
    unsigned long turnTime = millis() - turnStart;

    Serial.print("RIGHT | wall=");
    Serial.print(rightWall);
    Serial.print(" time=");
    Serial.println(turnTime);

    // Wall found after minimum turn
    if (turnTime > outsideMinTurnTime && rightWall < rightWallFoundDistance) {
      break;
    }

    cornerSpinRight();
    delay(10);

    // Safety timeout
    if (turnTime > outsideMaxTurnTime) {
      Serial.println("Outside timeout");
      break;
    }
  }

  // 3. IMMEDIATELY FORWARD
  driveForward(155);
  delay(80);

  wallLostCount = 0;
  resetPID();

  cornerCooldownUntil = millis() + 250;
}


// =====================================================
// WALL FOLLOWING + CORNERS
// =====================================================

void wallFollowWithCorners() {

  float frontDistance = readFrontSafe();
  delay(6);

  float rightDistance = readRightFiltered();
  delay(6);

  Serial.print("front=");
  Serial.print(frontDistance);
  Serial.print(" right=");
  Serial.println(rightDistance);

  // CASE 1: INSIDE CORNER (highest priority)
  if (frontDistance < frontCornerDistance) {
    wallLostCount = 0;
    handleInsideCorner();
    return;
  }

  // SHORT COOLDOWN AFTER CORNER
  if (millis() < cornerCooldownUntil) {
    driveForward(155);
    return;
  }

  // CHECK FOR OUTSIDE CORNER
  if (rightDistance > rightWallLostDistance) {
    wallLostCount++;
  }
  else {
    wallLostCount = 0;
  }

  // OUTSIDE CORNER CONFIRMED
  if (wallLostCount >= wallLostRequired) {
    handleOutsideCorner();
    return;
  }

  // FIRST LOST-WALL READING: keep moving while waiting
  if (rightDistance > rightWallLostDistance) {
    driveForward(150);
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

    // Middle found the line: resume tracking.
    // Brake only after a real corner pivot, not a tiny wiggle correction.
    if (M) {
      int spinDir = (t < pivotFirstTime) ? pivotDir : -pivotDir;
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

    if (t < pivotFirstTime) {
      pivot(pivotDir);            // guessed side
    }
    else if (t < pivotFirstTime * 3) {
      pivot(-pivotDir);           // guess was wrong: try other side
    }
    else {
      lineState = SEARCHING;      // still nothing: back up and sweep
      stateStart = now;
    }
    return;
  }

  // ---------- SEARCHING: back up, sweep left, sweep right ----------
  if (lineState == SEARCHING) {
    // Only the middle sensor ends the search. A side sensor touching
    // a line mid-sweep is ignored so the robot finishes its sweep.
    if (M) {
      unsigned long ts = now - stateStart;
      if (ts >= reverseTime) {
        brakePivot(ts < sweepLeftTime ? -1 : 1);
      }
      lineState = TRACKING;
      sideSeen = 0;
      return;
    }
    else {
      unsigned long t = now - stateStart;
      if (t < reverseTime)         setMotors(-reverseSpeed, -reverseSpeed);
      else if (t < sweepLeftTime)  pivot(-1);
      else if (t < sweepRightTime) pivot(1);
      else                         stopRobot();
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
    pivotFirstTime = firstSweepTime;
    pivotIsCorrection = false;

    // Just finished a corner and lost the line: the robot spun past it,
    // so the line is on the old (ignored) side. Swing back briefly.
    if (now < cornerExitUntil) {
      lineState = PIVOTING;
      pivotDir = -cornerExitDir;
      pivotFirstTime = overshootSweepTime;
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

  // Encoders
  pinMode(leftEncoderPin, INPUT);
  pinMode(rightEncoderPin, INPUT);

  lastLeftEncoderState = digitalRead(leftEncoderPin);
  lastRightEncoderState = digitalRead(rightEncoderPin);

  // Serial
  Serial.begin(115200);

  Serial.println("t_ms,left_count,right_count,left_ticks_s,right_ticks_s");

  stopRobot();
  resetPID();

  Serial.println("ROBOT READY");
  Serial.println("Press button to start line following.");
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  updateEncoders();

  // Disabled while line following: Serial output slows the loop.
  // printEncoderTelemetry();
  // printIRSensors();


  // ===================================================
  // BUTTON START / STOP (LINE FOLLOWING)
  // ===================================================

  if (buttonPressed()) {

    running = !running;

    if (running) {

      followWall = false;
      followMe = false;
      followLine = true;

      resetLineState();

      Serial.println("START LINE FOLLOWING");
    }
    else {

      followWall = false;
      followMe = false;
      followLine = false;

      stopRobot();

      Serial.println("STOP");
    }
  }


  // ===================================================
  // SERIAL CONTROLS
  // ===================================================

  if (Serial.available() > 0) {

    char command = Serial.read();

    // FOLLOW ME
    if (command == 'm') {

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
}
