// MyRobot-V1.ino
// This file must be named the same as your sketch folder
// =========================
#include <Arduino.h>

// Motor pins

// Left motor - Motor A
int enA = 9;  // Enable pin for Motor A — must be a PWM-capable pin
int in1 = 8;  // Direction control pin 1 for Motor A
int in2 = 7;  // Direction control pin 2 for Motor A

// Right motor - Motor B
int enB = 3;
int in3 = 5;
int in4 = 4;

// PWM speed: 0 - 255
int motorSpeed = 200;

// Motor trim: scales each motor's speed (0.0 - 1.0)
// Lower rightTrim to make the left motor relatively faster
const float leftTrim  = 1.0;
const float rightTrim = 1.0;

// =========================
// Ultrasonic sensor (HC-SR04)
// Follow Me ('m'): sensor faces FORWARD
// Wall following ('f'): sensor faces the RIGHT side
// =========================
// RIGHT sensor - used for wall following
// changes:
const int rightTrigPin = 10;
const int rightEchoPin = 11;

// FRONT sensor - used for detecting inside corners
const int frontTrigPin = 12;
const int frontEchoPin = 13;

const float maxDistance = 100;  // cm

// Wall-following settings
// Stay about 15 cm away from RIGHT wall
const float wallSetPoint = 15.0;
const int baseSpeed = 190;

// Corner detection values are set below for the fixed-wiring version.

// =========================
// PID wall following
// =========================

// Tuned PID gains from the fixed wiring version
const float Kp = 3.0;
const float Ki = 0.0;
const float Kd = 0.8;
const float maxCorrection = 35.0;

float integral = 0.0;
float previousError = 0.0;
unsigned long lastPIDTime = 0;

bool followWall = false;        // toggled with 'f'

// =========================
// Follow Me (step 3): straight-line P-controller
// =========================
const float Kp_front = 8;       // speed per cm of error
const int followMe_set_point = 15;  // target distance in front (cm)
const int deadband = 2;         // within +/-2 cm counts as "there", stop
const int minSpeed = 80;        // below this the motors usually stall
bool followMe = false;          // toggled with 'm'

// =====================================================
// FIXED MOTOR WIRING ADDITIONS
// =====================================================

const int buttonPin = 2;

bool running = false;

int lastButtonReading = HIGH;
int buttonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 30;

// Inside corner detection
const float frontCornerDistance = 30.0;

// Right wall considered gone beyond this
const float rightWallLostDistance = 35.0;

// Reject sudden jumps in the right sensor
float lastGoodRight = wallSetPoint;
int jumpCount = 0;
const float maxJump = 15.0;
const int jumpConfirm = 3;

// Outside corner filter
int wallLostCount = 0;
const int wallLostRequired = 3;

// Motor limits
const int minMotorSpeed = 140;
const int maxMotorSpeed = 240;
const int turnSpeed = 170;

unsigned long cornerCooldownUntil = 0;

void setup() {
    // put your setup code here, to run once:
    pinMode(enA, OUTPUT);
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);

    pinMode(enB, OUTPUT);
    pinMode(in3, OUTPUT);
    pinMode(in4, OUTPUT);


    //changes
    pinMode(rightTrigPin, OUTPUT);
    pinMode(rightEchoPin, INPUT);

    pinMode(frontTrigPin, OUTPUT);
    pinMode(frontEchoPin, INPUT);

    pinMode(buttonPin, INPUT_PULLUP); // Start/stop button on pin 2

    Serial.begin(115200); // set baud rate to same

    stopRobot();
}

// =========================
// Basic motor control
// =========================

void setMotors(int leftSpeed, int rightSpeed) {

  // ----- Left motor -----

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
  //analogWrite(enA, abs(leftSpeed));

  analogWrite(enA, constrain(int(abs(leftSpeed) * leftTrim), 0, 255));


  // ----- Right motor -----
  // Wiring fix: positive speed must also drive forward on the right motor.
  // Keep the same polarity convention on both motors.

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
  //analogWrite(enB, abs(rightSpeed));
  analogWrite(enB, constrain(int(abs(rightSpeed) * rightTrim), 0, 255));
}

// =========================
// High-level driving functions
// =========================

// Drive forwards
// With the fixed wiring, positive speed means forward on both motors.
void forward() {
  setMotors(motorSpeed, motorSpeed);
}

void driveForward(int speed) {
  setMotors(speed, speed);
}

// Drive backwards
void backward() {
  setMotors(-motorSpeed, -motorSpeed);
}


// Turn left while driving
void turnLeft() {
  setMotors(turnSpeed / 2, turnSpeed);
}


// Turn right while driving
void turnRight() {
  setMotors(turnSpeed, turnSpeed / 2);
}


// Turn left in place
void spinLeft() {
  setMotors(-turnSpeed, turnSpeed);
}


// Turn right in place
void spinRight() {
  setMotors(turnSpeed, -turnSpeed);
}


// Stop
void stopRobot() {
  setMotors(0, 0);
}

// Button: returns true once per press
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

// =========================
// Ultrasonic sensor
// =========================

// Returns distance in cm, or maxDistance if there is no echo
// Fixed wiring version uses a shorter echo timeout and median-of-3 filtering
// to reduce bad readings from wall jumps and sensor noise.
float readDistance(int trigPin, int echoPin) {

    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    unsigned long duration = pulseIn(echoPin, HIGH, 7000);

    // No echo = nothing detected
    if (duration == 0) {
        return maxDistance;
    }

    float cm = duration * 0.0343 / 2.0;

    if (cm > maxDistance) {
        cm = maxDistance;
    }

    return cm;
}

// Median-of-3 filtering for the right wall sensor
float readRightFiltered() {
  float a = readDistance(rightTrigPin, rightEchoPin);
  delay(10);

  float b = readDistance(rightTrigPin, rightEchoPin);
  delay(10);

  float c = readDistance(rightTrigPin, rightEchoPin);

  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

float readFrontDistance() {
  return readDistance(frontTrigPin, frontEchoPin);
}

// =========================
// PID wall following (one step per loop)
// =========================

void resetPID() {
  integral = 0.0;
  previousError = 0.0;
  lastPIDTime = millis();
  lastGoodRight = wallSetPoint;
  jumpCount = 0;
}

// Tuned wall-follow control from the fixed wiring version.
void wallFollowStep(float rightDistance) {

    unsigned long now = millis();
    float dt = (now - lastPIDTime) / 1000.0;

    if (dt <= 0) {
      return;
    }

    lastPIDTime = now;

    // rightDistance > wallSetPoint means too far from wall -> steer right
    // rightDistance < wallSetPoint means too close -> steer left
    float error = rightDistance - wallSetPoint;

    float P = Kp * error;

    integral += error * dt;
    integral = constrain(integral, -100.0, 100.0);
    float I = Ki * integral;

    float derivative = (error - previousError) / dt;
    float D = Kd * derivative;
    previousError = error;

    float correction = P + I + D;
    correction = constrain(correction, -maxCorrection, maxCorrection);

    int leftSpeed = baseSpeed + int(correction);
    int rightSpeed = baseSpeed - int(correction);

    leftSpeed = constrain(leftSpeed, minMotorSpeed, maxMotorSpeed);
    rightSpeed = constrain(rightSpeed, minMotorSpeed, maxMotorSpeed);

    setMotors(leftSpeed, rightSpeed);

    Serial.print("Right: ");
    Serial.print(rightDistance);
    Serial.print("  Error: ");
    Serial.print(error);
    Serial.print("  Correction: ");
    Serial.print(correction);
    Serial.print("  L: ");
    Serial.print(leftSpeed);
    Serial.print("  R: ");
    Serial.println(rightSpeed);
}

//changes
void wallFollowWithCorners() {

    // ----- Read front sensor -----
    float frontDistance = readFrontDistance();
    delay(10);

    // ----- Read filtered right sensor -----
    float rightDistance = readRightFiltered();
    delay(10);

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

    Serial.print("front: ");
    Serial.print(frontDistance);
    Serial.print("  right: ");
    Serial.println(rightDistance);

    // =====================================
    // CASE 1: INSIDE CORNER
    // Wall suddenly appears in front
    // =====================================
    if (frontDistance < frontCornerDistance) {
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

            if (frontClear >= 35.0) {
                break;
            }

            spinLeft();
            delay(40);

            if (millis() - startTime > 1800) {
                break;
            }
        }

        stopRobot();
        delay(100);

        wallLostCount = 0;
        resetPID();
        cornerCooldownUntil = millis() + 600;
        return;
    }

    // Just finished an inside corner: don't treat far readings as a lost wall
    if (millis() < cornerCooldownUntil && rightDistance > rightWallLostDistance) {
        wallLostCount = 0;
        driveForward(baseSpeed);
        return;
    }

    // =====================================
    // CASE 2: OUTSIDE CORNER
    // Right wall suddenly disappears
    // =====================================
    if (rightDistance > rightWallLostDistance) {
        wallLostCount++;
    }
    else {
        wallLostCount = 0;
    }

    if (wallLostCount >= wallLostRequired) {
        wallLostCount = 0;
        Serial.println("OUTSIDE CORNER -> turning RIGHT");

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

            if (rightWall < 30.0 && millis() - startTime > 500) {
                break;
            }

            turnRight();
            delay(40);

            if (millis() - startTime > 2000) {
                break;
            }
        }

        stopRobot();
        delay(100);

        wallLostCount = 0;
        resetPID();
        return;
    }

    // =====================================
    // CASE 3: NORMAL / GRADUAL WALL
    // =====================================
    if (rightDistance > rightWallLostDistance) {
        setMotors(baseSpeed + 15, baseSpeed - 15);
        return;
    }

    wallFollowStep(rightDistance);
}

// =========================
// Follow Me step: drive straight forward/backward to hold distance
// =========================

void followMeStep() {
  float currentDistance = readDistance(frontTrigPin, frontEchoPin);

  // No echo: nothing in front, so stop instead of charging forward
  if (currentDistance >= maxDistance) {
    stopRobot();
    Serial.println("no target");
    delay(30);
    return;
  }

  // P-controller from lab: error = measurement - set_point
  float error = currentDistance - followMe_set_point;
  float output = Kp_front * error;   // + means forward, - means backward

  int speed = 0;
  if (abs(error) > deadband) {
    speed = constrain(int(output), -255, 255);
    // Make sure small corrections are still strong enough to move
    if (speed > 0 && speed < minSpeed) speed = minSpeed;
    if (speed < 0 && speed > -minSpeed) speed = -minSpeed;
  }

  // With the fixed wiring, positive speed moves forward.
  setMotors(speed, speed);

  Serial.print("dist: ");    Serial.print(currentDistance);
  Serial.print("  err: ");   Serial.print(error);
  Serial.print("  speed: "); Serial.println(speed);

  delay(30);   // let echoes die out before the next ping
}

// =========================
// Main loop
// =========================

void loop() {

  if (buttonPressed()) {
    running = !running;

    if (running) {
      followWall = true;
      followMe = false;
      Serial.println("START");
      wallLostCount = 0;
      resetPID();
    }
    else {
      Serial.println("STOP");
      stopRobot();
    }
  }

  if (Serial.available() > 0) {

    char command = Serial.read();

    // Follow me
    if (command == 'm') {
      followMe = !followMe;
      followWall = false;
      if (followMe) {
        running = true;
        Serial.println("Follow me ON");
      } else {
        running = false;
        stopRobot();
        Serial.println("Follow me OFF");
      }
    }

    // Follow wall
    else if (command == 'f') {
      followWall = !followWall;
      followMe = false;
      if (followWall) {
        resetPID();
        Serial.println("Wall following ON");
      } else {
        stopRobot();
        Serial.println("Wall following OFF");
      }
    }

    // Basic controls
    else if (command == 'w') {
      followWall = false;
      followMe = false;
      forward();
    }

    else if (command == 's') {
      followWall = false;
      followMe = false;
      backward();
    }

    else if (command == 'a') {
      followWall = false;
      followMe = false;
      turnLeft();
    }

    else if (command == 'd') {
      followWall = false;
      followMe = false;
      turnRight();
    }

    else if (command == 'q') {
      followWall = false;
      followMe = false;
      spinLeft();
    }

    else if (command == 'e') {
      followWall = false;
      followMe = false;
      spinRight();
    }

    else if (command == 'x') {
      followWall = false;
      followMe = false;
      stopRobot();
    }

    else if (command == 'u') {

      float front =
        readDistance(frontTrigPin, frontEchoPin);

      delay(30);

      float right =
        readDistance(rightTrigPin, rightEchoPin);

      Serial.print("front: ");
      Serial.print(front);

      Serial.print(" cm   right: ");
      Serial.print(right);

      Serial.println(" cm");
    }
  }

  // Start wall following from the button toggle, not from a USB 'f' command.
  if (running && followWall) {
    wallFollowWithCorners();
  }
  else if (running && followMe) {
    followMeStep();
  }
}

// void loop() {
//     // put your main code here, to run repeatedly:

//     // Drive for 1 second
//     logInfo(Serial, "Driving");
//     drive(in1, in2, enA);
//     delay(1000);

//     // Stop for 1 second
//     logInfo(Serial, "Stopping");
//     stop(in1, in2, enA);
//     delay(1000);

//     // TODO: add your own driving functions here
// }
