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
int motorSpeed = 255;

// =========================
// Ultrasonic sensor (HC-SR04)
// Follow Me ('m'): sensor faces FORWARD
// Wall following ('f'): sensor faces the RIGHT side
// =========================
const int trigPin = 10;
const int echoPin = 11;
const float maxDistance = 100; // (cm) anything farther counts as "no wall"

// =========================
// PID wall following
// =========================

// PID gains (start with Kp only, then add Kd)
const float Kp_side = 5;   // raise if it reacts too slowly
const float Ki_side = 0;
const float Kd_side = 0;   // add later (try 0.5 to 2) to stop weaving

// Variables to remember prev errors
float integral_side = 0;
float prevError_side = 0;

const int set_point = 25;       // target distance from wall (cm)
const int baseSpeed = 150;      // forward speed while wall following

unsigned long lastTime = 0;
bool followWall = false;        // toggled with 'f'

// =========================
// Follow Me (step 3): straight-line P-controller
// =========================
const float Kp_front = 8;       // speed per cm of error
const int followMe_set_point = 15;  // target distance in front (cm)
const int deadband = 2;         // within +/-2 cm counts as "there", stop
const int minSpeed = 80;        // below this the motors usually stall
bool followMe = false;          // toggled with 'm'

void setup() {
    // put your setup code here, to run once:
    pinMode(enA, OUTPUT);
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);

    pinMode(enB, OUTPUT);
    pinMode(in3, OUTPUT);
    pinMode(in4, OUTPUT);

    pinMode(trigPin, OUTPUT);
    pinMode(echoPin, INPUT);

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

  analogWrite(enA, abs(leftSpeed));


  // ----- Right motor -----

  if (rightSpeed > 0) {
    digitalWrite(in3, LOW);
    digitalWrite(in4, HIGH);
  }
  else if (rightSpeed < 0) {
    digitalWrite(in3, HIGH);
    digitalWrite(in4, LOW);
  }
  else {
    digitalWrite(in3, LOW);
    digitalWrite(in4, LOW);
  }

  analogWrite(enB, abs(rightSpeed));
}

// =========================
// High-level driving functions
// =========================

// Drive forwards
void forward() {
  setMotors(-motorSpeed, -motorSpeed);
}


// Drive backwards
void backward() {
  setMotors(motorSpeed, motorSpeed);
}


// Turn left while driving
void turnLeft() {
  setMotors(motorSpeed / 3, motorSpeed);
}


// Turn right while driving
void turnRight() {
  setMotors(motorSpeed, motorSpeed / 3);
}


// Turn left in place
void spinLeft() {
  setMotors(-motorSpeed, motorSpeed);
}


// Turn right in place
void spinRight() {
  setMotors(motorSpeed, -motorSpeed);
}


// Stop
void stopRobot() {
  setMotors(0, 0);
}

// =========================
// Ultrasonic sensor
// =========================

// Returns distance in cm, or maxDistance if there is no echo
float readDistance() {
  // Clear trigger
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  // 10 µs pulse starts a ping
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Echo time in µs (0 if no echo within 30 ms)
  unsigned long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return maxDistance; // nothing detected

  // Speed of sound, halved for round trip
  float cm = duration * 0.0343 / 2.0;   
  // Cap far readings at maxDistance (100cm), so far readings don't produce huge errors
  return min(cm, maxDistance);
}

// =========================
// PID wall following (one step per loop)
// =========================

void resetPID() {
  integral_side = 0;
  prevError_side = 0;
  lastTime = millis();
}

void wallFollowStep() {
  // Calculate time since the previous loop (secs)
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) return;        // avoid dividing by zero in D
  lastTime = now;

  float currentDistance = readDistance();

  // P: how far we are from set point
  float error = currentDistance - set_point;
  float P = Kp_side * error;

  // I: accumulated error (optional)
  integral_side += error * dt;
  integral_side = constrain(integral_side, -100, 100);   // anti-windup
  float I = Ki_side * integral_side;

  // D: how quickly the error is changing
  float derivative_side = (error - prevError_side) / dt;
  float D = Kd_side * derivative_side;
  prevError_side = error;

  float pid = P + I + D;
  pid = constrain(pid, -100, 100);   // limit how hard it can steer

  // Wall is on the RIGHT: too far (error > 0) means steer right,
  // so the left wheel speeds up and the right wheel slows down.
  int leftSpeed  = constrain(baseSpeed + int(pid), -255, 255);
  int rightSpeed = constrain(baseSpeed - int(pid), -255, 255);

  // On this car, negative = forward (see forward()), so flip the sign
  setMotors(-leftSpeed, -rightSpeed);

  Serial.print("dist: ");  Serial.print(currentDistance);
  Serial.print("  err: "); Serial.print(error);
  Serial.print("  pid: "); Serial.println(pid);

  delay(30);   // let echoes die out before the next ping
}

// =========================
// Follow Me step: drive straight forward/backward to hold distance
// =========================

void followMeStep() {
  float currentDistance = readDistance();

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

  // On this car, negative = forward (see forward()), so flip the sign
  setMotors(-speed, -speed);

  Serial.print("dist: ");    Serial.print(currentDistance);
  Serial.print("  err: ");   Serial.print(error);
  Serial.print("  speed: "); Serial.println(speed);

  delay(30);   // let echoes die out before the next ping
}

// =========================
// Main loop
// =========================

void loop() {

  if (Serial.available() > 0) {

    char command = Serial.read();

    // Follow me
    if (command == 'm') {
      followMe = !followMe;
      followWall = false;
      if (followMe) {
        Serial.println("Follow me ON");
      } else {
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
      // Print one sensor reading (handy for testing wiring)
      Serial.print("dist: ");
      Serial.println(readDistance());
    }
  }

  if (followWall) {
    wallFollowStep();
  }
  else if (followMe) {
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
