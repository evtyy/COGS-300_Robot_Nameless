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

void setup() {
    // put your setup code here, to run once:
    pinMode(enA, OUTPUT);
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);

    pinMode(enB, OUTPUT);
    pinMode(in3, OUTPUT);
    pinMode(in4, OUTPUT);

    Serial.begin(9600);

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
// Main loop
// =========================

void loop() {

  if (Serial.available() > 0) {

    char command = Serial.read();

    if (command == 'w') {
      forward();
    }

    else if (command == 's') {
      backward();
    }

    else if (command == 'a') {
      turnLeft();
    }

    else if (command == 'd') {
      turnRight();
    }

    else if (command == 'q') {
      spinLeft();
    }

    else if (command == 'e') {
      spinRight();
    }

    else if (command == 'x') {
      stopRobot();
    }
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
