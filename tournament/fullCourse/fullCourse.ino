#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>

// =====================================================
// RUN LOG (no USB needed during the run)
// The wall section saves phase changes + sensor readings to EEPROM,
// which survives unplugging and resets. After the run: plug in USB,
// open Serial Monitor, send 'p' to print the log.
// The onboard LED (pin 13) is ON while the robot thinks it is past the
// fork (phases 3 and 4), so you can see that part without a laptop.
// =====================================================
const int logLed = 13;
const int logMax = 250;                   // records (4 bytes each, from address 2)
const unsigned long logInterval = 200;    // ms between sensor records
int logCount = 0;
unsigned long lastLogTime = 0;
unsigned long logStart = 0;

void logClear() {
  logCount = 0;
  EEPROM.update(0, 0);
  EEPROM.update(1, 0);
  logStart = millis();
  lastLogTime = 0;
}

// phase, time (0.1 s units), right cm, front cm
void logWrite(byte phase, float right, float front) {
  if (logCount >= logMax) return;
  int a = 2 + logCount * 4;
  unsigned long t = (millis() - logStart) / 200;   // 0.2 s units, up to 51 s
  EEPROM.update(a,     phase);
  EEPROM.update(a + 1, (byte)min(t, 255UL));
  EEPROM.update(a + 2, (byte)constrain((int)right, 0, 255));
  EEPROM.update(a + 3, (byte)constrain((int)front, 0, 255));
  logCount++;
  EEPROM.update(0, logCount & 0xFF);
  EEPROM.update(1, logCount >> 8);
}

void logPrint() {
  int count = EEPROM.read(0) | (EEPROM.read(1) << 8);
  if (count > logMax) count = 0;
  Serial.print(F("RUN LOG: ")); Serial.print(count); Serial.println(F(" records"));
  Serial.println(F("time_s\tphase\tright_cm\tfront_cm   (phase 1x = phase change into x)"));
  for (int i = 0; i < count; i++) {
    int a = 2 + i * 4;
    Serial.print(EEPROM.read(a + 1) / 5.0, 1); Serial.print('\t');
    Serial.print(EEPROM.read(a));               Serial.print('\t');
    Serial.print(EEPROM.read(a + 2));           Serial.print('\t');
    Serial.println(EEPROM.read(a + 3));
  }
}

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

// FRONT ultrasonic (mounted on the servo)
const int frontTrigPin = 10;
const int frontEchoPin = 11;


// =====================================================
// SERVO (turns the front ultrasonic)
// =====================================================

const int servoPin = 9;
Servo frontServo;
bool servoHeld = false;

// Calibrate these with the 'v' command:
const int servoCenter    = 90;    // sensor points straight ahead
const int servoLeftAngle = 180;   // sensor points LEFT (use 0 if 0 is left on your mount)
const int servoMinAngle  = 0;
const int servoMaxAngle  = 180;
const unsigned long servoMoveTime = 500;   // ms for a big move to finish
const unsigned long servoMinHold  = 60;    // ms attached even for a small step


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
// MOTOR SETTINGS
// =====================================================

// Normal driving
const int baseSpeed = 70; // was 85: wall following too fast

// Manual control
const int motorSpeed = 180;

// PID motor limits
const int minMotorSpeed = 50; // was 60
const int maxMotorSpeed = 90; // was 110

// Normal manual turn
const int turnSpeed = 160;

// Faster corner turning
const int cornerSpinSpeed = 170;

// Wall-following corner turn speed (old working code used 170 with turnSpeed;
// scaled down to match today's slower wall speeds)
const int wallTurnSpeed = 140;   // was 80: pivots at 80 barely turned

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
const float wallSetPoint = 10.0;   // was 10: robot got stuck against the right wall


// =====================================================
// INSIDE CORNER
// =====================================================

// Detect front wall early
const float frontCornerDistance = 30.0;   // old working value

// Consider front clear after turn
const float frontClearDistance = 28.0;    // was 35: on the curved wall front rarely got past 35, so it kept spinning

// Faster minimum turn
const unsigned long insideMinTurnTime = 220;

// Safety timeout
const unsigned long insideMaxTurnTime = 400;    // was 1800 = several full spins at speed 140; 400 = about 95 deg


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
bool followLeftWall = false;
bool followHardWall = false;   // hardcoded wall section


// =====================================================
// MODE SWITCHING  (line -> hardcoded wall -> object)
// =====================================================

// true = robot moves through the sections by itself (button start)
bool autoMode = false;

// Backup LINE -> WALL trigger: line gone for this long AND a wall is close
const unsigned long lineLostToWallTime = 2000;  // ms with no IR sensor on tape
const float wallDetectDistance = 45.0;          // cm, right OR front wall closer than this
const int wallSeenRequired = 2;                 // consecutive close-wall readings
const unsigned long wallCheckInterval = 100;    // ms between ultrasonic checks

// WALL -> OBJECT: the white finish line across the path.
// All 3 IR sensors see tape this many checks in a row.
const int finishLineRequired = 2;
int finishLineCount = 0;

// LINE -> HARDCODED WALL: line just ended (000) and the wall is right
// in front. Checked the moment the line is lost, so the robot is still
// facing the way the line pointed.
// Trigger: wall very close in FRONT and NO wall on the RIGHT (the opening
// the robot must turn into). Checked all the time while line following.
const float lineEndWallDistance = 20.0;   // cm, front wall closer than this
const float lineEndRightOpen    = 35.0;   // cm, right reading farther than this = opening
const int   lineEndConfirm      = 2;      // checks in a row
const unsigned long lineEndCheckInterval = 60;  // ms between checks
int lineEndCount = 0;
unsigned long lastLineEndCheck = 0;

// The line-following part has no walls; the end of the line is inside
// walls. So: once the RIGHT sensor sees a wall within wallZoneDist, the
// robot is "armed". When armed, the line ending (all 3 IR off the tape)
// or a wall close in front means: stop, turn right 90 deg, wall section.
const float wallZoneDist = 30.0;          // cm: right wall this close = walled area
const int   wallZoneConfirm = 3;          // readings in a row
const unsigned long armedLineLostTime = 80;  // ms all 3 IR off tape = line ended
bool wallZoneArmed = false;

// MANUAL SWITCHING WITH THE BUTTON
//   press 1: start line following
//   press 2 (while line following): turn right 90 + wall section
//   press 3 (while in the wall section): object detection
//   press   (during object detection): stop
// true = the automatic line -> wall trigger is OFF (button only).
// The wall -> object switch on the white line still works by itself.
const bool manualLineToWall = true;
int wallZoneCount = 0;
unsigned long lineLostSince = 0;

// =====================================================
// WALL SECTION (right turn hardcoded, then right wall following)
//   1. TURN RIGHT 90 deg at the end of the line (timed)
//   2. FOLLOW THE RIGHT WALL until it disappears (= the fork)
//   3. DRIVE STRAIGHT ~2 s past the fork (don't turn into the dead end)
//   4. DRIVE STRAIGHT until the right wall shows up again
//   5. FOLLOW THE RIGHT WALL to the end (corners handled like 'f');
//      the white line switches to object detection
// Tune with 'h' (runs this section only, 3 s delay to unplug USB).
// =====================================================
const unsigned long hwPauseTime      = 150;   // ms stop between moves
const unsigned long hwTestStartDelay = 3000;  // ms wait after 'h'

// 1. Hardcoded right turn
const int           hwTurnSpeed      = 140;   // pivot PWM
const unsigned long hwTurnRightTime  = 350;   // ms: 500 = ~120 deg, 375 = a bit over 90

// 2. Follow right wall until it disappears (uses wallSetPoint PID)
const float         hwForkOpenDist   = 35.0;  // right reading above this = wall gone
const int           hwForkConfirm    = 3;     // readings in a row
const unsigned long hwFollowMinTime  = 600;   // ms: ignore "wall gone" before this
const unsigned long hwFollowMaxTime  = 6000;  // ms: safety limit

// 3. Straight past the fork
const int           hwStraightSpeed  = 75;   // was 90
const unsigned long hwForkStraightTime = 2500; // ms (was 2000; longer because slower)

// 4. Straight until the right wall is found again
const float         hwWallFoundDist  = 30.0;  // right reading below this = wall found
const int           hwFoundConfirm   = 2;     // readings in a row
const unsigned long hwFindMaxTime    = 8000;  // ms: safety limit (keeps going STRAIGHT until then)

// 5. After finding the right wall again: for this long, never turn RIGHT
// when the right wall disappears (that turn is what leads into the dead end).
const unsigned long hwNoRightTurnTime = 30000; // ms: whole phase. The path after the fork only
                                               // turns LEFT, so a right turn here = the dead end

// 5. Follow the right wall to the end
const unsigned long hwFinalMaxTime   = 30000; // ms: safety limit

// Wall this close ahead during a straight part = stop going straight
const float hwFrontStop = 12.0;

// FORK FIX: while following the wall to the fork, the PID used to steer
// hard RIGHT as soon as the right reading started growing at the opening,
// so the robot was already pointing into the dead end before the fork was
// confirmed. Now any reading more than hwMaxRightErr past the setpoint
// means "maybe the opening": hold the heading (straight), never steer right.
const float hwMaxRightErr = 8.0;          // cm past wallSetPoint

// FORK LOOK (servo): at the fork the robot stops and sweeps the front
// sensor. Open directions (far readings) are the paths. Openings well to
// the RIGHT are the dead end and are skipped; of the rest, the one
// closest to straight ahead is taken (the middle path).
const bool  useForkLook     = true;      // (only used when useLeftWallSection = false)

// LEFT WALL SECTION: after the 90 deg right turn, follow the LEFT wall
// (front sensor turned left on the servo) all the way to the white line.
// Following the left wall never enters the dead end, so no fork logic.
// false = old right-wall + fork plan.
const bool  useLeftWallSection = true;

// true = the side ultrasonic (pins A4/A5) is now mounted on the LEFT.
// Left wall following then uses it directly, and the servo stays pointed
// FORWARD to watch for walls ahead (no glances). readRightDistance()
// and readRightFiltered() return the LEFT distance in this case.
const bool  sideSensorOnLeft = true;
const int   forkLookFrom    = -80;        // deg (left +)
const int   forkLookTo      = 80;
const int   forkLookStep    = 10;
const float forkOpenDist    = 55.0;       // cm: reading this far = open path
const int   forkMinOpenPts  = 2;          // readings in a row for a real path
const int   forkRightLimit  = -30;        // deg: (angle rule only) further right = dead end
// false = pick the 2nd opening from the right (works even if the robot is
// tilted). true = old rule: opening closest to straight ahead.
const bool  forkPickByAngle = false;
const int   forkDeadEndAngle = -30;       // deg: rightmost opening centred further right = dead end
const int   forkMaxTurn     = 30;         // deg: never turn more than this at the fork (else straight)

// Straight parts (past the fork): extra speed on the RIGHT wheel to cancel
// a drift to the right. Robot drifts right when driving straight -> raise
// (try 5, 10). Drifts left -> negative.
const int hwStraightLeftBias = 0;

// TEST: first button press starts the WALL SECTION (with the right turn)
// instead of line following. false = normal (line following first).
const bool buttonStartsWall = false;   // button starts LINE FOLLOWING
const unsigned long buttonWallStartDelay = 1000;  // ms to take your hand away
unsigned long hwFirstPause = 150;

int hwForkCount = 0;
int hwWallSeenCount = 0;   // phase 2: fork only counts after the right wall was seen

int hwPhase = 0;
unsigned long hwPhaseStart = 0;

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
const float touchDistance = 10.0;          // cm, close enough: final push
const int touchPushSpeed = 140;
const unsigned long touchPushTime = 500;  // ms forward after reaching touchDistance

const int objectDriveSpeed = 150;
const unsigned long driveChunkTime = 800; // ms to drive before re-aiming
const float objectLostJump = 25.0;        // cm jump while driving = drifted off

bool objectFound = false;   // have a target: use the narrow sweep
bool leftHalfFailed = false;
bool entryDriveDone = false;
bool objectDone = false;    // touched it

// ---------- Servo sweep object detection ----------
const int sweepStepDeg = 10;                 // degrees between readings
const unsigned long servoStepSettle = 80;   // ms after each step before reading
const int wideSweepSpan = 70;               // second try: 90 deg each side
const int narrowSweepSpan = 20;             // re-aim while approaching

// Course knowledge: past the white line, the 3 objects are about the same
// distance away and the LARGEST is about 30 deg LEFT. The robot drives
// forward first (entry drive), so the objects spread wider: sweep 90 deg
// each side and pick the WIDEST object (leftmost could be a wall edge).
const bool pickLeftmostFirst = false;       // true = pick leftmost instead of widest
const int  firstSweepFrom = -70;            // deg (left +): 90 deg right
const int  firstSweepTo   = 70;             // deg: 90 deg left

// If nothing is found: hardcoded guess, turn this far left and drive at it
const int objectGuessLeftDeg = 30;

// On entering the area: drive straight a bit first so the objects are
// closer and the walls fall outside the sweep.
const int entryDriveSpeed = 230;
const unsigned long entryDriveTime = 1000;  // ms
const float entryFrontStop = 20.0;          // cm: stop early if something is this close
const float sameObjectJump = 10.0;          // cm: neighbours within this = same object
const int minObjectPoints = 2;              // readings needed to count as an object (1 = noise)
const int maxGapPoints = 1;
// The ultrasonic beam is wide (~15 deg each side), so a close object shows
// up over many angles. Width is measured only from the "core" readings
// (within coreBand cm of the object's closest point).
const float coreBand = 4.0;                 // cm
const int beamSpreadDeg = 20;               // (now only used for the printed width estimate)
// On the first search, skip anything touching the ends of the sweep:
// it continues past the edge, so it is almost always a wall.
const bool skipEdgeObjects = false;
// While driving: drive at least this long before "lost" can stop it,
// and ignore no-echo readings (100) completely.
const unsigned long minDriveBeforeLost = 300;  // ms                 // missed readings (no echo) allowed inside one object

// First (wide) search: pick the WIDEST object (big vs small).
// While approaching (narrow re-aim sweeps): follow the CLOSEST reading,
// so it keeps tracking the target it already chose.
const bool pickLargest = true;

// All objects start more than 30 cm away, so on the first search
// anything closer is ignored (robot's own parts, walls right beside it).
const float minObjectDistance = 15.0;

// Turning the robot to face the target (calibrate with 't')
const int aimTurnSpeed = 150;   // was 110: small turns didn't move at all
const float msPerDegLeft  = 6.0;   // ms of turning per degree, left
const float msPerDegRight = 6.0;   // ms of turning per degree, right
const int minAimTurnDeg = 5;       // ignore tiny turns


// =====================================================
// LEFT WALL FOLLOWING (front sensor turned left by the servo)
// =====================================================

const float leftWallSetPoint = 10.0;       // cm from the LEFT wall (was 10, same as right side now)
const float leftWallLostDistance = 35.0;   // farther than this = wall gone / curving away
const int leftLostInner = 40;              // arc left when wall is lost: left wheel (55 swung too wide at the U-turn)
const int leftLostOuter = 95;              //                             right wheel
const int leftLostRequired = 4;            // far readings in a row = wall really gone
const int leftNoEchoLost = 6;              // no-echo readings in a row = wall really gone
const float leftMaxLeftErr = 8.0;          // cm past setpoint: further = hold straight, don't steer left
int leftNoEchoCount = 0;

// Left wall PID: gentler than the right-wall one (it over-corrected away
// from the wall)
const float leftKp = 2.0;
const float leftMaxCorrection = 25.0;
// While arcing around a wall end, only a wall this close ahead counts
// (so a box across the track doesn't turn it back)
const float arcFrontStop = 15.0;
bool leftArcing = false;

// Cap on one arc around a wall end. Around a POINTED corner the sensor
// gets no echo off the tip, so the arc never "found the wall" and kept
// turning left until the robot faced back the way it came.
const unsigned long leftArcMaxTime = 2000;   // ms of arcing (about 100 deg at 40/95), then straighten out
const unsigned long leftArcStraightTime = 500; // ms straight after a capped arc
unsigned long leftArcStart = 0;
unsigned long leftStraightUntil = 0;

// TRIANGLE SKIP (course knowledge): after the 90 deg turn the left wall
// makes 2 LEFT turns, then the triangle sticks out ahead. When the robot
// sees a wall ahead after those 2 left turns, it doesn't turn there:
// it turns a little right, drives straight past the triangle and the
// U-turn, then goes back to left wall following (which turns left to
// find the next wall).
const bool  useTriangleSkip      = true;
const int   leftTurnsBeforeSkip  = 2;      // left turns before the triangle
const unsigned long leftTurnGap  = 1500;   // ms: arcs closer than this = same turn
const unsigned long leftTurnMinArc = 600;  // ms: shorter arcs are wiggles, not turns
const unsigned long skipMinPhaseTime = 3000; // ms into left wall following before a skip is allowed
const unsigned long skipFrontIgnore = 800;   // ms at the start of the straight: ignore the front
                                             // (the triangle face is still right there)
const int   skipTurnRightDeg     = 35;     // deg right before driving straight
const unsigned long skipStraightTime = 2500; // ms straight (tune on the course)
const float skipFrontStop        = 10.0;   // cm: wall this close ends the straight early
int  leftTurnCount = 0;
unsigned long lastLeftTurnTime = 0;
bool triangleSkipped = false;

// Look forward for a wall ahead this often (0 = never)
const unsigned long frontGlanceInterval = 1000;  // ms (each look costs ~0.5 s of servo moves)
const float leftFrontCornerDistance = 25.0;      // wall ahead closer than this = turn right

float lastGoodLeft = 10.0;
int leftJumpCount = 0;

// Course setting: which wall the full run follows after the line
const bool courseUsesLeftWall = true;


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

// Closer than this to the right wall = about to scrape/stick: turn left hard
const float tooCloseRight = 6.0;   // cm

void wallFollowStep(float rightDistance) {

  unsigned long now = millis();

  if (rightDistance < tooCloseRight) {
    setMotors(30, maxMotorSpeed);     // left wheel slow, right wheel fast
    lastPIDTime = now;
    Serial.print(F("TOO CLOSE right=")); Serial.println(rightDistance);
    return;
  }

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
  Serial.print(F("NORMAL | right="));
  Serial.print(rightDistance);
  Serial.print(F(" correction="));
  Serial.print(correction);
  Serial.print(F(" L="));
  Serial.print(leftSpeed);
  Serial.print(F(" R="));
  Serial.println(rightSpeed);
}


// =====================================================
// WALL FOLLOWING + CORNERS
// Logic restored from the old working wall-follow code (MyRobot-V1).
// Speeds use today's slower values.
// =====================================================

// INSIDE CORNER: wall in front. Stop, pivot left in place until front is clear.
void handleInsideCorner() {

  Serial.println(F("INSIDE CORNER -> turning LEFT"));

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
    Serial.print(F("Turning left, front: "));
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

  Serial.println(F("OUTSIDE CORNER -> turning RIGHT"));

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
    Serial.print(F("Looking for right wall: "));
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
      Serial.print(F("GLITCH ignored: "));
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

  Serial.print(F("front: "));
  Serial.print(frontDistance);
  Serial.print(F("  right: "));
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
    Serial.println(F("NO TARGET"));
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
// IR SENSOR TEST
// =====================================================

void printIRSensors() {

  int leftIR = digitalRead(leftIRPin);
  int middleIR = digitalRead(middleIRPin);
  int rightIR = digitalRead(rightIRPin);

  Serial.print(F("IR | L="));
  Serial.print(leftIR);
  Serial.print(F(" M="));
  Serial.print(middleIR);
  Serial.print(F(" R="));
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
    Serial.print(F("LINE "));
    Serial.print(L);
    Serial.print(M);
    Serial.print(R);
    Serial.print(F(" dir="));
    Serial.print(lastLineDirection);
    Serial.print(F(" side="));
    Serial.print(sideSeen);
    Serial.print(F(" state="));
    Serial.print(lineState);
    Serial.print(F(" exit="));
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
      Serial.println(F("STOP"));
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

    Serial.print(F("SWEEP step="));
    Serial.print(i - half);   // negative = left of center
    Serial.print(F(" dist="));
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

void finishObjectTouch() {

  stopRobot();

  Serial.println("OBJ: FINAL PUSH");

  driveForward(touchPushSpeed);

  if (!waitMs(touchPushTime)) {
    stopRobot();
    return;
  }

  // Permanently stop this run
  stopRobot();

  objectDone = true;
  objectFound = false;

  running = false;
  autoMode = false;

  followObject = false;
  followWall = false;
  followLine = false;
  followMe = false;
  followLeftWall = false;
  followHardWall = false;

  frontServo.detach();
  servoHeld = false;

  digitalWrite(enA, LOW);
  digitalWrite(enB, LOW);

  Serial.println("OBJ: TASK COMPLETE");
  Serial.println("ALL MOTORS AND SERVO STOPPED");
}

// Drive toward the object for one chunk, then stop so we can re-aim
void driveTowardObject(float startDist) {

  stopRobot();

  float d = readServoSensorFiltered();

  Serial.print("BEFORE DRIVING: ");
  Serial.println(d);

  // Confirm a valid object ahead
  if (d < 2.0 || d >= objectDetectRange) {
    Serial.println("OBJ: NO VALID TARGET");
    return;
  }

  // Reject unexpected distance changes
  if (fabs(d - startDist) > objectLostJump) {
    Serial.println("OBJ: ALIGNMENT FAILED");
    return;
  }

if (d <= touchDistance) {

  stopRobot();

  float confirm = readServoSensorFiltered();

  if (confirm >= 2.0 &&
      confirm <= touchDistance) {

    finishObjectTouch();
  }

  return;
}

  unsigned long t0 = millis();

  int closeCount = 0;
  int lostCount = 0;

  Serial.println("OBJ: DRIVING FORWARD");

  driveForward(objectDriveSpeed);

  while (millis() - t0 < driveChunkTime) {

    if (buttonPressed()) {
      running = false;
      autoMode = false;
      followObject = false;
      stopRobot();
      return;
    }

    d = readFrontDistance();

    Serial.print("DRIVING | DISTANCE: ");
    Serial.println(d);

    // Invalid or unexpected reading
    if (d < 2.0 ||
        d >= objectDetectRange ||
        d > startDist + objectLostJump) {

      stopRobot();
      lostCount++;

      if (lostCount >= 2) {
        Serial.println("OBJ: LOST TARGET");
        return;
      }

      if (!waitMs(60)) return;
      continue;
    }

    lostCount = 0;

    // Check whether object is reached
    if (d <= touchDistance) {

      stopRobot();
      closeCount++;

if (closeCount >= 3) {
  finishObjectTouch();
  return;
}

    } else {

      closeCount = 0;

      int speed = objectDriveSpeed;

      if (d < 20.0) {
        speed = 110;
      }

      driveForward(speed);
    }

    if (!waitMs(60)) {
      stopRobot();
      return;
    }
  }

  stopRobot();

  Serial.println("OBJ: DRIVE COMPLETE, RE-AIMING");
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
      Serial.println(F("OBJ: lost, wide sweep"));
      objectFound = false;
    }
    else {
      // Nothing in the front half: keep turning right to look behind
      Serial.println(F("OBJ: nothing found, turning around"));
      turnSteps(1, wideHalfSteps);
    }
    return;
  }

  Serial.print(F("OBJ: closest at step "));
  Serial.print(best - half);
  Serial.print(F(" dist="));
  Serial.println(dist);

  // Robot is at the far right (index 2*half): turn back left to the best index
  if (!turnSteps(-1, 2 * half - best)) return;

  objectFound = true;
  driveTowardObject(dist);
}


// =====================================================
// SERVO HELPERS
// =====================================================

int servoAngleNow = -1;

// true while sweeping: servo stays attached between steps (motors are
// stopped then). Detaching every step can cut a pulse short, which makes
// the servo jerk to a random angle.
// Move the servo, wait for it to get there, then DETACH it.
// While attached, the servo stops the left motor from working on this
// robot, so it is only attached while it is actually moving. A detached
// servo stays where it was left.
void setServo(int angle) {
  angle = constrain(angle, servoMinAngle, servoMaxAngle);
  if (angle == servoAngleNow) return;
  int moved = abs(angle - servoAngleNow);

  if (servoHeld) {
    frontServo.write(angle);
    unsigned long w = (servoAngleNow < 0) ? servoMoveTime : (unsigned long)moved * 4;
    if (w > servoMoveTime) w = servoMoveTime;
    if (w < 30) w = 30;
    delay(w);
    servoAngleNow = angle;
    return;
  }

  frontServo.write(angle);        // set the target first so it doesn't jump to 90
  frontServo.attach(servoPin, 500, 2500);   // wider pulse range = full travel
  if (!frontServo.attached()) {
  Serial.println("ERROR: SERVO ATTACH FAILED");
  stopRobot();
  return false;
}

Serial.println("SERVO ATTACHED SUCCESSFULLY");

  // about 3 ms per degree, at least servoMinHold, at most servoMoveTime
  unsigned long wait = (servoAngleNow < 0) ? servoMoveTime : (unsigned long)moved * 3;
  if (wait > servoMoveTime) wait = servoMoveTime;
  if (wait < servoMinHold) wait = servoMinHold;
  delay(wait);

  frontServo.detach();
  servoAngleNow = angle;
}

// Degrees LEFT of straight ahead for a servo angle (negative = right)
int servoToLeftDeg(int angle) {
  int sign = (servoLeftAngle > servoCenter) ? 1 : -1;
  return (angle - servoCenter) * sign;
}

// Servo angle for "degrees left of straight ahead"
int leftDegToServo(int leftDeg) {
  int sign = (servoLeftAngle > servoCenter) ? 1 : -1;
  return servoCenter + leftDeg * sign;
}


// =====================================================
// LEFT WALL FOLLOWING (front sensor turned LEFT by the servo)
// =====================================================

unsigned long lastFrontGlance = 0;

// Median of 3 readings from the (servo) front sensor
float readServoSensorFiltered() {

  float a = readFrontDistance();
  delay(60);

  float b = readFrontDistance();
  delay(60);

  float c = readFrontDistance();
  delay(60);

  return median3(a, b, c);
}

// INSIDE CORNER for a left wall: wall ahead, so pivot RIGHT until clear.
// Servo is pointing forward while this runs.
void handleLeftInsideCorner() {

  Serial.println(F("LEFT WALL: INSIDE CORNER -> turning RIGHT"));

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
    Serial.print(F("Turning right, front: "));
    Serial.println(frontClear);

    if (frontClear >= frontClearDistance) break;

    setMotors(wallTurnSpeed, -wallTurnSpeed);   // pivot right in place
    delay(40);

    if (millis() - startTime > insideMaxTurnTime) break;
  }

  stopRobot();
  delay(100);

  wallLostCount = 0;
  resetPID();
  lastGoodLeft = leftWallSetPoint;
}

void leftWallFollowStep() {

  // ----- Every so often, look forward for a wall ahead -----
  if (frontGlanceInterval > 0 && millis() - lastFrontGlance > frontGlanceInterval) {

    lastFrontGlance = millis();

    // Stop first: while the servo is attached the LEFT motor doesn't work,
    // so driving during the glance made the robot swerve into the wall
    stopRobot();
    setServo(servoCenter);
    float front = readFrontDistance();

    if (front < leftFrontCornerDistance) {
      handleLeftInsideCorner();
      setServo(servoLeftAngle);
      lastFrontGlance = millis();
      return;
    }

    setServo(servoLeftAngle);
  }

  // ----- Read the left wall -----
  float leftDistance = readServoSensorFiltered();

  // Too close to the left wall: turn right hard
  if (leftDistance < tooCloseRight) {
    setMotors(maxMotorSpeed, 30);
    lastPIDTime = millis();
    Serial.print(F("TOO CLOSE left=")); Serial.println(leftDistance);
    return;
  }

  // Ignore sudden one-off jumps
  if (fabs(leftDistance - lastGoodLeft) > maxJump) {
    leftJumpCount++;
    if (leftJumpCount < jumpConfirm) {
      Serial.print(F("LEFT GLITCH ignored: "));
      Serial.println(leftDistance);
      leftDistance = lastGoodLeft;
    }
    else {
      leftJumpCount = 0;
      lastGoodLeft = leftDistance;
    }
  }
  else {
    leftJumpCount = 0;
    lastGoodLeft = leftDistance;
  }

  // FIX: when the robot angles TOWARD the wall, the sound bounces away
  // and the sensor reads "no echo" (100). The old code took that as
  // "wall gone" and arced LEFT, straight into the wall. Now:
  //   - no echo = unknown: drive straight (only many in a row = wall gone)
  //   - a far but real reading = maybe gone: drive straight, confirm first
  //   - only a confirmed loss arcs left, and gently
  bool noEcho = (leftDistance >= maxDistance);

  if (noEcho) leftNoEchoCount++;
  else        leftNoEchoCount = 0;

  if (!noEcho && leftDistance > leftWallLostDistance) wallLostCount++;
  else if (!noEcho)                                   wallLostCount = 0;

  bool lost = (wallLostCount >= leftLostRequired) || (leftNoEchoCount >= leftNoEchoLost);

  if (lost) {
    setMotors(leftLostInner, leftLostOuter);   // gentle arc left
    Serial.print(F("LEFT WALL lost, arcing left | left="));
    Serial.println(leftDistance);
    return;
  }

  // Unsure (no echo, far, or a bit far): hold heading, never steer left.
  // Angled readings overestimate the distance, so steering left on them
  // turns the robot into the wall.
  if (noEcho || leftDistance > leftWallSetPoint + leftMaxLeftErr) {
    setMotors(baseSpeed, baseSpeed);
    Serial.print(F("LEFT hold straight | left=")); Serial.println(leftDistance);
    return;
  }

  // ----- Normal PID (mirror of right-wall version) -----
  unsigned long now = millis();
  float dt = (now - lastPIDTime) / 1000.0;
  if (dt <= 0) return;
  lastPIDTime = now;

  // Positive error = too far from LEFT wall -> steer LEFT
  float error = leftDistance - leftWallSetPoint;

  float P = Kp * error;
  float derivative = (error - previousError) / dt;
  float D = Kd * derivative;
  previousError = error;

  float correction = constrain(P + D, -maxCorrection, maxCorrection);

  int leftSpeed  = constrain(baseSpeed - int(correction), minMotorSpeed, maxMotorSpeed);
  int rightSpeed = constrain(baseSpeed + int(correction), minMotorSpeed, maxMotorSpeed);

  setMotors(leftSpeed, rightSpeed);

  Serial.print(F("LEFT WALL | left="));
  Serial.print(leftDistance);
  Serial.print(F(" corr="));
  Serial.print(correction);
  Serial.print(F(" L="));
  Serial.print(leftSpeed);
  Serial.print(F(" R="));
  Serial.println(rightSpeed);
}


// =====================================================
// OBJECT DETECTION WITH THE SERVO
// Robot stays still, servo sweeps the sensor, robot turns to the target.
// =====================================================

const int maxSweepPoints = 40;
float sweepDist[maxSweepPoints];
int   sweepAngle[maxSweepPoints];   // degrees left of straight ahead

// Turn the robot in place by `leftDeg` degrees (negative = right)
bool turnDegrees(int leftDeg) {
  if (abs(leftDeg) < minAimTurnDeg) return true;

  unsigned long ms;
  if (leftDeg > 0) {
    setMotors(-aimTurnSpeed, aimTurnSpeed);
    ms = (unsigned long)(leftDeg * msPerDegLeft);
  }
  else {
    setMotors(aimTurnSpeed, -aimTurnSpeed);
    ms = (unsigned long)(-leftDeg * msPerDegRight);
  }

  Serial.print(F("TURN ")); Serial.print(leftDeg); Serial.print(F(" deg, ms=")); Serial.println(ms);

  bool ok = waitMs(ms);
  stopRobot();
  if (ok) ok = waitMs(80);
  return ok;
}

// Sweep the servo from -spanDeg to +spanDeg (degrees left of center).
// Picks a target and returns true if one was found.
// targetLeftDeg / targetDist are filled in.
bool servoSweepRange(int fromDeg, int toDeg, int &targetLeftDeg, float &targetDist);

bool servoSweep(int spanDeg, int &targetLeftDeg, float &targetDist) {
  return servoSweepRange(-spanDeg, spanDeg, targetLeftDeg, targetDist);
}

// Sweep the servo from fromDeg to toDeg (degrees left of center).
bool servoSweepRange(int fromDeg, int toDeg, int &targetLeftDeg, float &targetDist) {

  int n = 0;

  // Keep the servo attached for the whole sweep (robot is stopped)
  stopRobot();
  frontServo.write(leftDegToServo(fromDeg));
  frontServo.attach(servoPin, 500, 2500);
  servoHeld = true;
  servoAngleNow = -1;              // force a full-time first move
  setServo(leftDegToServo(fromDeg));

  // Sweep from right to left
  for (int deg = fromDeg; deg <= toDeg && n < maxSweepPoints; deg += sweepStepDeg) {

    if (buttonPressed()) {
      running = false;
      autoMode = false;
      followObject = false;
      stopRobot();
      setServo(servoCenter);
      frontServo.detach();
      servoHeld = false;
      Serial.println(F("STOP"));
      return false;
    }

    setServo(leftDegToServo(deg));
    delay(servoStepSettle);

    // FIX: median of 3 instead of one raw reading, so widths and edges
    // are not jumpy (single bad echoes used to split or shrink objects)
    float d = readServoSensorFiltered();
    sweepAngle[n] = deg;
    sweepDist[n]  = d;
    n++;

    Serial.print(F("SERVO SWEEP deg="));
    Serial.print(deg);
    Serial.print(F(" dist="));
    Serial.println(d);
  }

  setServo(servoCenter);
  frontServo.detach();
  servoHeld = false;

  // ----- Group neighbouring readings into objects -----
  // A group = consecutive in-range readings whose distances are close.
  bool  found = false;
  float bestScore = 0;

  int i = 0;
  while (i < n) {

    // Out of range, or (first search only) too close to be a real object
float minValidDistance =
    objectFound ? 2.0 : minObjectDistance;

bool tooClose = sweepDist[i] < minValidDistance;

    if (sweepDist[i] >= objectDetectRange || tooClose) { i++; continue; }

    int start = i;
    float minD = sweepDist[i];
    int count = 1;

    // Extend the object while the next reading is at a similar distance.
    // A short run of missed readings (no echo = 100) inside the object is
    // bridged, so one bad reading doesn't split a big object in two.
    while (true) {
      int j = i + 1;
      int gap = 0;
      while (j < n && gap < maxGapPoints && sweepDist[j] >= objectDetectRange) { j++; gap++; }
bool ok = j < n &&
          sweepDist[j] < objectDetectRange &&
          sweepDist[j] >= minValidDistance &&
          fabs(sweepDist[j] - sweepDist[i])
          < sameObjectJump;
      if (!ok) break;
      i = j;
      count++;
      if (sweepDist[i] < minD) minD = sweepDist[i];
    }
    int end = i;

    // Core = readings close to the nearest point: the object's real face
    int coreFirst = -1, coreLast = -1;
    for (int k = start; k <= end; k++) {
      if (sweepDist[k] < objectDetectRange && sweepDist[k] <= minD + coreBand) {
        if (coreFirst < 0) coreFirst = k;
        coreLast = k;
      }
    }

    // FIX: raw angular span of the core, no beam-spread subtraction and
    // no clamp. The old code subtracted 20 deg, which with 5 deg steps
    // pushed almost every object to the 5 deg minimum, so every object
    // got the same "width" and the pick was basically random.
    int spanDeg = sweepAngle[coreLast] - sweepAngle[coreFirst] + sweepStepDeg;

    // Width-like score: distance x angular span (radians)
    float widthCm = minD * spanDeg * 3.14159 / 180.0;
    int centerDeg = (sweepAngle[coreFirst] + sweepAngle[coreLast]) / 2;

    Serial.print(F("  OBJECT at "));
    Serial.print(centerDeg);
    Serial.print(F(" deg, closest="));
    Serial.print(minD);
    Serial.print(F(" cm, span="));
    Serial.print(spanDeg);
    Serial.print(F(" deg, width~"));
    Serial.print(widthCm);
    Serial.println(F(" cm"));

    // Score: widest object on the first search, closest while approaching
    // First search: leftmost (course knowledge) or widest.
    // While approaching: closest, to keep tracking the chosen target.
 bool touchesEdge = (start == 0 || end == n - 1);

if (!objectFound && touchesEdge) {

  // Reduce priority instead of rejecting
  widthCm = widthCm * 0.7;

  Serial.println(F("EDGE OBJECT: reduced priority"));
}

    float score;
    if (!objectFound && pickLeftmostFirst) score = 1000.0 + centerDeg;   // larger angle = more left
    else if (!objectFound && pickLargest)  score = widthCm;
    else                                   score = 1000.0 - minD;

    if (count >= minObjectPoints && (!found || score > bestScore)) {
      found = true;
      bestScore = score;
      targetLeftDeg = centerDeg;
      targetDist = minD;
    }

    i++;
  }

  return found;
}

void objectDetectionStepServo() {

  if (objectDone) {
    stopRobot();
    return;
  }

  // First step only: drive forward a bit before searching
if (!entryDriveDone) {

  entryDriveDone = true;

  stopRobot();

  // Point the sensor straight ahead
  setServo(servoCenter);
  frontServo.detach();
  servoHeld = false;

  if (!waitMs(200)) return;

  Serial.println("OBJ: ENTRY DRIVE START");

  unsigned long t0 = millis();

  while (millis() - t0 < entryDriveTime) {

    float f = readFrontDistance();

    if (f < entryFrontStop) {
      Serial.println("OBJ: OBSTACLE AHEAD");
      break;
    }

    driveForward(entryDriveSpeed);

    if (!waitMs(60)) return;
  }

  // Completely stop before scanning
  stopRobot();

  digitalWrite(enA, LOW);
  digitalWrite(enB, LOW);

  if (!waitMs(300)) return;

  // Force servo to update its position
  servoAngleNow = -1;

  Serial.println("OBJ: ENTRY COMPLETE");
  Serial.println("OBJ: START SCANNING");
}

  stopRobot();

  // (leftHalfFailed: if the left-half search finds nothing once,
  //  fall back to a full sweep; reset in startObjectMode)

  int fromDeg, toDeg;
  if (objectFound)                                { fromDeg = -narrowSweepSpan; toDeg = narrowSweepSpan; }
  else if (!leftHalfFailed)                      { fromDeg = firstSweepFrom;   toDeg = firstSweepTo;    }
  else                                            { fromDeg = -wideSweepSpan;   toDeg = wideSweepSpan;   }

  int targetDeg = 0;
  float targetDist = maxDistance;

  bool found = servoSweepRange(fromDeg, toDeg, targetDeg, targetDist);

  if (!running) return;   // stopped by button

  if (!found) {
    if (objectFound) {
      Serial.println(F("OBJ: lost, wide sweep"));
      objectFound = false;
    }
    else {
      // Hardcoded fallback turned off: sweep again instead
      // Serial.println(F("OBJ: nothing found, using hardcoded 30 deg left"));
      // if (!turnDegrees(objectGuessLeftDeg)) return;
      // setServo(servoCenter);
      // objectFound = true;
      // driveTowardObject(maxDistance);
      Serial.println(F("OBJ: nothing found, sweeping again"));
      if (!waitMs(300)) return;
    }
    return;
  }

  Serial.print(F("OBJ: target at "));
  Serial.print(targetDeg);
  Serial.print(F(" deg (left +), dist="));
  Serial.println(targetDist);

  // Face the target, sensor straight ahead, drive a chunk
  if (!turnDegrees(targetDeg)) return;
  setServo(servoCenter);

  objectFound = true;
  driveTowardObject(targetDist);
}


void startObjectMode();   // defined below

// =====================================================
// HARDCODED WALL SECTION
// =====================================================

void hwNextPhase(const char* name) {
  hwPhase++;
  hwPhaseStart = millis();
  logWrite(10 + hwPhase, readRightDistance(), readFrontDistance());   // 1x = entered phase x
  digitalWrite(logLed, (hwPhase == 3 || hwPhase == 4) ? HIGH : LOW);
  Serial.print(F("HARD WALL: "));
  Serial.println(name);
}

void hardWallDone() {
  stopRobot();
  digitalWrite(logLed, LOW);
  logWrite(99, 0, 0);   // 99 = wall section finished
  followHardWall = false;
  if (autoMode) {
    startObjectMode();
  }
  else {
    running = false;
    Serial.println(F("WALL SECTION: done (test mode, stopping)"));
  }
}

bool onWhiteLine() {
  return digitalRead(leftIRPin)   == WHITE &&
         digitalRead(middleIRPin) == WHITE &&
         digitalRead(rightIRPin)  == WHITE;
}

void forkTurn(int deg);   // defined below

// An arc just ended: count it as a left turn only if it was a real turn
// (long enough) and not the same turn as the last one (gap).
void endLeftArc() {
  leftArcing = false;
  unsigned long dur = millis() - leftArcStart;
  if (dur >= leftTurnMinArc && leftArcStart - lastLeftTurnTime > leftTurnGap) {
    leftTurnCount++;
    Serial.print(F("LEFT TURN #")); Serial.println(leftTurnCount);
    logWrite(55, leftTurnCount, dur / 100);   // 55 = turn counted, front col = arc length (0.1 s)
  }
  if (dur >= leftTurnMinArc) lastLeftTurnTime = millis();
}

// Drive past the triangle and the U-turn (hardcoded), then resume.
void triangleSkip() {
  triangleSkipped = true;
  Serial.println(F("TRIANGLE: skipping (turn right, straight)"));
  logWrite(60, leftTurnCount, 0);          // 60 = triangle skip started
  digitalWrite(logLed, HIGH);
  stopRobot();
  delay(hwPauseTime);
  forkTurn(-skipTurnRightDeg);             // negative = right
  unsigned long t0 = millis();
  setMotors(hwStraightSpeed, hwStraightSpeed + hwStraightLeftBias);
  while (millis() - t0 < skipStraightTime) {
    if (buttonPressed()) { running = false; stopRobot(); return; }
    if (millis() - t0 > skipFrontIgnore && readFrontDistance() < skipFrontStop) break;
    delay(30);
  }
  stopRobot();
  delay(hwPauseTime);
  digitalWrite(logLed, LOW);
  logWrite(61, 0, 0);                      // 61 = skip done
  // Back to left wall following: no wall on the left yet, so it will
  // arc left until it finds one
  wallLostCount = 0;
  leftNoEchoCount = 0;
  leftArcing = false;
  leftStraightUntil = 0;
  resetPID();
}

// LEFT WALL FOLLOWING with the side sensor mounted on the left.
// Front sensor (servo centred) handles walls ahead.
void leftWallFollowFixed() {

  float front = readFrontDistance();
  delay(10);
  float leftDistance = readRightFiltered();   // side sensor is on the LEFT now
  delay(10);

  Serial.print(F("LWALL | front=")); Serial.print(front);
  Serial.print(F(" left="));         Serial.println(leftDistance);

  // Wall ahead: pivot RIGHT (capped). While arcing round a wall end,
  // only a very close wall counts.
  if (front < (leftArcing ? arcFrontStop : frontCornerDistance)) {
    if (useTriangleSkip && !triangleSkipped && leftTurnCount >= leftTurnsBeforeSkip &&
        millis() - hwPhaseStart > skipMinPhaseTime) {
      triangleSkip();
      return;
    }
    handleLeftInsideCorner();
    return;
  }

  // Too close: turn right hard
  if (leftDistance < tooCloseRight) {
    setMotors(maxMotorSpeed, 30);
    lastPIDTime = millis();
    return;
  }

  // No echo / far readings: see leftWallFollowStep for why we hold straight
  bool noEcho = (leftDistance >= maxDistance);
  if (noEcho) leftNoEchoCount++;
  else        leftNoEchoCount = 0;
  if (!noEcho && leftDistance > leftWallLostDistance) wallLostCount++;
  else if (!noEcho)                                   wallLostCount = 0;

  // Just finished a capped arc: drive straight a moment before arcing again
  if (millis() < leftStraightUntil) {
    setMotors(baseSpeed, baseSpeed);
    return;
  }

  if (wallLostCount >= leftLostRequired || leftNoEchoCount >= leftNoEchoLost) {
    if (!leftArcing) {
      leftArcing = true;
      leftArcStart = millis();
    }
    if (millis() - leftArcStart > leftArcMaxTime) {
      // Turned enough: straighten out instead of spinning all the way round
      endLeftArc();
      wallLostCount = 0;
      leftNoEchoCount = 0;
      leftStraightUntil = millis() + leftArcStraightTime;
      setMotors(baseSpeed, baseSpeed);
      Serial.println(F("LEFT ARC capped: going straight"));
      return;
    }
    setMotors(leftLostInner, leftLostOuter);   // wall really gone: arc left
    return;
  }
  if (leftArcing) endLeftArc();
  if (noEcho || leftDistance > leftWallSetPoint + leftMaxLeftErr) {
    setMotors(baseSpeed, baseSpeed);           // unsure: hold heading
    return;
  }

  // PID (mirror of the right-wall version)
  unsigned long now = millis();
  float dt = (now - lastPIDTime) / 1000.0;
  if (dt <= 0) return;
  lastPIDTime = now;
  float error = leftDistance - leftWallSetPoint;   // + = too far from LEFT wall -> steer left
  float derivative = (error - previousError) / dt;
  previousError = error;
  float correction = constrain(leftKp * error + Kd * derivative, -leftMaxCorrection, leftMaxCorrection);
  int leftSpeed  = constrain(baseSpeed - int(correction), minMotorSpeed, maxMotorSpeed);
  int rightSpeed = constrain(baseSpeed + int(correction), minMotorSpeed, maxMotorSpeed);
  setMotors(leftSpeed, rightSpeed);
}

// Turn in place by deg (left +) with the same timing as the 90 deg turn
void forkTurn(int deg) {
  if (abs(deg) < 5) return;
  unsigned long ms = (unsigned long)(abs(deg) * (hwTurnRightTime / 90.0));
  if (deg > 0) setMotors(-hwTurnSpeed, hwTurnSpeed);
  else         setMotors(hwTurnSpeed, -hwTurnSpeed);
  delay(ms);
  stopRobot();
  delay(hwPauseTime);
}

// Sweep, find open paths, return the angle to drive at (left +).
// Returns 0 (straight) if it can't decide.
int forkLook() {
  stopRobot();
  delay(200);
  int n = 0;
  frontServo.write(leftDegToServo(forkLookFrom));
  frontServo.attach(servoPin, 500, 2500);
  servoHeld = true;
  servoAngleNow = -1;
  for (int deg = forkLookFrom; deg <= forkLookTo && n < maxSweepPoints; deg += forkLookStep) {
    setServo(leftDegToServo(deg));
    delay(servoStepSettle);
    float d = readServoSensorFiltered();
    sweepAngle[n] = deg;
    sweepDist[n] = d;
    n++;
    Serial.print(F("FORK LOOK deg=")); Serial.print(deg);
    Serial.print(F(" dist=")); Serial.println(d);
  }
  setServo(servoCenter);
  frontServo.detach();
  servoHeld = false;

  // Find openings: runs of far readings
  int oFrom[6], oTo[6], oCount = 0;
  int i = 0;
  while (i < n && oCount < 6) {
    if (sweepDist[i] < forkOpenDist) { i++; continue; }
    int st = i;
    while (i + 1 < n && sweepDist[i + 1] >= forkOpenDist) i++;
    if (i - st + 1 >= forkMinOpenPts) {
      oFrom[oCount] = sweepAngle[st];
      oTo[oCount]   = sweepAngle[i];
      oCount++;
    }
    i++;
  }

  for (int k = 0; k < oCount; k++) {
    Serial.print(F("  OPENING ")); Serial.print(oFrom[k]);
    Serial.print(F(" to ")); Serial.println(oTo[k]);
    logWrite(50, (oFrom[k] + 90), (oTo[k] + 90));   // 50 = opening, angles +90
  }

  if (oCount == 0) {
    Serial.println(F("FORK: no opening seen, going straight"));
    return 0;
  }

  // Openings are listed right -> left. The robot may be tilted, so the
  // ANGLES can't be trusted, but the ORDER can: the rightmost opening is
  // the dead end, the next one to its left is the middle path.
  // Rightmost opening = dead end ONLY if it is clearly to the right
  // (centre further right than forkDeadEndAngle). If the robot is already
  // past it, the dead end isn't in the sweep, and the rightmost opening
  // IS the middle path.
  // Skip the rightmost opening if it is clearly on the right (dead end).
  // Of the rest, take the one closest to straight ahead. The robot is
  // usually already facing the middle path; if the middle path doesn't
  // read as "open" (something in it within forkOpenDist), the nearest
  // remaining opening is the LEFT path, so anything more than
  // forkMaxTurn away means: don't turn, go straight.
  int skip = -1;
  int rightCenter = (oFrom[0] + oTo[0]) / 2;
  if (rightCenter < forkDeadEndAngle) skip = 0;
  Serial.print(F("FORK: rightmost opening at ")); Serial.print(rightCenter);
  Serial.println(skip == 0 ? F(" = dead end, skipping it") : F(""));
  int best = -1;
  for (int k = 0; k < oCount; k++) {
    if (k == skip) continue;
    int c = (oFrom[k] + oTo[k]) / 2;
    if (best < 0 || abs(c) < abs((oFrom[best] + oTo[best]) / 2)) best = k;
  }
  if (best < 0 || abs((oFrom[best] + oTo[best]) / 2) > forkMaxTurn) {
    Serial.println(F("FORK: no opening near straight ahead, going straight"));
    logWrite(51, 90, 0);
    return 0;
  }
  if (forkPickByAngle) {             // old rule: closest to straight, skip far right
    best = -1;
    for (int k = 0; k < oCount; k++) {
      int c = (oFrom[k] + oTo[k]) / 2;
      if (c < forkRightLimit) continue;
      if (best < 0 || abs((oFrom[k] + oTo[k]) / 2) < abs((oFrom[best] + oTo[best]) / 2)) best = k;
    }
    if (best < 0) { Serial.println(F("FORK: only right-side openings, going straight")); return 0; }
  }
  int bestCenter = (oFrom[best] + oTo[best]) / 2;
  Serial.print(F("FORK: taking opening at ")); Serial.print(bestCenter);
  Serial.println(F(" deg"));
  logWrite(51, bestCenter + 90, 0);           // 51 = chosen angle +90
  return bestCenter;
}

void hardWallStep() {

  unsigned long t = millis() - hwPhaseStart;

  // Sensor record every logInterval ms during phases 2-5
  if (hwPhase >= 2 && millis() - lastLogTime >= logInterval) {
    lastLogTime = millis();
    logWrite(hwPhase, readRightDistance(), readFrontDistance());
  }

  switch (hwPhase) {

    // 0: short stop after the line ends ('h' test: wait 3 s to unplug USB)
    case 0:
      stopRobot();
      if (t > hwFirstPause) hwNextPhase("1 turn right");
      break;

    // 1: hardcoded 90 deg right turn
    case 1:
      setMotors(hwTurnSpeed, -hwTurnSpeed);
      if (t > hwTurnRightTime) {
        stopRobot();
        delay(hwPauseTime);
        resetPID();
        hwForkCount = 0;
        hwWallSeenCount = 0;
        if (useLeftWallSection) {
          // Servo sensor: point it at the left wall. Fixed left sensor:
          // keep the servo forward to watch for walls ahead.
          if (sideSensorOnLeft) setServo(servoCenter);
          else                  setServo(servoLeftAngle);
          wallLostCount = 0;
          lastGoodLeft = leftWallSetPoint;
          leftJumpCount = 0;
          lastFrontGlance = millis();
          leftNoEchoCount = 0;
          leftTurnCount = 0;
          lastLeftTurnTime = 0;
          triangleSkipped = false;
          hwPhase = 6;
          hwNextPhase("7 follow LEFT wall to white line");
          break;
        }
        hwNextPhase("2 follow right wall to fork");
      }
      break;

    // 2: follow the right wall until it disappears
    case 2: {
      float front = readFrontDistance();
      float right = readRightFiltered();

      Serial.print(F("WALL1 | front=")); Serial.print(front);
      Serial.print(F(" right="));        Serial.println(right);

      // The right wall must be SEEN first (2 readings under hwWallFoundDist).
      // Right after the turn the right side can still read open, and that
      // used to start the fork sweep before the robot was in the corridor.
      if (right < hwWallFoundDist && hwWallSeenCount < 2) hwWallSeenCount++;
      bool wallSeen = (hwWallSeenCount >= 2);

      if (wallSeen && t > hwFollowMinTime && right > hwForkOpenDist) hwForkCount++;
      else                                                           hwForkCount = 0;

      if (hwForkCount >= hwForkConfirm || t > hwFollowMaxTime) {
        Serial.println(F("FORK: right wall gone"));
        if (useForkLook) {
          digitalWrite(logLed, HIGH);
          int deg = forkLook();
          forkTurn(deg);
        }
        hwNextPhase("3 straight past fork");
        break;
      }

      if (front < hwFrontStop) {             // wall ahead (corridor bends left): short left turn
        handleInsideCorner();
        break;
      }

      // Possible opening: hold heading, don't steer into it
      if (right > wallSetPoint + hwMaxRightErr) setMotors(hwStraightSpeed, hwStraightSpeed + hwStraightLeftBias);
      else                                      wallFollowStep(right);
      break;
    }

    // 3: straight past the fork
    case 3: {
      setMotors(hwStraightSpeed, hwStraightSpeed + hwStraightLeftBias);
      float f3 = readFrontDistance();
      Serial.print(F("STRAIGHT | front=")); Serial.println(f3);
      if (f3 < hwFrontStop) { stopRobot(); hwNextPhase("4 find right wall"); break; }
      if (t > hwForkStraightTime) {
        hwForkCount = 0;
        hwNextPhase("4 find right wall");
      }
      break;
    }

    // 4: straight until the right wall is close again
    case 4: {
      setMotors(hwStraightSpeed, hwStraightSpeed + hwStraightLeftBias);
      float right = readRightFiltered();

      Serial.print(F("FIND WALL | right=")); Serial.println(right);

      if (right < hwWallFoundDist) hwForkCount++;
      else                         hwForkCount = 0;

      if (hwForkCount >= hwFoundConfirm || t > hwFindMaxTime ||
          readFrontDistance() < hwFrontStop) {
        Serial.print(F("RIGHT WALL found, right=")); Serial.println(right);
        resetPID();
        wallLostCount = 0;
        cornerCooldownUntil = 0;
        hwNextPhase("5 follow right wall to the end");
      }
      break;
    }

    // 5: normal right wall following (with corners) until the white line
    case 5:
      if (onWhiteLine()) {
        Serial.println(F("WHITE LINE: wall section done"));
        hardWallDone();
        break;
      }
      if (t > hwFinalMaxTime) {
        Serial.println(F("WALL SECTION: time limit, stopping"));
        hardWallDone();
        break;
      }
      if (t < hwNoRightTurnTime) {
        // Early in phase 5: if the right wall vanishes, keep going straight
        // instead of the outside-corner right turn (avoids the dead end)
        float r5 = readRightFiltered();
        float f5 = readFrontDistance();
        Serial.print(F("WALL2 (no right turns) | front=")); Serial.print(f5);
        Serial.print(F(" right=")); Serial.println(r5);
        if (f5 < frontCornerDistance) { handleInsideCorner(); break; }
        if (r5 > rightWallLostDistance) setMotors(hwStraightSpeed, hwStraightSpeed);
        else                            wallFollowStep(r5);
        break;
      }
      wallFollowWithCorners();
      break;

    // 7: left wall following until the white line
    case 7:
      if (onWhiteLine()) {
        Serial.println(F("WHITE LINE: wall section done"));
        setServo(servoCenter);
        hardWallDone();
        break;
      }
      if (t > hwFinalMaxTime) {
        Serial.println(F("WALL SECTION: time limit, stopping"));
        setServo(servoCenter);
        hardWallDone();
        break;
      }
      if (sideSensorOnLeft) leftWallFollowFixed();
      else                  leftWallFollowStep();
      break;

    default:
      hardWallDone();
      break;
  }
}


// =====================================================
// MODE SWITCHING  (line -> wall -> object)
// =====================================================

void clearModes() {
  followLine = false;
  followWall = false;
  followMe = false;
  followObject = false;
  followLeftWall = false;
  followHardWall = false;
}

void startHardWallMode() {
  hwFirstPause = autoMode ? hwPauseTime : hwTestStartDelay;
  logClear();
  digitalWrite(logLed, LOW);
  clearModes();
  followHardWall = true;
  stopRobot();
  setServo(servoCenter);
  hwPhase = 0;
  hwPhaseStart = millis();
  lastModeSwitch = millis();
  finishLineCount = 0;
  Serial.println(F("MODE: WALL SECTION (guided)"));
}

void startLeftWallMode() {
  clearModes();
  followLeftWall = true;
  stopRobot();
  if (sideSensorOnLeft) setServo(servoCenter);
  else                  setServo(servoLeftAngle);
  wallLostCount = 0;
  resetPID();
  lastGoodLeft = leftWallSetPoint;
  leftJumpCount = 0;
  lastFrontGlance = millis() - frontGlanceInterval;
  leftNoEchoCount = 0;
  leftTurnCount = 0;
  lastLeftTurnTime = 0;
  triangleSkipped = false;
  lastModeSwitch = millis();
  finishLineCount = 0;
  Serial.println(F("MODE: LEFT WALL FOLLOWING"));
}

void startLineMode() {
  lineEndCount = 0;
  wallZoneArmed = false;
  wallZoneCount = 0;
  lineLostSince = 0;
  clearModes();
  followLine = true;
  setServo(servoCenter);
  resetLineState();
  lastLineSeenTime = millis();
  lastModeSwitch = millis();
  wallSeenCount = 0;
  Serial.println(F("MODE: LINE FOLLOWING"));
}

void startWallMode() {
  clearModes();
  followWall = true;
  setServo(servoCenter);
  wallLostCount = 0;
  cornerCooldownUntil = 0;
  resetPID();
  lastWallSeenTime = millis();
  lastModeSwitch = millis();
  finishLineCount = 0;
  Serial.println(F("MODE: WALL FOLLOWING"));
}

void startObjectMode() {
  clearModes();
  followObject = true;
  objectFound = false;
  objectDone = false;
  leftHalfFailed = false;
  entryDriveDone = false;
  stopRobot();
  setServo(servoCenter);
  lastModeSwitch = millis();
  Serial.println(F("MODE: OBJECT DETECTION"));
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

  // ---------- LINE -> WALL ----------
  // 1. Right wall within 30 cm (3 readings) = entered the walled area: ARM
  // 2. Armed + line ended (or wall close ahead) = turn right 90, wall section
  if (followLine && manualLineToWall) return;   // button does this switch

  if (followLine) {

    if (wallZoneArmed) {
      // Checked every loop (no throttle) so the line search never gets
      // the chance to spin the robot back onto the line
      if (anyLineSensor()) {
        lineLostSince = 0;
      }
      else {
        if (lineLostSince == 0) lineLostSince = now;
        if (now - lineLostSince >= armedLineLostTime) {
          Serial.println(F("LINE END (armed): line gone -> turn right"));
          stopRobot();
          startHardWallMode();
          return;
        }
      }
    }

    if (now - lastLineEndCheck < lineEndCheckInterval) return;
    lastLineEndCheck = now;

    if (!wallZoneArmed) {
      float right = readRightFiltered();
      if (right < wallZoneDist) wallZoneCount++;
      else                      wallZoneCount = 0;

      if (wallZoneCount >= wallZoneConfirm) {
        wallZoneArmed = true;
        Serial.print(F("WALL ZONE: right wall at "));
        Serial.print(right);
        Serial.println(F(" cm, ready to turn right at line end"));
      }
      return;
    }

    // Armed: a wall close in front also ends the line section
    float front = readFrontDistance();
    if (front < lineEndWallDistance) {
      lineEndCount++;
      if (lineEndCount >= lineEndConfirm) {
        Serial.print(F("LINE END (armed): wall ahead at "));
        Serial.println(front);
        stopRobot();
        startHardWallMode();
      }
    }
    else {
      lineEndCount = 0;
    }
    return;
  }

  // ---------- WALL -> OBJECT: white line across the path (111) ----------
  // (Wall section: only from the middle path on, so the end of the
  //  line-following tape at the turn can't be mistaken for the finish line)
  if (followWall || followLeftWall || (followHardWall && hwPhase >= 3)) {

    bool L = (digitalRead(leftIRPin)   == WHITE);
    bool M = (digitalRead(middleIRPin) == WHITE);
    bool R = (digitalRead(rightIRPin)  == WHITE);

    if (L && M && R) finishLineCount++;
    else             finishLineCount = 0;

    if (finishLineCount >= finishLineRequired) {
      stopRobot();
      Serial.println(F("FINISH LINE: all 3 sensors on tape"));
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
  pinMode(logLed, OUTPUT);
  digitalWrite(logLed, LOW);

  // Servo: start pointing straight ahead (setServo attaches, moves, detaches)
  setServo(servoCenter);

  // Encoders: disabled. Setting A4 as INPUT here would break the
  // right ultrasonic trig pin (A4).
  // pinMode(leftEncoderPin, INPUT);
  // pinMode(rightEncoderPin, INPUT);
  // lastLeftEncoderState = digitalRead(leftEncoderPin);
  // lastRightEncoderState = digitalRead(rightEncoderPin);

  // Serial
  Serial.begin(115200);

  Serial.println(F("t_ms,left_count,right_count,left_ticks_s,right_ticks_s"));

  stopRobot();
  resetPID();

  Serial.println(F("ROBOT READY"));
  Serial.println(F("Button or g: full course (line -> hardcoded wall -> object)"));
  Serial.println(F("h: wall section only (guided)"));
  Serial.println(F("o: object detection only (servo sweep)"));
  Serial.println(F("k: left wall following only"));
  Serial.println(F("v: servo sweep test (prints distances, no driving)"));
  Serial.println(F("t: turn test (robot turns 90 deg left)"));
}


// =====================================================
// LOOP
// =====================================================

void loop() {

  // updateEncoders();   // disabled: A4 is the right ultrasonic trig pin

  // Disabled while line following: Serial output slows the loop.
  // printEncoderTelemetry();
  // printIRSensors();


  // ===================================================
  // BUTTON START / STOP (LINE FOLLOWING)
  // ===================================================

  if (buttonPressed()) {

    if (!running && buttonStartsWall) {
      running = true;
      autoMode = true;
      startHardWallMode();
      hwFirstPause = buttonWallStartDelay;
      Serial.println(F("BUTTON: START WALL SECTION (test)"));
    }
    else if (!running) {
      running = true;
      autoMode = true;
      startLineMode();
      Serial.println(F("BUTTON: START FULL COURSE (line following)"));
    }
    else if (manualLineToWall && followLine) {
      Serial.println(F("BUTTON: switch to WALL SECTION"));
      stopRobot();
      startHardWallMode();
    }
    else if (manualLineToWall && followHardWall) {
      Serial.println(F("BUTTON: switch to OBJECT DETECTION"));
      stopRobot();
      startObjectMode();
    }
    else {
      running = false;
      autoMode = false;
      clearModes();
      stopRobot();
      Serial.println(F("BUTTON: STOP"));
    }
  }


  // ===================================================
  // SERIAL CONTROLS
  // ===================================================

  if (Serial.available() > 0) {

    char command = Serial.read();

    // Serial Monitor sends a newline after each letter: ignore it, or it
    // counts as a manual command and stops the mode that just started
    if (command == '\n' || command == '\r' || command == ' ') return;

    // Any manual command turns auto mode off (sensor tests don't)
    if (command != 'u' && command != 'i' && command != 'g' && command != 'o' && command != 'v' && command != 'h' && command != 'p') {
      autoMode = false;
      followObject = false;
      followLeftWall = false;
      followHardWall = false;
    }

    // FULL COURSE
    if (command == 'g') {
      running = true;
      autoMode = true;
      startLineMode();
      Serial.println(F("START FULL COURSE"));
    }

    // OBJECT DETECTION ONLY (test this section by itself)
    else if (command == 'o') {
      running = true;
      autoMode = false;
      startObjectMode();
    }

    // WALL SECTION ONLY (guided moves, 3 s delay to unplug USB)
    else if (command == 'p') {
      logPrint();
    }

    else if (command == 'h') {
      running = true;
      autoMode = false;
      startHardWallMode();
    }

    // LEFT WALL FOLLOWING ONLY
    else if (command == 'k') {
      running = true;
      startLeftWallMode();
    }

    // SERVO SWEEP TEST: robot stays still, prints what the sensor sees
    else if (command == 'v') {
      int deg; float dist;
      bool wasRunning = running;
      running = true;
      bool found = servoSweep(wideSweepSpan, deg, dist);
      running = wasRunning;
      if (found) {
        Serial.print(F("TARGET at "));
        Serial.print(deg);
        Serial.print(F(" deg (left +), dist="));
        Serial.println(dist);
      }
      else {
        Serial.println(F("NO OBJECT IN RANGE"));
      }
    }

    // TURN TEST: robot turns 90 deg left (calibrate msPerDegLeft)
    else if (command == 't') {
      running = true;
      turnDegrees(90);
      running = false;
      stopRobot();
    }

    // FOLLOW ME
    else if (command == 'm') {

      followMe = !followMe;
      followWall = false;
      followLine = false;

      if (followMe) {
        running = true;
        Serial.println(F("FOLLOW ME ON"));
      }
      else {
        running = false;
        stopRobot();
        Serial.println(F("FOLLOW ME OFF"));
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
        Serial.println(F("WALL FOLLOW ON"));
      }
      else {
        running = false;
        stopRobot();
        Serial.println(F("WALL FOLLOW OFF"));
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
        Serial.println(F("LINE FOLLOW ON"));
      }
      else {
        running = false;
        stopRobot();
        Serial.println(F("LINE FOLLOW OFF"));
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

    // ULTRASONIC SENSOR TEST (front sensor reads straight ahead)
    else if (command == 'u') {
      setServo(servoCenter);

      float front = readFrontSafe();
      delay(10);
      float right = readRightFiltered();

      Serial.print(F("FRONT: "));
      Serial.print(front);
      Serial.print(F(" cm   RIGHT: "));
      Serial.print(right);
      Serial.println(F(" cm"));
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
    objectDetectionStepServo();
  }
  else if (running && followLeftWall) {
    if (sideSensorOnLeft) leftWallFollowFixed();
    else                  leftWallFollowStep();
  }
  else if (running && followHardWall) {
    hardWallStep();
  }
}