#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <Encoder.h>

// RPM = 265
// GEARBOX RATIO 19:1 (RATIO = 19)
// PPR = 11
// XQUAD = 4 (quadrature decoding)
// CPR = PPR x RATIO x XQUAD

const float CPR = 11*19*4;
const float WHEEL_CIRCUMFERENCE = PI * 0.065; // 65 mm wheels (m)

// =================================================
// CONFIGURATION
// =================================================

const uint32_t BAUD_RATE = 115200;

// Distances (m) and angles
const float BASELINE_M = 0.30;
const float DESIRED_DISTANCE = 1.20; // Desired distance to the shopper

const float LOST_DISTANCE = 5.0; // Consider to have lost the shopper when past this distance
const float TO_AXLE = 0.35; // UWB anchors-wheel axle distance
const float TRACK = 0.40; // Distance between the two wheels
const float TURN_ANGLE = 25; // Angle to the shopper that triggers a turn

const float MIN_TURN_ANGLE = 10; // Measured angle smaller than this: no turn (degrees) ???-----------------

// Maximum permitted time difference between the two UWB measurements
const uint32_t MAX_PAIR_MS = 250;

// Times (ms)
const uint32_t LOST_MS = 500; // No new position for this long: the shopper is lost
const uint32_t TURN_CONFIRM_MS = 500; // The angle must stay above TURN_ANGLE this long
const long ENC_READ_TIME = 1000;

// Wheel speeds (rpm). 100 rpm = 0.34 m/s with our 65 mm wheels
const float MAX_SPEED = 180; // Top speed (about 0.6 m/s)
const float TURN_SPEED = 45; // Wheel speed while turning on the spot

// UWB smoothing: take 30 % of each change (less noise) filtering
const float SMOOTHING = 0.3;

// Anchor 1 = left anchor, on Serial2 (its TXD -> pin 17)
// Anchor 2 = right anchor, on Serial3 (its TXD -> pin 15)
// Serial1 is not used: its pin 18 is the right encoder

// Motor L driver pins
const int ENL = 9; // To control speed
const int IN1 = 8; // To control direction
const int IN2 = 7; // To control direction

// Motor L encoder pins
const int ENCLA = 2;
const int ENCLB= 22;

// Motor R driver pins
const int ENR = 3;
const int IN3 = 5;
const int IN4 = 4;

// Motor R encoder pins
const int ENCRA = 18;
const int ENCRB = 23;

// 3x HC-SR04 ultrasonic sensors (VCC -> 5 V, GND -> GND)
// Left: TRIG 24 / ECHO 25 | Center: TRIG 26 / ECHO 27 | Right: TRIG 28 / ECHO 29
const int TRIG_PINS[3] = {24, 26, 28};
const int ECHO_PINS[3] = {25, 27, 29};
const float STOP_DISTANCE_CM = 30.0; // Stop if any sensor reads <= 30 cm
float sensorDistCM[3] = {999.0, 999.0, 999.0}; // Latest reading for each sensor (999 = clear)
int sensorIndex = 0; // Which sensor to read on this loop (0, 1, or 2)
bool obstacle = false;

Encoder encL(ENCLA, ENCLB); // left motor encoder
Encoder encR(ENCRA, ENCRB);  // right motor encoder

// Encoder counts
long countL = 0;
long countR = 0;
long lastCountL = 0;
long lastCountR = 0;

// =================================================
// MEASUREMENT STRUCTURE
// =================================================

// Create an "object" to store info related to measurements
struct Measurement {
  float distance;
  uint32_t timestamp;
};

// Initialization of anchor measurements
Measurement anchor1 = {0, 0};
Measurement anchor2 = {0, 0};

// New measurement flags (used to know if newer measurements are available, as these are more relevant)
bool newAnchor1 = false;
bool newAnchor2 = false;

// Position of the shopper
float offset = 0; // Calibration offset
float smoothD1 = 0;
float smoothD2 = 0;
bool newPosition = false; // A new position is available
uint32_t lastPositionTime = 0; // When the last position was calculated

// =================================================
// SERIAL BUFFERS
// =================================================

// Char lists to store the packets received (one per anchor)
char leftBuffer[100];
uint8_t leftIndex = 0;
char rightBuffer[100];
uint8_t rightIndex = 0;

// =================================================
// PID (distance, motor A speed, motor B speed)
// =================================================

float pidValue; // Correction to apply
float error; // Error (m): how much too far the shopper is
float distanceToTarget;
float angleToTarget;
float targetSpeed; // Wanted wheel speed (rpm)
float KP = 100; 
float KI = 1;
float KD = 0;
float errorSum = 0; // Sum of the errors (for the I part)
float lastError = 0; // Previous error (for the D part)
const float SUM_LIMIT = 20; // Limit of errorSum

uint32_t lastSmallAngleTime = 0; // Last time the shopper was within TURN_ANGLE (ms)

float pidValueL;
float pidValueR;
float errorL;
float errorR;
int speedL;
int speedR;
float desiredMotorSpeedL;
float currentMotorSpeedL;
float currentMotorSpeedR;
float desiredMotorSpeedR;
float KP_L = 1.0;
float KI_L = 0.1;
float KD_L = 0;
float KP_R = 1.0;
float KI_R = 0.1;
float KD_R = 0;
float errorSumL = 0;
float errorSumR = 0;
float lastErrorL = 0;
float lastErrorR = 0;
const float SUM_LIMIT_MOTORS = 900; // Limit of errorSumL/R: the I part adds at most 0.1 x 900 = 90 PWM

unsigned long lastSampleTime = 0;

// =================================================
// SETUP
// =================================================

void setup() {

  // Start communication with the computer (USB)
  Serial.begin(115200);
  // Start communication with the anchor 1 - left anchor (UWB)
  Serial2.begin(BAUD_RATE);
  // Start communication with the anchor 2 - right anchor (UWB)
  Serial3.begin(BAUD_RATE);

  // Set motor driver pins to outputs
  pinMode(ENL, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Make sure motors start as turned off
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  // Set ultrasonic TRIG pins as OUTPUT (starting LOW) and ECHO pins as INPUT
  for (int i = 0; i < 3; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }

  delay(500);

  // Calibration (5 s): the shopper stands still, straight in front of the cart,
  // so both anchors should read the same distance. Their average difference is
  // an error of the modules (offset), removed from every later measurement.
  float sum = 0;
  int n = 0;
  unsigned long start = millis();
  while (millis() - start < 5000) {
    readAnchors();
    synchronizeMeasurements();
    if (newPosition) {
      newPosition = false;
      sum = sum + (anchor1.distance - anchor2.distance);
      n = n + 1;
    }
  }
  if (n > 0) {
    offset = sum / n;
  }
  Serial.print("Calibration offset (m): ");
  Serial.println(offset);

  // More than 10 cm means the shopper was not straight in front: do not use it
  if (abs(offset) > 0.10) {
    offset = 0;
    Serial.println("Offset too big, not used");
  }
  smoothD1 = 0; // Start the smoothing again, now with the offset

  // No turning right at the start
  lastSmallAngleTime = millis();
}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  // Read UWB sensors and sync measurements
  readAnchors();
  synchronizeMeasurements();

  // Main (outer) PID : get the target speed from the UWB measured distance
  pid();

  // "move" function containing turning  and obstacle logic and updates to motor speeds after the pid
  move();

  // Cascade (inner) motor PID (will only do something if there was no turn, because we break after the turn)
  motorPid();
}

// =================================================
// PID FUNCTIONS
// =================================================

/*
  void pid()
    Calls all PID functions.
*/
void pid() {
  updatePidValues();
  updateTargetSpeed();
}

/*
  void updateTargetSpeed()
    Applies PID correction to the target speed.
*/
void updateTargetSpeed() {
  if (distanceToTarget < DESIRED_DISTANCE) {
    targetSpeed = 0;
    errorSum = 0;
  }
  else {
    targetSpeed = constrain(pidValue, 0, MAX_SPEED);  
  }
    targetSpeed = constrain(pidValue, 0, MAX_SPEED);
}

/*
  void updatePidValues()
    Updates PID related variables.
*/
void updatePidValues() {
    // Current error
    error = distanceToTarget - DESIRED_DISTANCE;

    // Update the sum of errors (I part), within its limits
    errorSum = constrain(errorSum + error, -SUM_LIMIT, SUM_LIMIT);

    // Update pidValue
    pidValue = (KP * error) + (KI * errorSum) + (KD * (error - lastError));
    lastError = error;
}

// =================================================
// UWB RELATED FUNCTIONS
// =================================================

/*
  void readAnchors()
    Reads incoming data (measurements) from both anchors and stores them.
    When a packet is complete call processPacket() to decode the data.
*/
void readAnchors() {

  // Anchor 1 (left), on Serial2
  while (Serial2.available() > 0) {

    // Get the data packet from the UWB by receiving it charachter by charachter in the loop, ex: P,0000,125cm
    char c = Serial2.read();

    // If end of line charachter, the packet is completely received, add '\0' to the string to signal its end, and process it
    if (c == '\n') {

      leftBuffer[leftIndex] = '\0';

      processPacket(leftBuffer, 1);

      leftIndex = 0;
    }

    // Add all other charachters to the string, except the carriage return '\r'
    else if (c != '\r') {

      if (leftIndex < sizeof(leftBuffer) - 1) {
        leftBuffer[leftIndex] = c;
        leftIndex++;
      }
      else {
        leftIndex = 0;
      }
    }
  }

  // Anchor 2 (right), on Serial3: the same
  while (Serial3.available() > 0) {

    char c = Serial3.read();

    if (c == '\n') {

      rightBuffer[rightIndex] = '\0';

      processPacket(rightBuffer, 2);

      rightIndex = 0;
    }

    else if (c != '\r') {

      if (rightIndex < sizeof(rightBuffer) - 1) {
        rightBuffer[rightIndex] = c;
        rightIndex++;
      }
      else {
        rightIndex = 0;
      }
    }
  }
}

/*
  void processPacket()
    Decodes the received (measured) data and stores the measurements.
    anchorNumber: 1 = anchor 1 (left), 2 = anchor 2 (right).
*/
void processPacket(char* packet, int anchorNumber) {

  char slotText[8];
  char address[8];

  int distanceCM; // Whole cm: the Mega's sscanf cannot read decimals (%f)

  // Get the values from the packet data string
  int fields = sscanf(
    packet,
    "%7[^,],%7[^,],%dcm",
    slotText,
    address,
    &distanceCM
  );

  // Verify that we got 3 informations from the packet, as expected
  if (fields != 3) {
    return;
  }

  // A distance packet has a P in its first part (P,0000,125cm)
  char* p = strchr(slotText, 'P');

  if (p == NULL) {
    return;
  }

  // L means the responder is in sleep mode
  if (slotText[0] == 'L') {
    return;
  }

  if (distanceCM <= 0 || distanceCM > 10000) {
    return;
  }

  float distanceM = distanceCM / 100.0;

  // Time at which the data is succesfully retrieved
  uint32_t now = millis();

  // If the packet comes from anchor 1
  if (anchorNumber == 1) {

    anchor1.distance = distanceM;
    anchor1.timestamp = now;

    // Let the program know a new measurement is available
    newAnchor1 = true;
  }

  // If the packet comes from anchor 2
  else {

    anchor2.distance = distanceM;
    anchor2.timestamp = now;

    // Let the program know a new measurement is available
    newAnchor2 = true;
  }
}

/*
  void synchronizeMeasurements()
    Makes sure measurements from both slave anchors are only used if they are the newest available and correctly synced.
*/
void synchronizeMeasurements() {

  // If we have some new measurements to verify
  if (!newAnchor1 || !newAnchor2) {
    return;
  }

  // Time difference between the two measurements (always positive)
  // Warning: millis() overflows and wraps around after 50 days, the code could handle that too
  uint32_t difference;
  if (anchor1.timestamp > anchor2.timestamp) {
    difference = anchor1.timestamp - anchor2.timestamp;
  }
  else {
    difference = anchor2.timestamp - anchor1.timestamp;
  }

  // Reject measurements that are too far apart in time
  if (difference > MAX_PAIR_MS) {

    // Discard the oldest one of the two
    if (anchor1.timestamp > anchor2.timestamp) {

      newAnchor2 = false;
    }
    else {

      newAnchor1 = false;
    }

    return;
  }

  // If we made it this far, measurements are valid: use them and mark them as used
  newAnchor1 = false;
  newAnchor2 = false;
  calculatePosition();
}

/*
  void calculatePosition()
    Calculates the position from the measurements.
    x = sideways (+ = right), y = forward, from the middle of the two anchors.
*/
void calculatePosition() {

  float d1 = anchor1.distance - offset; // Corrected by the calibration
  float d2 = anchor2.distance;

  // Reject geometrically inconsistent measurements: the two distances cannot differ
  // by more than the 30 cm between the anchors. More than 70 cm (30 cm + 40 cm of noise): one is wrong
  if (abs(d1 - d2) > BASELINE_M + 0.40) {
    Serial.println("INVALID_GEOMETRY");
    return;
  }

  // Smoothing: move 30 % toward the new distances (less noise)
  if (smoothD1 == 0) {
    // First measurement: start from it
    smoothD1 = d1;
    smoothD2 = d2;
  }
  smoothD1 = smoothD1 + SMOOTHING * (d1 - smoothD1);
  smoothD2 = smoothD2 + SMOOTHING * (d2 - smoothD2);
  d1 = smoothD1;
  d2 = smoothD2;

  float b = BASELINE_M;
  float x = (d1*d1 - d2*d2) / (2.0 * b);
  float ySquared = d1*d1 - (x + b/2.0)*(x + b/2.0);

  // Small negative values can arise from noise (shopper almost exactly to the side)
  if (ySquared < 0) {
    ySquared = 0;
  }

  float y = sqrt(ySquared);

  // Distance: the average of the two distances
  distanceToTarget = (d1 + d2) / 2;
  // Angle: seen from the wheel axle, because the cart turns around the axle
  angleToTarget = atan2(x, y + TO_AXLE);

  // Let the program know a new position is available
  lastPositionTime = millis();
  newPosition = true;

  // Show the position on the Serial Monitor (for testing)
  Serial.print("distance (m): ");
  Serial.print(distanceToTarget);
  Serial.print("   angle (deg): ");
  Serial.println(degrees(angleToTarget));
}

// =================================================
// MOTOR RELATED FUNCTIONS
// =================================================

/*
  void setMotor()
    Drives one motor: pwm from -255 (full backward) to 255 (full forward), 0 = brake.
    IN1/IN2 set the direction, EN the speed.
*/
void setMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  
  // Forward
  if (pwm > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(en, pwm);
  }

  // Backward
  else if (pwm < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(en, -pwm);
  }

  // Brake: both direction pins LOW, speed pin fully on
  else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(en, 255);
  }
}

/*
  void motorPid()
    Calls all motor PID functions
*/
void motorPid() {
  readMotorEncoders();
  updateMotorPidValues();
  stabilizeMotors();
}

void readMotorEncoders() {

  unsigned long currentTime = micros();

  // Read the encoders only every ENC_READ_TIME
  if (currentTime - lastSampleTime >= ENC_READ_TIME) {

    countL = encL.read();
    countR = encR.read();

    float dt = (currentTime - lastSampleTime) / 1000000.0;

    currentMotorSpeedL = ((countL - lastCountL) / (float)CPR) * (60.0 / dt);

    currentMotorSpeedR = ((countR - lastCountR) / (float)CPR) * (60.0 / dt);

    lastCountL = countL;
    lastCountR = countR;

    lastSampleTime = currentTime;
  }
}

/*
  void stabilizeMotors()
    Applies PID correction to motor speeds (PWM voltages) and sends them to the motors.
    The wanted speed in rpm is also the first guess of the PWM: our motor turns about
    265 rpm at PWM 255, so 1 rpm is about 1 PWM. The PID corrects the rest.
*/
void stabilizeMotors() {
  speedL = constrain(pidValueL, 0, 255);
  speedR = constrain(pidValueR, 0, 255);

  // Wanted speed 0 = brake
  if (desiredMotorSpeedL == 0) {
    speedL = 0;
  }
  if (desiredMotorSpeedR == 0) {
    speedR = 0;
  }
  
  // Apply PID
  setMotor(ENL, IN1, IN2, speedL);
  setMotor(ENR, IN3, IN4, speedR);
}

/*
  void updateMotorPidValues()
    Updates PID related variables for the motors.
*/
void updateMotorPidValues() {
    // Current error
    errorL = desiredMotorSpeedL - currentMotorSpeedL;
    errorR = desiredMotorSpeedR - currentMotorSpeedR;

    // Update the sum of errors (I part), within its limits
    errorSumL = constrain(errorSumL + errorL, -SUM_LIMIT_MOTORS, SUM_LIMIT_MOTORS);
    errorSumR = constrain(errorSumR + errorR, -SUM_LIMIT_MOTORS, SUM_LIMIT_MOTORS);

    // Wanted speed 0 = brake: forget the sum
    if (desiredMotorSpeedL == 0) {
      errorSumL = 0;
    }
    if (desiredMotorSpeedR == 0) {
      errorSumR = 0;
    }

    // Update pidValue
    pidValueL = (KP_L * errorL) + (KI_L * errorSumL) + (KD_L * (errorL - lastErrorL));
    pidValueR = (KP_R * errorR) + (KI_R * errorSumR) + (KD_R * (errorR - lastErrorR));
    lastErrorL = errorL;
    lastErrorR = errorR;
}

// =================================================
// MOVING AND TURNING
// =================================================

void brake() {
    desiredMotorSpeedL = 0;
    desiredMotorSpeedR = 0;
    setMotor(ENL, IN1, IN2, 0);
    setMotor(ENR, IN3, IN4, 0);
}
/*
  void move()
    Turning logic and updates to motor speeds after the pid.
*/
void move() {
  obstacle = checkObstacle();
  // Emergency stop: if any sensor sees an object within 30 cm, brake and wait
  if (obstacle) {
    brake();
    return;
  }

  // Shopper lost (no new position for LOST_MS, or too far away): brake and wait
  if (millis() - lastPositionTime > LOST_MS || distanceToTarget > LOST_DISTANCE) {
    brake();
    return;
  }

  // Shopper more than TURN_ANGLE to the side for TURN_CONFIRM_MS: turn
  if (abs(angleToTarget) < radians(TURN_ANGLE)) {
    lastSmallAngleTime = millis();

    if (millis() - lastSmallAngleTime > TURN_CONFIRM_MS) {
      turn();
      lastSmallAngleTime = millis();
      return;
    }
  }

  // No turns, stops etc: straight ahead at targetSpeed
  desiredMotorSpeedL = targetSpeed;
  desiredMotorSpeedR = targetSpeed;
  setMotor(ENL, IN1, IN2, desiredMotorSpeedL);
  setMotor(ENR, IN3, IN4, desiredMotorSpeedR);
}

/*
  void turn()
*/
void turn() {
  brake();
  long countsToTurn = abs(angleToTarget) * TRACK / 2 / WHEEL_CIRCUMFERENCE * CPR;
  
  // Shopper on the right: turn right
  if (angleToTarget > 0) {
    setMotor(ENL, IN1, IN2, TURN_SPEED);
    setMotor(ENR, IN3, IN4, -TURN_SPEED);
  }
  // Shopper on the left: turn left
  else {
    setMotor(ENL, IN1, IN2, -TURN_SPEED);
    setMotor(ENR, IN3, IN4, TURN_SPEED);
  }

  long startCount = encL.read();
  long turnStartTime = millis();

  while (abs(encL.read() - startCount) < countsToTurn && millis() - turnStartTime < 4000) {
    obstacle = checkObstacle();

    // Brake and abort turn if an obstacle appears mid-turn
    if (obstacle) {
      brake();
      return;

    // A PID might be added here if needed to make sure TURN_SPEED happens in practice
    }
  }

  brake();
}

// =================================================
// ULTRASONIC FUNCTIONS
// =================================================

/*
  float getDistanceCM()
    Triggers one HC-SR04 sensor and converts echo time-of-flight (us) to cm.
*/
float getDistanceCM(int trigPin, int echoPin) {
  // Send a 10 microsecond trigger pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Measure echo time-of-flight in microseconds (4000 us timeout = ~68 cm max)
  unsigned long duration = pulseIn(echoPin, HIGH, 4000);
  if (duration == 0) {
    return 999.0; // Timeout: nothing close
  }

  // Convert time-of-flight to cm (speed of sound = 0.0343 cm/us, /2 for round trip)
  return (duration * 0.0343) / 2.0;
}

/*
  bool checkObstaclet()
    Reads ONE sensor per 50 ms loop (0 -> 1 -> 2 -> 0) so the 50 ms loop wait
    separates each ping and prevents sensors from hearing each other's echoes.
    Returns true if ANY of the 3 sensors currently sees an object <= 30 cm.
*/
bool checkObstacle() {
  // Update one sensor this loop, then move on to the next sensor for the next loop
  sensorDistCM[sensorIndex] = getDistanceCM(TRIG_PINS[sensorIndex], ECHO_PINS[sensorIndex]);
  sensorIndex = (sensorIndex + 1) % 3;

  // Check if any of the 3 sensors is currently seeing an obstacle within 30 cm
  for (int i = 0; i < 3; i++) {
    // Ignore readings <= 2 cm (below HC-SR04 minimum range / noise)
    if (sensorDistCM[i] > 2.0 && sensorDistCM[i] <= STOP_DISTANCE_CM) {
      Serial.print("STOP! Sensor ");
      Serial.print(i);
      Serial.print(" at (cm): ");
      Serial.println(sensorDistCM[i]);
      return true;
    }
  }
  return false;
}
