#include <Arduino.h>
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
// The two UWB anchors are on the front wheel axle, so the angle is measured from the axle
const float BASELINE_M = 0.38; // Distance between the two anchors (CAD: about 0.38 m). MEASURE IT
const float ANCHOR_OFFSET = 0.0; // Anchor 1 minus anchor 2 with the shopper straight in front (m). Measure once with UwbTest (it prints cm: 3 cm -> 0.03)
const float DESIRED_DISTANCE = 1.20; // Desired distance to the shopper

const float LOST_DISTANCE = 5.0; // Consider to have lost the shopper when past this distance
const float TRACK = 0.40; // Distance between the two wheels
const float TURN_ANGLE = 25; // Angle to the shopper that triggers a turn

const float MIN_TURN_ANGLE = 10; // In turn(): if the average angle is smaller than this, do not turn (degrees)

// Maximum permitted time difference between the two UWB measurements
const uint32_t MAX_PAIR_MS = 250;

// Times (ms)
const uint32_t LOST_MS = 500; // No new position for this long: the shopper is lost
const uint32_t TURN_CONFIRM_MS = 500; // The angle must stay above TURN_ANGLE this long
const uint32_t ENC_READ_TIME = 50; // Read the encoders and update the motor PID every 50 ms
const uint32_t PING_MS = 50; // One ultrasonic ping every 50 ms, so the sensors do not hear each other's echoes

// Wheel speeds (rpm). 100 rpm = 0.34 m/s with our 65 mm wheels
const float MAX_SPEED = 180; // Top speed (about 0.6 m/s)
const int TURN_PWM = 100; // PWM (not rpm) while turning on the spot. Must be well above the PWM where the wheels start to turn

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
int sensorIndex = 0; // Which sensor to ping next (0, 1, or 2)
uint32_t lastPingTime = 0; // When the last ping was sent (ms)
bool obstacle = false;

Encoder encL(ENCLA, ENCLB); // left motor encoder
Encoder encR(ENCRA, ENCRB);  // right motor encoder

// Encoder counts at the last motor PID step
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
float smoothD1 = 0;
float smoothD2 = 0;
bool newPosition = false; // A new position is available
uint32_t lastPositionTime = 0; // When the last position was calculated

// =================================================
// PID (distance, motor A speed, motor B speed)
// =================================================

float distanceToTarget;
float angleToTarget;
float targetSpeed; // Wanted wheel speed (rpm)
float KP = 200; // Wheel speed (rpm) per metre the shopper is too far

uint32_t lastSmallAngleTime = 0; // Last time the shopper was within TURN_ANGLE (ms)

float desiredMotorSpeedL;
float desiredMotorSpeedR;
float KP_MOTOR = 1.0;
float KI_MOTOR = 0.1;
float errorSumL = 0;
float errorSumR = 0;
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
  // When reading a packet, wait at most 20 ms for the rest of it
  Serial2.setTimeout(20);
  Serial3.setTimeout(20);

  // Set motor driver pins to outputs
  pinMode(ENL, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Make sure motors start as turned off
  brake();

  // Set ultrasonic TRIG pins as OUTPUT (starting LOW) and ECHO pins as INPUT
  for (int i = 0; i < 3; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }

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

  // Cascade (inner) motor PID: every ENC_READ_TIME, drives each wheel at its wanted speed
  motorPid();
}

// =================================================
// PID FUNCTIONS
// =================================================

/*
  void pid()
    Outer loop (P control): the further the shopper, the faster the wheels.
    Never backwards, never faster than MAX_SPEED. Closer than DESIRED_DISTANCE: 0 (stop).
*/
void pid() {
  float error = distanceToTarget - DESIRED_DISTANCE; // How much too far the shopper is (m)
  targetSpeed = constrain(KP * error, 0, MAX_SPEED);
}

// =================================================
// UWB RELATED FUNCTIONS
// =================================================

/*
  void readAnchors()
    Reads one complete packet (one line, ex: P,0000,125cm) from each anchor
    that has data, and gives it to processPacket() to decode.
*/
void readAnchors() {

  char packet[24]; // One packet is about 14 characters. This text only exists while the function runs

  // Anchor 1 (left), on Serial2: read up to the end of the line
  if (Serial2.available() > 0) {
    int length = Serial2.readBytesUntil('\n', packet, sizeof(packet) - 1);
    packet[length] = '\0'; // Mark the end of the text
    processPacket(packet, 1);
  }

  // Anchor 2 (right), on Serial3: the same
  if (Serial3.available() > 0) {
    int length = Serial3.readBytesUntil('\n', packet, sizeof(packet) - 1);
    packet[length] = '\0';
    processPacket(packet, 2);
  }
}

/*
  void processPacket()
    Decodes the received (measured) data and stores the measurements.
    anchorNumber: 1 = anchor 1 (left), 2 = anchor 2 (right).
*/
void processPacket(char* packet, int anchorNumber) {

  // A distance packet starts with P (P,0000,125cm). Other lines are ignored
  if (packet[0] != 'P') {
    return;
  }

  // The distance comes after the second comma
  char* comma = strchr(packet, ','); // First comma
  if (comma != NULL) {
    comma = strchr(comma + 1, ','); // Second comma
  }
  if (comma == NULL) {
    return;
  }

  // atoi reads the number and stops at the first letter: "125cm" gives 125
  int distanceCM = atoi(comma + 1);

  if (distanceCM <= 0 || distanceCM > 10000) {
    return;
  }

  // If the packet comes from anchor 1
  if (anchorNumber == 1) {
    anchor1.distance = distanceCM / 100.0;
    anchor1.timestamp = millis();
    newAnchor1 = true; // Let the program know a new measurement is available
  }

  // If the packet comes from anchor 2
  else {
    anchor2.distance = distanceCM / 100.0;
    anchor2.timestamp = millis();
    newAnchor2 = true;
  }
}

/*
  void synchronizeMeasurements()
    When both anchors have a new measurement, uses them only if they arrived
    less than MAX_PAIR_MS apart (so they belong together).
*/
void synchronizeMeasurements() {

  // Wait until both anchors have a new measurement
  if (!newAnchor1 || !newAnchor2) {
    return;
  }

  // Mark them as used
  newAnchor1 = false;
  newAnchor2 = false;

  // Time difference between the two measurements (always positive)
  uint32_t difference;
  if (anchor1.timestamp > anchor2.timestamp) {
    difference = anchor1.timestamp - anchor2.timestamp;
  }
  else {
    difference = anchor2.timestamp - anchor1.timestamp;
  }

  // Too far apart in time: they do not belong together, wait for the next ones
  if (difference <= MAX_PAIR_MS) {
    calculatePosition();
  }
}

/*
  void calculatePosition()
    Calculates the position from the measurements.
    x = sideways (+ = right), y = forward, from the middle of the two anchors.
*/
void calculatePosition() {

  float d1 = anchor1.distance - ANCHOR_OFFSET; // Corrected by the offset between the anchors
  float d2 = anchor2.distance;

  // Reject geometrically inconsistent measurements: the two distances cannot differ by more
  // than the distance between the anchors (+ 40 cm for the noise). If they do, one is wrong
  if (abs(d1 - d2) > BASELINE_M + 0.40) {
    Serial.println(F("INVALID_GEOMETRY"));
    return;
  }

  // Smoothing: move 30 % toward the new distances (less noise)
  if (smoothD1 == 0) {
    // First measurement (or first after a turn): start from it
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
  // Angle: the anchors are on the wheel axle, and the cart turns around the axle
  angleToTarget = atan2(x, y);

  // Let the program know a new position is available
  lastPositionTime = millis();
  newPosition = true;

  // Show the position on the Serial Monitor (for testing). F() keeps the text in flash, not in RAM
  Serial.print(F("distance (m): "));
  Serial.print(distanceToTarget);
  Serial.print(F("   angle (deg): "));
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
    Every ENC_READ_TIME (50 ms): measures the speed of each wheel with the encoders
    and corrects its PWM, so both wheels turn at their wanted speed (no drift).
    The wanted speed in rpm is also the first guess of the PWM: our motor turns about
    265 rpm at PWM 255, so 1 rpm is about 1 PWM. The PI corrects the rest.
*/
void motorPid() {

  // Only every ENC_READ_TIME: the PID numbers are made for this step
  unsigned long currentTime = millis();
  if (currentTime - lastSampleTime < ENC_READ_TIME) {
    return;
  }
  float dt = (currentTime - lastSampleTime) / 1000.0; // Time since the last step (s), about 0.05
  lastSampleTime = currentTime;

  // 1. Measured wheel speeds (rpm), from the encoder counts since the last step
  long countL = encL.read();
  long countR = encR.read();
  float currentMotorSpeedL = ((countL - lastCountL) / CPR) * (60.0 / dt);
  float currentMotorSpeedR = ((countR - lastCountR) / CPR) * (60.0 / dt);
  lastCountL = countL;
  lastCountR = countR;

  // 2. PI: error = wanted - measured speed. The sum of the errors (I part) is limited
  float errorL = desiredMotorSpeedL - currentMotorSpeedL;
  float errorR = desiredMotorSpeedR - currentMotorSpeedR;
  errorSumL = constrain(errorSumL + errorL, -SUM_LIMIT_MOTORS, SUM_LIMIT_MOTORS);
  errorSumR = constrain(errorSumR + errorR, -SUM_LIMIT_MOTORS, SUM_LIMIT_MOTORS);

  // 3. PWM = first guess (wanted rpm) + PI correction
  int speedL = constrain(desiredMotorSpeedL + KP_MOTOR * errorL + KI_MOTOR * errorSumL, 0, 255);
  int speedR = constrain(desiredMotorSpeedR + KP_MOTOR * errorR + KI_MOTOR * errorSumR, 0, 255);

  // Wanted speed 0 = brake, and forget the sum
  if (desiredMotorSpeedL == 0) {
    speedL = 0;
    errorSumL = 0;
  }
  if (desiredMotorSpeedR == 0) {
    speedR = 0;
    errorSumR = 0;
  }

  setMotor(ENL, IN1, IN2, speedL);
  setMotor(ENR, IN3, IN4, speedR);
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

  // Remember the last time the shopper was (almost) in front
  if (abs(angleToTarget) < radians(TURN_ANGLE)) {
    lastSmallAngleTime = millis();
  }

  // Shopper more than TURN_ANGLE to the side for TURN_CONFIRM_MS: turn
  // (this check must be outside the if above, otherwise it is never true)
  if (millis() - lastSmallAngleTime > TURN_CONFIRM_MS) {
    turn();
    lastSmallAngleTime = millis();
    return;
  }

  // No turns, stops etc: straight ahead at targetSpeed (motorPid() drives the motors)
  desiredMotorSpeedL = targetSpeed;
  desiredMotorSpeedR = targetSpeed;
}

/*
  void turn()
    1. Stop and stand still 1.7 s: 0.7 s to stop rolling, then 1 s to average the angle
       (one UWB angle can be 10 degrees off, the average of about 10 is much better)
    2. Turn on the spot by that average angle, counting the left encoder
    3. Stop
*/
void turn() {

  // 1. Stop, and average the angle during the last second
  brake();
  float sum = 0;
  int n = 0;
  unsigned long stopTime = millis();

  while (millis() - stopTime < 1700) {
    readAnchors();
    synchronizeMeasurements();

    if (newPosition) {
      newPosition = false;

      if (millis() - stopTime > 700) {
        sum = sum + angleToTarget;
        n = n + 1;
      }
    }
  }

  // No UWB data, or the shopper is almost in front after all: no turn
  if (n == 0) {
    return;
  }
  float angle = sum / n;
  if (abs(angle) < radians(MIN_TURN_ANGLE)) {
    return;
  }
  Serial.print(F("Turn (deg): "));
  Serial.println(degrees(angle));

  // 2. Turn on the spot: one wheel forward, the other backward. Each wheel rolls
  //    an arc of angle x TRACK / 2, which is this many encoder counts:
  long countsToTurn = abs(angle) * TRACK / 2 / WHEEL_CIRCUMFERENCE * CPR;

  // Shopper on the right: turn right
  if (angle > 0) {
    setMotor(ENL, IN1, IN2, TURN_PWM);
    setMotor(ENR, IN3, IN4, -TURN_PWM);
  }
  // Shopper on the left: turn left
  else {
    setMotor(ENL, IN1, IN2, -TURN_PWM);
    setMotor(ENR, IN3, IN4, TURN_PWM);
  }

  long startCount = encL.read();
  unsigned long turnStartTime = millis();

  while (abs(encL.read() - startCount) < countsToTurn && millis() - turnStartTime < 4000) {

    // Keep reading the UWB, otherwise its serial buffers overflow and give old data
    readAnchors();
    synchronizeMeasurements();

    // Brake and abort turn if an obstacle appears mid-turn
    obstacle = checkObstacle();
    if (obstacle) {
      break;
    }
  }

  // 3. Stop. Start the UWB smoothing again: the old values were measured in the old direction
  brake();
  smoothD1 = 0;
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
  bool checkObstacle()
    Pings ONE sensor every PING_MS = 50 ms (0 -> 1 -> 2 -> 0). The 50 ms wait lets the
    echo of the last ping die out, so a sensor does not hear another sensor's echo.
    Returns true if ANY of the 3 sensors currently sees an object <= 30 cm.
*/
bool checkObstacle() {
  // Not yet time for the next ping: keep the last answer
  if (millis() - lastPingTime < PING_MS) {
    return obstacle;
  }
  lastPingTime = millis();

  // Ping one sensor, then move on to the next sensor for the next ping
  sensorDistCM[sensorIndex] = getDistanceCM(TRIG_PINS[sensorIndex], ECHO_PINS[sensorIndex]);
  sensorIndex = (sensorIndex + 1) % 3;

  // Check if any of the 3 sensors is currently seeing an obstacle within 30 cm
  for (int i = 0; i < 3; i++) {
    // Ignore readings <= 2 cm (below HC-SR04 minimum range / noise)
    if (sensorDistCM[i] > 2.0 && sensorDistCM[i] <= STOP_DISTANCE_CM) {
      Serial.print(F("STOP! Sensor "));
      Serial.print(i);
      Serial.print(F(" at (cm): "));
      Serial.println(sensorDistCM[i]);
      return true;
    }
  }
  return false;
}
