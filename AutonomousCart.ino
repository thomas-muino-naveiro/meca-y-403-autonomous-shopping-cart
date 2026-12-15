#include <Arduino.h>
#include <Encoder.h>
#include <SimpleKalmanFilter.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// Char lists to store the packets received (one per anchor)
char leftBuffer[100];
uint8_t leftIndex = 0;
char rightBuffer[100];
uint8_t rightIndex = 0;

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
const float BASELINE_M = 0.40; // Distance between the two anchors (CAD: about 0.38 m). MEASURE IT
const float ANCHOR_OFFSET = 0.25; // Anchor 1 minus anchor 2 with the shopper straight in front (m). Measure once with UwbTest (it prints cm: 3 cm -> 0.03)
const float DESIRED_DISTANCE = 1.0; // Desired distance to the shopper

const float LOST_DISTANCE = 5.0; // Consider to have lost the shopper when past this distance
const float TRACK = 0.40; // Distance between the two wheels
const float TURN_ANGLE = 25; // Angle to the shopper that triggers a turn

// Maximum permitted time difference between the two UWB measurements
const unsigned long MAX_PAIR_MS = 250;

// Times (ms)
const unsigned long LOST_MS = 500; // No new position for this long: the shopper is lost
const unsigned long TURN_CONFIRM_MS = 500; // The angle must stay above TURN_ANGLE this long
const unsigned long ENC_READ_TIME = 10; // Encoder reading + motor PID step (ms). Can be tried from 1 to 50: see which works best
const unsigned long PING_MS = 50; // One ultrasonic ping every 50 ms, so the sensors do not hear each other's echoes

// Wheel speeds (rpm). 100 rpm = 0.34 m/s with our 65 mm wheels
const float MAX_SPEED = 200; // Top speed (about 0.6 m/s)
const float TURN_SPEED = 50; // Wheel speed (rpm, not PWM) while turning on the spot: motorPid() keeps this speed, whatever the battery, load or floor

// Anchor 1 = left anchor, on Serial2 (its TXD -> pin 17)
// Anchor 2 = right anchor, on Serial3 (its TXD -> pin 15)
// Serial1 is not used: its pin 18 is the right encoder

// Motor L driver pins (A)
const int ENL = 5; // To control speed
const int IN1 = 6; // To control direction
const int IN2 = 7; // To control direction

// Motor L encoder pins
const int ENCLA = 2; // both inverted in reality
const int ENCLB= 22; 

// Motor R driver pins (B)
const int ENR = 10;
const int IN4 = 8; // inverse in3 et 4 in reality
const int IN3 = 9;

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
unsigned long lastPingTime = 0; // When the last ping was sent (ms)
bool obstacle = false;

Encoder encL(ENCLA, ENCLB); // left motor encoder
Encoder encR(ENCRA, ENCRB);  // right motor encoder

// Encoder counts at the last motor PID step
long lastCountL = 0;
long lastCountR = 0;

// Tag-lost alert (LED + buzzer)  #new
const int PIN_ALERT_LED = 31;
const int PIN_BUZZER = 30;
const unsigned long ALERT_BLINK_MS = 300;    // Blink / beep speed
unsigned long lastAlertToggle = 0;
bool alertState = false;

// =================================================
// UWB MEASUREMENTS
// =================================================

// Create an "object" to store info related to measurements
struct Measurement {
  float distance;
  unsigned long timestamp;
};

// Initialization of anchor measurements
Measurement anchor1 = {0, 0};
Measurement anchor2 = {0, 0};

// Kalman Filter
SimpleKalmanFilter filterAnchor1(0.30, 0.30, 0.15); // From 0.15 to 0.25 gave good results for the third parameter
SimpleKalmanFilter filterAnchor2(0.30, 0.30, 0.15);

// New measurement flags (used to know if newer measurements are available, as these are more relevant)
bool newAnchor1 = false;
bool newAnchor2 = false;

// Position of the shopper
unsigned long lastPositionTime = 0; // When the last position was calculated

// =================================================
// PID (distance, motor A speed, motor B speed)
// =================================================

float distanceToTarget;
float angleToTarget;
float targetSpeed; // Wanted wheel speed (rpm)
float KP = 200; // Wheel speed (rpm) per metre the shopper is too far

unsigned long lastSmallAngleTime = 0; // Last time the shopper was within TURN_ANGLE (ms)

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
  //Serial2.setTimeout(20);
  //Serial3.setTimeout(20);

  // Set motor driver pins to outputs
  pinMode(ENL, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Make sure motors start as turned off
  brake();

  // Turn on the buzzer and the led if it's too far #new
  pinMode(PIN_ALERT_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_ALERT_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  // Set ultrasonic TRIG pins as OUTPUT (starting LOW) and ECHO pins as INPUT
  for (int i = 0; i < 3; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }

  // No turning right at the start
  lastSmallAngleTime = millis();
  
  // Not lost right at the start (to avoid sound / lights from firing at start)
  lastPositionTime = millis();

}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  // Read UWB sensors and sync measurements
  readAnchors();
  synchronizeMeasurements();
  
  // Turn on the alerts if needed #new
  updateAlert();
  //Main (outer) PID : get the target speed from the UWB measured distance
  pid();

  //"move" function containing turning and obstacle logic, and updates to motor speeds after the pid
  move();

  // Cascade (inner) motor PID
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
// Detect if the sensors are disconnected and alert  #new
// =================================================

/*
  bool shopperLost()
    True when no new position for LOST_MS, or the shopper is further than LOST_DISTANCE.
    Used by move() (to brake) and updateAlert() (to beep), so both always agree.
*/
bool shopperLost() {
  return (millis() - lastPositionTime > LOST_MS) || (distanceToTarget > LOST_DISTANCE);
}

/*
  void updateAlert()
    Blinks the LED and beeps the buzzer while the tag is disconnected. No delay(), so it never blocks.
*/
void updateAlert() {
  if (shopperLost()) {
    if (millis() - lastAlertToggle >= ALERT_BLINK_MS) {
      lastAlertToggle = millis();
      alertState = !alertState;
      digitalWrite(PIN_ALERT_LED, alertState);
      digitalWrite(PIN_BUZZER, alertState);
    }
  }
  else {
    alertState = false;
    digitalWrite(PIN_ALERT_LED, LOW);
    digitalWrite(PIN_BUZZER, LOW);
  }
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
    char c = Serial2.read();

    if (c == '\n') {
      leftBuffer[leftIndex] = '\0';
      processPacket(leftBuffer, 1);
      leftIndex = 0;
    }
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

  // Anchor 2 (right), on Serial3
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

  // Verify that we got 3 pieces of information from the packet, as expected
  if (fields != 3) {
    return;
  }

  // A distance packet has a P in its first part (P,0000,125cm)
  if (strchr(slotText, 'P') == NULL) {
    return;
  }

  // L means the responder is in sleep mode
  if (slotText[0] == 'L') {
    return;
  }

  if (distanceCM <= 0 || distanceCM > 10000) {
    return;
  }

  float rawDistanceM = distanceCM / 100.0;
  unsigned long now = millis();

  // If the packet comes from anchor 1
  if (anchorNumber == 1) {
    anchor1.distance = filterAnchor1.updateEstimate(rawDistanceM);
    anchor1.timestamp = now;
    newAnchor1 = true;
  }
  // If the packet comes from anchor 2
  else {
    anchor2.distance = filterAnchor2.updateEstimate(rawDistanceM);
    anchor2.timestamp = now;
    newAnchor2 = true;
  }
}

/*
  void synchronizeMeasurements()
    When both anchors have a new measurement, uses them only if they arrived
    less than MAX_PAIR_MS apart, so that they are mutually coherent.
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
  unsigned long difference;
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
  angleToTarget = (180/M_PI)*atan2(x, y);
  // Let the program know a new position is available
  lastPositionTime = millis();

  // Show the position on the Serial Monitor
  Serial.print(F("distance (m): "));
  Serial.print(distanceToTarget);
  Serial.print(F("   angle (deg): "));
  Serial.println(angleToTarget);
  // Serial.print(F("d1 (m): "));
  // Serial.print(d1);
  // Serial.print(F("d2 (m): "));
  // Serial.println(d2);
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
    Measures and correct (every ENC_READ_TIME) the motor speeds to actually reach their desired speeds as given by void pid() (cascade pid controller).
*/
void motorPid() {

  // Only every ENC_READ_TIME. If the motors hum or shake with a short time, try a longer one or a smaller KI_MOTOR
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

  // 3. PWM = first guess (wanted rpm) + PI correction. Negative = backward (needed to turn on the spot)
  int speedL = constrain(desiredMotorSpeedL + KP_MOTOR * errorL + KI_MOTOR * errorSumL, -255, 255);
  int speedR = constrain(desiredMotorSpeedR + KP_MOTOR * errorR + KI_MOTOR * errorSumR, -255, 255);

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

/*
  void brake()
    Sets the current and desired motor speeds to 0, and forgets the integral PID error.
*/
void brake() {
    desiredMotorSpeedL = 0;
    desiredMotorSpeedR = 0;
    errorSumL = 0; // Forget the I part of the motor PID
    errorSumR = 0;
    setMotor(ENL, IN1, IN2, 0);
    setMotor(ENR, IN3, IN4, 0);
}
/*
  void move()
    Turning and obstacle logic, and updates to motor speeds after the pid.
*/
void move() {

  // If there is an obstacle OR if the shopper is lost, brake and wait
  if (checkObstacle() || shopperLost()) {
    brake();
    lastSmallAngleTime = millis();
    return;
  }

  // Store the last time the robot "didn't need to turn"
  if (fabs(angleToTarget) < TURN_ANGLE) {
    lastSmallAngleTime = millis();
  }

  // Shopper more than TURN_ANGLE to the side for TURN_CONFIRM_MS: turn
  if (millis() - lastSmallAngleTime > TURN_CONFIRM_MS) {
    turn();
    lastSmallAngleTime = millis();
    return;
  }

  // No turns, stops etc: straight ahead at targetSpeed
  desiredMotorSpeedL = targetSpeed;
  desiredMotorSpeedR = targetSpeed;
}

/*
  void turn()
    Turns in place by first averaging the angle. Brakes before and after the turn.
*/
void turn() {
  Serial.println("TURN");
  // Stop (brake)
  brake();

  // Turn in place. Each wheel rolls an arc of angle x TRACK / 2, which is this many encoder counts:
  long countsToTurn = radians(fabs(angleToTarget)) * TRACK / 2.0 / WHEEL_CIRCUMFERENCE * CPR;

  // Shopper on the right: turn right
  if (angleToTarget > 0) {
    desiredMotorSpeedL = TURN_SPEED;
    desiredMotorSpeedR = -TURN_SPEED;
  }
  // Shopper on the left: turn left
  else {
    desiredMotorSpeedL = -TURN_SPEED;
    desiredMotorSpeedR = TURN_SPEED;
  }
  
  // Execute the turn
  long startCount = encL.read();
  unsigned long startTime = millis();
  setMotor(ENL, IN1, IN2, desiredMotorSpeedL);
  setMotor(ENR, IN3, IN4, desiredMotorSpeedR);
  while (abs(encL.read() - startCount) < countsToTurn && millis() - startTime < 4000) {
    readAnchors();
    synchronizeMeasurements();
    updateAlert();
    motorPid();
    // Stop turning if an obstacle is encountered
    if (checkObstacle()) {
      break;
    }
  }

  // Stop after turning.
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
  bool checkObstacle()
    Pings one sensor every PING_MS = 50 ms (0 -> 1 -> 2 -> 0). The 50 ms wait lets the
    echo of the last ping die out, so a sensor does not hear another sensor's echo.
    Returns true if any of the 3 sensors currently sees an object <= 30 cm.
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
      obstacle = true;
      return obstacle;
    }
  }
  obstacle = false;
  return obstacle;
}