
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <Encoder.h>

// RPM = 166
// GEARBOX RATIO 30:1 (RATIO = 30)
// PPR = 11
// XQUAD = 4 (quadrature decoding)
// CPR = PPR x RATIO x XQUAD 

const float CPR = 11*30*4

// =================================================
// CONFIGURATION
// =================================================

const uint32_t BAUD_RATE = 115200;

// Distances (m) and angles
const float BASELINE_M = 0.30;
const float DESIRED_DISTANCE = 0.50;

// Maximum permitted time difference between
// the two distance measurements
const uint32_t MAX_PAIR_MS = 250;

// Anchor addresses (verify in the datasheet the actual ones) - Anchor 1 = left anchor, Anchor 2 = right anchor
const char* ANCHOR_1_ADDR = "1111";
const char* ANCHOR_2_ADDR = "2222";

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

Encoder encL(ENCLA, ENCLB); // left motor
Encoder encR(ENCRA, ENCRB);  // right motor 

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
  float snr;
  uint32_t timestamp;
  bool valid;
};

// Initialization of anchor measurements
Measurement anchor1 = {0, 0, 0, false};
Measurement anchor2 = {0, 0, 0, false};

// New measurement flags (used to know if newer measurements are available, as these are more relevant)
bool newAnchor1 = false;
bool newAnchor2 = false;

// =================================================
// SERIAL BUFFERS
// =================================================

// Char list to store the packets received
char masterBuffer[100];
uint8_t masterIndex = 0;

// =================================================
// PID (distance, motor A speed, motor B speed)
// =================================================

float pidValue; // Correction to apply
int error; // Error
float distanceToTarget;
float angleToTarget;
int targetSpeed;
float KP = 0.01;
float KI = 0;
float KD = 0;
int pastErrors[5] = {0, 0, 0, 0, 0}; // Recent errors for the integral

float pidValueL;
float pidValueR;
int errorL;
int errorR;
float speedL:
float speedR;
float desiredMotorSpeedL;
float currentMotorSpeedL;
float currentMotorSpeedR;
float desiredMotorSpeedR; 
float KP_L = 0.01;
float KI_L = 0;
float KD_L = 0;
float KP_R = 0.01;
float KI_R = 0;
float KD_R = 0;
int pastErrorsL[5] = {0, 0, 0, 0, 0};
int pastErrorsR[5] = {0, 0, 0, 0, 0};

unsigned long lastSampleTime = 0;

// =================================================
// SETUP
// =================================================

void setup() {

  // Start communication with the computer (USB)
  Serial.begin(115200);
  // Start communication with the anchor 1 - left anchor (UWB)
  Serial1.begin(BAUD_RATE);
  // Start communication with the anchor 2 - right anchor (UWB)
  Serial2.begin(BAUD_RATE);
  // Start communication with the target (UWB)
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

  delay(500);
}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  // Read UWB sensors (results are used by pid())
  readMaster();
  synchronizeMeasurements();
  

  // Main PID, TODO: maybe call pid() less often than motorPid()
  pid();
  // Cascade (inner) motor PID
  motorPid();

  // TODO: "move" function containing turning logic and updates to motor speeds after the pid
 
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
  // TODO: map DESIRED_DISTANCE and the current distanceToTarget to speed values
  targetSpeed = static_cast<int>(DESIRED_DISTANCE + pidValue);

  // TODO: not valid if we need to turn, maybe scale these values in other "turning" functions
  desiredMotorSpeedA = targetSpeed;
  desiredMotorSpeedB = targetSpeed;
}

/*
  float updatePidValues()
    Updates PID related variables.
*/
float updatePidValue() {
    // Current error
    error = desiredMotorSpeed - currentMotorSpeed;

    
    // Update the pastError list
    for (int i = 0; i < 4; i++) {
        pastErrors[i] = pastErrors[i + 1];
    }
    pastErrors[0] = error;
    
    // Update pidValue
    pidValue = (KP * error) + (KI * sumArray(pastErrors)) + (KD * (pastErrors[0] - pastErrors[1]));
}

// =================================================
// UWB RELATED FUNCTIONS
// =================================================

/*
  void readMaster()
    Reads incoming data (measurements) from the master anchor and stores them.
    When finished call processMasterPacket() to decode the data.
*/
void readMaster() {

  while (Serial3.available() > 0) {
    
    // Get the data packet from the UWB by receiving it charachter by charachter in the loop, ex: c might be: P0,AA00,125cm,20dB 
    char c = Serial3.read();
    
    // If end of line charachter, the packet is completely received, add '\0' to the string to signal its end, and process it
    if (c == '\n') {

      masterBuffer[masterIndex] = '\0';

      processMasterPacket(masterBuffer);

      masterIndex = 0;
    }
    
    // Add all other charachters to the string, except the carriage return '\r'
    else if (c != '\r') {

      if (masterIndex < sizeof(masterBuffer) - 1) {
        masterBuffer[masterIndex] = c;
        masterIndex++
      }
      else {
        masterIndex = 0;
      }
    }
  }
}

/*
  void processMasterPacket()
    Decodes the received (measured) data and stores the measurements.
*/
void processMasterPacket(char* packet) {

  char slotText[8];
  char address[8];

  float distanceCM;
  float snr;
  
  // Get the values from the packet data string
  int fields = sscanf(
    packet,
    "%7[^,],%7[^,],%fcm,%fdB",
    slotText,
    address,
    &distanceCM,
    &snr
  );
  
  // Verify that we got 4 informations from the packet, as expected
  if (fields != 4) {
    return;
  }

  // Identify P0 or P1 (identifies which anchor sent the packet)
  char* p = strchr(slotText, 'P');

  if (p == NULL) {
    return;
  }

  // L means the responder is in sleep mode
  if (slotText[0] == 'L') {
    return;
  }

  int slot = atoi(p + 1);

  if (distanceCM <= 0 || distanceCM > 100000) {
    return;
  }

  float distanceM = distanceCM / 100.0;
  
  // Time at which the data is succesfully retrieved
  uint32_t now = millis();

  // If the packet comes from anchor 1
  if (slot == 0 &&
      strcmp(address, ANCHOR_1_ADDR) == 0) {

    anchor1.distance = distanceM;
    anchor1.snr = snr;
    anchor1.timestamp = now;
    anchor1.valid = true;
    
    // Let the program know a new measurement is available
    newAnchor1 = true;
  }

  // If the packet comes from anchor 2
  else if (slot == 1 &&
           strcmp(address, ANCHOR_2_ADDR) == 0) {

    anchor2.distance = distanceM;
    anchor2.snr = snr;
    anchor2.timestamp = now;
    anchor2.valid = true;
    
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
 
  // Warning: millis() overflows and wraps around after 50 days, the code could handle that too
  uint32_t difference = abs(
    (uint32_t)(anchor1.timestamp - anchor2.timestamp)
  );

  // Reject measurements that are too far apart in time
  if (difference > MAX_PAIR_MS) {
    
    // Discard the oldest one of the two
    if ((int32_t)(anchor1.timestamp -
                  anchor2.timestamp) > 0) {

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
*/
void calculatePosition() {

  float d1 = anchor1.distance;
  float d2 = anchor2.distance;

  float b = BASELINE_M;
  float x = (d1*d1 - d2*d2) / (2.0 * b);
  float ySquared = d1*d1 - (x + b/2.0)*(x + b/2.0);

  // Reject geometrically inconsistent measurements
  if (ySquared < -0.0001) {
    Serial.println("INVALID_GEOMETRY");
    return;
  }

  // Small negative values can arise from rounding
  if (ySquared < 0) {
    ySquared = 0;
  }

  float y = sqrt(ySquared);

  float distanceToTarget = sqrt(ySquared + x*x);
  float angleToTarget = atan2(x, y);

// =================================================
// MOTOR RELATED FUNCTIONS
// =================================================

void directionControl() {
  // Set motors to maximum speed
  digitalWrite(ENL, HIGH);
  digitalWrite(ENR, HIGH);

  // Turn on motor A & B
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
  delay(2000);

  // Now change motor directions
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  delay(2000);

  // Turn off motors
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

void speedControl() {
  // Turn on motors
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);

  // Accelerate from zero to maximum speed
  for (int i = 0; i < 256; i++) {
    analogWrite(ENL, i);
    analogWrite(ENR, i);
    delay(20);
  }

  // Decelerate from maximum speed to zero
  for (int i = 255; i >= 0; --i) {
    analogWrite(ENL, i);
    analogWrite(ENR, i);
    delay(20);
  }

  // Now turn off motors
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

/*
  void motorPid()
    Calls all motor PID functions.
*/
void motorPid() {
  readMotorEncoders();
  updateMotorPidValues();
  stabilizeMotors();
}

void readMotorEncoders() {

  unsigned long currentTime = micros();
  
  // Read the encoders only every 50 ms
  if (currentTime - lastSampleTime >= 50000) {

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
    Applies PID correction to motor speeds (PWM voltages).
*/
void stabilizeMotors() {
  speedL = static_cast<int>(desiredMotorSpeedL + pidValueL);
  speedR = static_cast<int>(desiredMotorSpeedR + pidValueR);
}

/*
  float updateMotorPidValues()
    Updates PID related variables for the motors.
*/
float updateMotorPidValues() {
    // Current error
    errorL = desiredMotorSpeedL - currentMotorSpeedL;
    errorR = desiredMotorSpeedR - currentMotorSpeedR;

    
    // Update the pastError list
    for (int i = 0; i < 4; i++) {
        pastErrorsL[i] = pastErrorsL[i + 1];
        pastErrorsR[i] = pastErrorsR[i + 1];
    }
    pastErrorsL[0] = errorL;
    pastErrorsR[0] = errorR;
    
    // Update pidValue
    pidValueL = (KP_L * errorL) + (KI_L * sumArray(pastErrorsL)) + (KD_L * (pastErrorsL[0] - pastErrorsL[1]));
    pidValueR = (KP_R * errorR) + (KI_R * sumArray(pastErrorsR)) + (KD_R * (pastErrorsR[0] - pastErrorsR[1]));
}

// =================================================
// UTILITY FUNCTIONS
// =================================================

void sumArray() {

}