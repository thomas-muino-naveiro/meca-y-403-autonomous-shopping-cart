
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// =================================================
// CONFIGURATION
// =================================================

const uint32_t BAUD_RATE = 115200;

// Distances (m)
const float BASELINE_M = 0.30;
const float DESIRED_DISTANCE = 0.50;

// Maximum permitted time difference between
// the two distance measurements
const uint32_t MAX_PAIR_MS = 250;

// Anchor addresses (verify in the datasheet the actual ones) - Anchor 1 = left anchor, Anchor 2 = right anchor
const char* ANCHOR_1_ADDR = "1111";
const char* ANCHOR_2_ADDR = "2222";

// Motor A driver pins
const int ENA = 9; // To control speed
const int IN1 = 8; // To control direction
const int IN2 = 7; // To control direction

// Motor A encoder pins
const int ENCA1 = ;
const int ENCB1 = ;

// Motor B driver pins
const int ENB = 3;
const int IN3 = 5;
const int IN4 = 4;

// Motor B encoder pins
const int ENCA2 = ;
const int ENCB2 = ;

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
// PID
// =================================================
float pidValue; // Correction to apply
int error; // Error
float KP = 0.01;
float KI = 0;
float KD = 0;
int pastErrors[5] = {0, 0, 0, 0, 0}; // Recent errors for the integral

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
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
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
  );
}

// =================================================
// MAIN LOOP
// =================================================

void loop() {

  // Read target/master output
  readMaster();

  // Try to synchronize measurements
  synchronizeMeasurements();

  updatePidValue()
  correctMotion()
}







// Updates pastErrors and pidValue
float updatePidValue() {
    // Current error
    error = DESIRED_DISTANCE - ;
    
    // Update the pastError list
    for (int i = 0; i < 4; i++) {
        pastErrors[i] = pastErrors[i + 1];
    }
    pastErrors[0] = error;
    
    // Update pidValue
    pidValue = (KP * error) + (KI * sumArray(pastErrors)) + (KD * (pastErrors[0] - pastErrors[1]));
}

void correctMotion() {
}

// =================================================
// MASTER UART READING
// =================================================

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

// =================================================
// MASTER PACKET PARSING
// =================================================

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

// =================================================
// SYNCHRONIZE MEASUREMENTS
// =================================================

void synchronizeMeasurements() {
  
  // If we have some new measurements to verify
  if (!newAnchor1 || !newAnchor2) {
    return;
  }
 
  // millis() overflows and wraps around after 50 days, the code could handle that too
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

// =================================================
// POSITION CALCULATION
// =================================================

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

  float distanceFromTarget = 
  float angleToTarget = 

  