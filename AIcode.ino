// Robot suiveur V3 - Arduino Mega - 2 EWM550, 3 HC-SR04, 2 encodeurs
// Aucun pivot sur place. Aucun ordre de marche arriere en mode suivi.
// Tester modes 1, 2, 3 sur support avant le mode 0 au sol.
#include <Arduino.h>
#include <Encoder.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// ================= CONFIGURATION =================
const uint8_t TEST_MODE = 0;       // 0 suivi, 1 moteurs, 2 encodeurs, 3 UWB sans mouvement
const bool ENABLE_STEERING = true; // false : essai en ligne droite, avec tag devant
const bool DEBUG_PRINT = true;

const int MOTOR_DIR_L = 1;
const int MOTOR_DIR_R = 1;
const int ENC_DIR_L = 1;
const int ENC_DIR_R = 1;
const bool SWAP_ANCHORS = false;   // true si Serial2 est physiquement a droite

const float CPR = 836.0f;          // verifier un tour de roue (mode 2)
const float BASELINE_M = 0.60f;

// Calibration du fichier V2 : mesure brute - biais = distance reelle.
// N'utiliser que si ces biais correspondent aux derniers essais individuels.
const float BIAS_1 = -0.04f;
const float BIAS_2 = -0.2275f;
const float SCALE_1 = 1.0f;        // brut = scale * vrai + biais
const float SCALE_2 = 1.0f;
const float ANGLE_TRIM_DEG = 0.0f; // a mesurer apres calibration; positif = biais a droite
const float ANGLE_TRIM_PER_M = 0.0f;
const char TAG_ADDRESS[] = "";     // vide : un seul tag actif; sinon adresse exacte (ex. 0000)

const float DESIRED_DISTANCE = 1.0f;
const float DIST_START = 0.15f;
const float DIST_STOP = 0.05f;
const float KP_DIST = 85.0f;

const float MIN_DRIVE_RPM = 40.0f;
const float MAX_BASE_RPM = 100.0f;
const float MAX_WHEEL_RPM = 130.0f;

const float STEER_ENTER = 12.0f;
const float STEER_EXIT = 7.0f;
const float STEER_GAIN = 0.55f;    // rpm de correction sur chaque roue par degre
const float MAX_STEER_RPM = 22.0f;
const float MAX_STEER_RATIO = 0.35f;
const float ANGLE_STOP = 65.0f;
const float ANGLE_RESUME = 50.0f;
const float STEER_SLEW = 45.0f;    // rpm/s

const float ANGLE_ALPHA = 0.55f;
const float DIST_ALPHA = 0.55f;

const unsigned long PAIR_SKEW_MS = 450;
const unsigned long PAIR_MAX_AGE_MS = 650;
const unsigned long STOP_UWB_MS = 700;
const unsigned long LOST_MS = 1500;
const float LOST_DISTANCE = 5.0f;
const uint8_t REQUIRED_PAIRS = 3;

const unsigned long CONTROL_MS = 40;
const float KP_MOTOR = 1.0f;
const float KI_MOTOR = 10.0f;
const float FF_PWM_PER_RPM = 1.0f;
const float SPEED_LPF = 0.6f;
const float INTEGRAL_MAX = 9.0f;
const int MAX_PWM = 150;
const float ACCEL_RPM_S = 85.0f;
const float DECEL_RPM_S = 220.0f;
const unsigned long MOTOR_FAULT_MS = 800;

const float STOP_DISTANCE_CM = 30.0f;
const float SLOW_DISTANCE_CM = 70.0f;
const float CLEAR_DISTANCE_CM = 35.0f;
const unsigned long PING_MS = 50;

// ================= CABLAGE ORIGINAL =================
const int ENL = 5, IN1 = 6, IN2 = 7;
const int ENR = 10, IN4 = 8, IN3 = 9;
const int ENCLA = 2, ENCLB = 22;
const int ENCRA = 18, ENCRB = 23;
const int PIN_ALERT_LED = 31;
const int PIN_BUZZER = 30;
const int TRIG_PINS[3] = {24, 26, 28};
const int ECHO_PINS[3] = {25, 27, 29};

Encoder encL(ENCLA, ENCLB);
Encoder encR(ENCRA, ENCRB);

struct Wheel {
  float target;
  float setpoint;
  float measured;
  float integral;
  long lastCount;
  unsigned long badSince;
  int pwm;
};
Wheel wheelL = {};
Wheel wheelR = {};

struct Anchor {
  float raw;
  unsigned long stamp;
  bool fresh;
};
Anchor anchors[2] = {};

char buffers[2][100];
uint8_t lengths[2] = {};
bool overflow[2] = {};

float dLeft = 0, dRight = 0;
float distRaw = 0, angleRaw = 0;
float distEst = 0, angleEst = 0;

bool estimateValid = false;
bool moving = false;
bool angleBlocked = false;
bool fault = false;
int8_t steeringSide = 0;
uint8_t validPairs = 0;

unsigned long lastPosition = 0;
unsigned long lastControl = 0;
unsigned long lastPing = 0;
unsigned long lastDebug = 0;
unsigned long pairSkewMs = 0;
bool geometryBad = false;

float steerCmd = 0;
float slowFactor = 0;
bool hardStop = true;
bool obstacle = true;

float sensorCM[3] = {999, 999, 999};
bool sensorSeen[3] = {};
bool sensorBlocked[3] = {};
uint8_t clearHits[3] = {};
uint8_t sensorIndex = 0;

const char* state = "WAIT";

// Prototypes explicites pour le preprocesseur Arduino.
void measureWheel(Wheel &w, long count, float dt);
int computePwm(Wheel &w, float dt);
bool wheelFault(Wheel &w, unsigned long now);

long readEncL() {
  return ENC_DIR_L * encL.read();
}

long readEncR() {
  return ENC_DIR_R * encR.read();
}

void setMotor(int en, int a, int b, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(a, HIGH);
    digitalWrite(b, LOW);
    analogWrite(en, pwm);
  } else if (pwm < 0) {
    digitalWrite(a, LOW);
    digitalWrite(b, HIGH);
    analogWrite(en, -pwm);
  } else {
    digitalWrite(a, LOW);
    digitalWrite(b, LOW);
    analogWrite(en, 255);
  }
}

void stopMotors() {
  setMotor(ENL, IN1, IN2, 0);
  setMotor(ENR, IN3, IN4, 0);
}

void resetMotion() {
  moving = false;
  steeringSide = 0;
  steerCmd = 0;
  hardStop = true;

  wheelL.target = wheelR.target = 0;
  wheelL.setpoint = wheelR.setpoint = 0;
  wheelL.integral = wheelR.integral = 0;
  wheelL.badSince = wheelR.badSince = 0;
  wheelL.pwm = wheelR.pwm = 0;

  stopMotors();
}

void invalidateEstimate() {
  estimateValid = false;
  validPairs = 0;
  angleBlocked = false;
}

// ================= UWB =================
void processPacket(char* packet, uint8_t i) {
  char slot[8];
  char address[8];
  long cm;
  int used = 0;

  if (sscanf(packet, "%7[^,],%7[^,],%ldcm%n", slot, address, &cm, &used) != 3 || used == 0) {
    return;
  }
  if (!strchr(slot, 'P') || slot[0] == 'L' || cm <= 0 || cm > 10000) {
    return;
  }
  if (TAG_ADDRESS[0] && strcmp(address, TAG_ADDRESS) != 0) {
    return;
  }

  anchors[i].raw = cm / 100.0f;
  anchors[i].stamp = millis();
  anchors[i].fresh = true;
}

void readPort(HardwareSerial &port, uint8_t i) {
  while (port.available()) {
    char c = port.read();

    if (c == '\n') {
      if (!overflow[i]) {
        buffers[i][lengths[i]] = '\0';
        processPacket(buffers[i], i);
      }
      lengths[i] = 0;
      overflow[i] = false;
    } else if (c != '\r' && !overflow[i]) {
      if (lengths[i] < sizeof(buffers[i]) - 1) {
        buffers[i][lengths[i]++] = c;
      } else {
        overflow[i] = true;
      }
    }
  }
}

void updatePosition() {
  if (!anchors[0].fresh || !anchors[1].fresh) {
    return;
  }

  unsigned long now = millis();
  unsigned long age1 = now - anchors[0].stamp;
  unsigned long age2 = now - anchors[1].stamp;
  unsigned long skew = (age1 > age2) ? age1 - age2 : age2 - age1;
  pairSkewMs = skew;

  if (age1 > PAIR_MAX_AGE_MS || age2 > PAIR_MAX_AGE_MS || skew > PAIR_SKEW_MS) {
    if (age1 >= age2) {
      anchors[0].fresh = false;
    }
    if (age2 >= age1) {
      anchors[1].fresh = false;
    }
    return;
  }

  anchors[0].fresh = false;
  anchors[1].fresh = false;

  float d1 = (anchors[0].raw - BIAS_1) / SCALE_1;
  float d2 = (anchors[1].raw - BIAS_2) / SCALE_2;
  dLeft = SWAP_ANCHORS ? d2 : d1;
  dRight = SWAP_ANCHORS ? d1 : d2;

  float b = BASELINE_M;

  // Rejeter une geometrie impossible au lieu de fabriquer un angle de 90 deg.
  if (dLeft <= 0 || dRight <= 0 || fabs(dLeft - dRight) >= b || dLeft + dRight <= b) {
    geometryBad = true;
    invalidateEstimate();
    state = "GEOM";
    return;
  }

  float x = (dLeft * dLeft - dRight * dRight) / (2 * b);
  float y2 = dLeft * dLeft - (x + b / 2) * (x + b / 2);

  if (y2 <= 0 || !isfinite(y2)) {
    geometryBad = true;
    invalidateEstimate();
    state = "GEOM";
    return;
  }

  geometryBad = false;
  float y = sqrt(y2); // hypothese : tag devant le robot
  distRaw = sqrt(x * x + y2);
  angleRaw = atan2(x, y) * 180.0f / PI
             - ANGLE_TRIM_DEG
             - ANGLE_TRIM_PER_M * (constrain(distRaw, 0.5f, 3.0f) - 1.0f);

  if (!isfinite(distRaw) || !isfinite(angleRaw) || distRaw > LOST_DISTANCE) {
    invalidateEstimate();
    return;
  }

  if (!estimateValid || now - lastPosition > STOP_UWB_MS) {
    angleEst = angleRaw;
    distEst = distRaw;
    validPairs = 1;
  } else {
    angleEst += ANGLE_ALPHA * (angleRaw - angleEst);
    distEst += DIST_ALPHA * (distRaw - distEst);
    if (validPairs < REQUIRED_PAIRS) {
      validPairs++;
    }
  }

  estimateValid = true;
  lastPosition = now;
}

// ================= ULTRASONS =================
float pingCM(uint8_t i) {
  digitalWrite(TRIG_PINS[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PINS[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINS[i], LOW);

  unsigned long us = pulseIn(ECHO_PINS[i], HIGH, 5000);
  return us ? us * 0.01715f : 999.0f; // pas d'echo != preuve que la voie est libre
}

void updateUltrasonic() {
  unsigned long now = millis();
  if (now - lastPing < PING_MS) {
    return;
  }
  lastPing = now;

  uint8_t i = sensorIndex;
  sensorIndex = (i + 1) % 3;

  float d = pingCM(i);
  sensorCM[i] = d;
  sensorSeen[i] = true;

  if (d <= STOP_DISTANCE_CM) {
    sensorBlocked[i] = true;
    clearHits[i] = 0;
  } else if (d >= CLEAR_DISTANCE_CM) {
    if (clearHits[i] < 2) {
      clearHits[i]++;
    }
    if (clearHits[i] >= 2) {
      sensorBlocked[i] = false;
    }
  } else {
    clearHits[i] = 0;
  }

  obstacle = false;
  float nearest = 999;

  for (uint8_t j = 0; j < 3; j++) {
    if (!sensorSeen[j] || sensorBlocked[j]) {
      obstacle = true;
    }
    if (sensorCM[j] < nearest) {
      nearest = sensorCM[j];
    }
  }

  slowFactor = constrain(
    (nearest - STOP_DISTANCE_CM) / (SLOW_DISTANCE_CM - STOP_DISTANCE_CM),
    0.0f,
    1.0f
  );
}

// ================= COMMANDE DU SUIVI =================
float approach(float current, float target, float step) {
  return current + constrain(target - current, -step, step);
}

void decide(float dt) {
  unsigned long now = millis();

  if (fault) {
    state = "FAULT";
    resetMotion();
    return;
  }

  if (now - lastPosition > STOP_UWB_MS) {
    invalidateEstimate();
  }

  if (!estimateValid || validPairs < REQUIRED_PAIRS) {
    state = (now - lastPosition > LOST_MS) ? "LOST" : "WAIT_UWB";
    resetMotion();
    return;
  }

  if (obstacle) {
    state = "BLOCKED";
    resetMotion();
    return;
  }

  float a = fabs(angleEst);
  if (a >= ANGLE_STOP || fabs(angleRaw) >= ANGLE_STOP) {
    angleBlocked = true;
  } else if (a <= ANGLE_RESUME && fabs(angleRaw) <= ANGLE_RESUME) {
    angleBlocked = false;
  }

  if (angleBlocked) {
    state = "SIDE_STOP";
    resetMotion();
    return;
  }

  float error = distEst - DESIRED_DISTANCE;
  if (!moving && error > DIST_START) {
    moving = true;
  }
  if (moving && error <= DIST_STOP) {
    moving = false;
  }

  if (!moving || distRaw <= DESIRED_DISTANCE) {
    state = "IDLE";
    resetMotion();
    return;
  }

  float base = constrain(KP_DIST * error, MIN_DRIVE_RPM, MAX_BASE_RPM) * slowFactor;
  if (base <= 0) {
    state = "BLOCKED";
    resetMotion();
    return;
  }

  // Hysteresis et passage obligatoire par la zone neutre pour changer de cote.
  if (steeringSide > 0 && angleEst < STEER_EXIT) {
    steeringSide = 0;
  } else if (steeringSide < 0 && angleEst > -STEER_EXIT) {
    steeringSide = 0;
  } else if (steeringSide == 0) {
    if (angleEst > STEER_ENTER) {
      steeringSide = 1;
    } else if (angleEst < -STEER_ENTER) {
      steeringSide = -1;
    }
  }

  float limit = min(MAX_STEER_RPM, MAX_STEER_RATIO * base);
  float desired = steeringSide * STEER_GAIN * max(0.0f, a - STEER_EXIT);
  if (!ENABLE_STEERING) {
    desired = 0;
  }

  desired = constrain(desired, -limit, limit);
  steerCmd = constrain(approach(steerCmd, desired, STEER_SLEW * dt), -limit, limit);

  wheelL.target = constrain(base + steerCmd, 0.0f, MAX_WHEEL_RPM);
  wheelR.target = constrain(base - steerCmd, 0.0f, MAX_WHEEL_RPM);

  // A proximite d'un obstacle, ne pas maintenir une vitesse minimale artificielle.
  hardStop = false;
  state = "FOLLOW";
}

// ================= PI MOTEURS (AVANT UNIQUEMENT) =================
void measureWheel(Wheel &w, long count, float dt) {
  long delta = count - w.lastCount;
  w.lastCount = count;

  float rpm = delta * 60.0f / (CPR * dt);
  w.measured += SPEED_LPF * (rpm - w.measured);
}

int computePwm(Wheel &w, float dt) {
  if (w.setpoint <= 0.01f) {
    w.integral = 0;
    return 0;
  }

  float err = w.setpoint - w.measured;
  float nextI = constrain(w.integral + err * dt, -INTEGRAL_MAX, INTEGRAL_MAX);
  float candidate = FF_PWM_PER_RPM * w.setpoint + KP_MOTOR * err + KI_MOTOR * nextI;

  // Anti-windup : ne pas integrer davantage dans une saturation.
  if ((candidate >= 0 && candidate <= MAX_PWM) ||
      (candidate > MAX_PWM && err < 0) ||
      (candidate < 0 && err > 0)) {
    w.integral = nextI;
  }

  float pwm = FF_PWM_PER_RPM * w.setpoint + KP_MOTOR * err + KI_MOTOR * w.integral;
  return (int)constrain(pwm, 0.0f, (float)MAX_PWM);
}

bool wheelFault(Wheel &w, unsigned long now) {
  bool wrongSign = w.setpoint > 15 && w.measured < -8;
  bool stalled = w.setpoint > 25 && w.pwm >= 65 && w.measured < 5;
  bool tooFast = w.measured > MAX_WHEEL_RPM + 25;

  if (wrongSign || stalled || tooFast) {
    if (!w.badSince) {
      w.badSince = now;
    }
    if (now - w.badSince >= MOTOR_FAULT_MS) {
      Serial.print(&w == &wheelL ? "GAUCHE " : "DROITE ");
      Serial.print("Sens incorrect : ");
      Serial.print(wrongSign);
      Serial.print(" Blocage : ");
      Serial.print(stalled);
      Serial.print(" Survitesse : ");
      Serial.println(tooFast);
      return true;
    }
  } else {
    w.badSince = 0;
  }

  return false;
}

void controlStep() {
  unsigned long now = millis();
  if (now - lastControl < CONTROL_MS) {
    return;
  }
  float dt = (now - lastControl) / 1000.0f;
  lastControl = now;

  measureWheel(wheelL, readEncL(), dt);
  measureWheel(wheelR, readEncR(), dt);

  decide(dt);
  if (hardStop) {
    return;
  }

  wheelL.setpoint = approach(
    wheelL.setpoint,
    wheelL.target,
    (wheelL.target > wheelL.setpoint ? ACCEL_RPM_S : DECEL_RPM_S) * dt
  );
  wheelR.setpoint = approach(
    wheelR.setpoint,
    wheelR.target,
    (wheelR.target > wheelR.setpoint ? ACCEL_RPM_S : DECEL_RPM_S) * dt
  );

  wheelL.pwm = computePwm(wheelL, dt);
  wheelR.pwm = computePwm(wheelR, dt);

  if (wheelFault(wheelL, now) || wheelFault(wheelR, now)) {
    fault = true;
    state = "FAULT";
    resetMotion();
    return;
  }

  setMotor(ENL, IN1, IN2, MOTOR_DIR_L * wheelL.pwm);
  setMotor(ENR, IN3, IN4, MOTOR_DIR_R * wheelR.pwm);
}

// ================= TESTS ET DEBUG =================
void motorTest() {
  Serial.println(F("TEST 1 : roues en l'air ! Demarrage dans 3 secondes."));
  delay(3000);

  long l = readEncL();
  long r = readEncR();
  setMotor(ENL, IN1, IN2, MOTOR_DIR_L * 90);
  delay(1000);
  stopMotors();
  Serial.print(F("Gauche : enc L/R "));
  Serial.print(readEncL() - l);
  Serial.print('/');
  Serial.println(readEncR() - r);

  delay(1500);

  l = readEncL();
  r = readEncR();
  setMotor(ENR, IN3, IN4, MOTOR_DIR_R * 90);
  delay(1000);
  stopMotors();
  Serial.print(F("Droite : enc L/R "));
  Serial.print(readEncL() - l);
  Serial.print('/');
  Serial.println(readEncR() - r);

  Serial.println(F("Attendu : bonne roue vers l'avant et son compteur positif."));
  while (true) {
    delay(100);
  }
}

void debugPrint() {
  unsigned long now = millis();
  if (!DEBUG_PRINT || now - lastDebug < 250) {
    return;
  }
  lastDebug = now;

  Serial.print(state);
  Serial.print(F(" raw1/2="));
  Serial.print(anchors[0].raw, 3);
  Serial.print('/');
  Serial.print(anchors[1].raw, 3);

  Serial.print(F(" corrL/R="));
  Serial.print(dLeft, 3);
  Serial.print('/');
  Serial.print(dRight, 3);

  Serial.print(F(" dist="));
  Serial.print(distEst, 2);
  Serial.print(F(" angleRaw/filtre="));
  Serial.print(angleRaw, 1);
  Serial.print('/');
  Serial.print(angleEst, 1);

  Serial.print(F(" valid/age="));
  Serial.print(estimateValid ? validPairs : 0);
  Serial.print('/');
  Serial.print(now - lastPosition);

  Serial.print(F(" skew/geomBad="));
  Serial.print(pairSkewMs);
  Serial.print('/');
  Serial.print(geometryBad);

  Serial.print(F(" targetL/R="));
  Serial.print(wheelL.target, 1);
  Serial.print('/');
  Serial.print(wheelR.target, 1);

  Serial.print(F(" rpmL/R="));
  Serial.print(wheelL.measured, 1);
  Serial.print('/');
  Serial.print(wheelR.measured, 1);

  Serial.print(F(" pwmL/R="));
  Serial.print(wheelL.pwm);
  Serial.print('/');
  Serial.print(wheelR.pwm);

  Serial.print(F(" US="));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(sensorCM[i], 0);
    Serial.print(' ');
  }
  Serial.println();
}

void updateAlert() {
  unsigned long now = millis();
  bool lost = now - lastPosition > LOST_MS;
  bool blink = (now / 300) % 2;
  bool fast = (now / 100) % 2;

  digitalWrite(PIN_ALERT_LED, fault ? fast : (lost ? blink : (obstacle || angleBlocked)));
  digitalWrite(PIN_BUZZER, (!fault && lost && blink) ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200);
  Serial3.begin(115200);

  pinMode(ENL, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(PIN_ALERT_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_ALERT_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
    digitalWrite(TRIG_PINS[i], LOW);
  }

  if (TEST_MODE == 1) {
    motorTest();
  }

  wheelL.lastCount = readEncL();
  wheelR.lastCount = readEncR();
  lastControl = lastPosition = millis();
}

void loop() {
  if (TEST_MODE == 2) {
    if (millis() - lastDebug >= 200) {
      lastDebug = millis();
      Serial.print(readEncL());
      Serial.print('/');
      Serial.println(readEncR());
    }
    return;
  }

  readPort(Serial2, 0);
  readPort(Serial3, 1);
  updatePosition();
  updateUltrasonic();

  if (TEST_MODE == 3) {
    if (millis() - lastPosition > STOP_UWB_MS) {
      invalidateEstimate();
    }
    state = estimateValid ? "UWB_TEST" : "NO_VALID_UWB";
    stopMotors();
  } else {
    controlStep();
  }

  updateAlert();
  debugPrint();
}
