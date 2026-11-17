// =====================================================================
//  FollowCart_simple.ino  -  Group 5 follow-me cart  (Arduino Mega 2560)
//
//  HOW IT WORKS
//  The shopper carries one UWB module, the cart has two (left and right).
//  From the two distances we compute d (how far) and angle (which direction).
//  - FOLLOW: speed = KD x (d - 1.2 m). Starts at d > 1.5 m, stops at d < 1.2 m.
//  - TURN:   if the angle is above 25 deg for 0.5 s: stop, measure the angle
//            for 1 s, then rotate in place by that angle (counting encoder pulses).
//  - WHEELS: each wheel has a PI speed controller using its encoder.
//  - LOST:   no UWB data for 0.5 s, or shopper further than 5 m -> stand still.
//
//  HOW TO USE
//  Switch on while the shopper stands straight in front of the cart (about 1.5 m)
//  and keeps still for 6 s (the cart calibrates its UWB modules). Then walk.
//  To stop the cart: the emergency stop.
//
//  FIRST TIME (fix with wires, not in the code)
//  - A wheel turns backwards: swap its two motor wires.
//  - A wheel races at full speed: swap its encoder A and B wires.
//  - The cart turns away from you: swap the UWB wires on pins 17 and 19.
//
//  NEEDS the "Encoder" library by Paul Stoffregen (Tools > Manage Libraries).
// =====================================================================
#include <Encoder.h>

// ---------------- PINS ----------------
const int ENA = 9,  IN1 = 22, IN2 = 23;   // left motor  (L298N)
const int ENB = 10, IN3 = 24, IN4 = 25;   // right motor (L298N)
Encoder encL(2, 4);                       // left encoder  (A on pin 2, B on pin 4)
Encoder encR(3, 5);                       // right encoder (A on pin 3, B on pin 5)
// UWB: left module -> pin 19 (Serial1), right module -> pin 17 (Serial2)

// ---------------- NUMBERS ----------------
const float COUNTS_PER_M = 836 / (PI * 0.065);  // 836 counts per wheel turn / wheel circumference
const float TRACK = 0.40;        // distance between the two wheels (m)
const float SPACING = 0.30;      // distance between the two UWB modules (m)
const float TO_AXLE = 0.35;      // the UWB modules are this far in front of the wheel axle (m)
const float PWM_MIN = 40;        // smallest PWM that keeps a wheel turning
const float V_TOP = 0.80;        // wheel speed at PWM 255 (m/s)
const float KP = 300, KI = 600;  // wheel PI gains
const float KD = 1.0;            // distance P gain (m/s per metre too far)
const float V_MAX = 0.6;         // top speed (m/s)
const float TURN_SPEED = 0.15;   // wheel speed while rotating in place (m/s)

// ---------------- VARIABLES ----------------
float dL = 0, dR = 0;                 // smoothed UWB distances, left and right (m)
unsigned long timeL = 0, timeR = 0;   // when each module last sent a distance
float offset = 0;                     // left minus right with the shopper straight ahead
float d = 0, angle = 0;               // distance (m) and angle (rad, + = right) to the shopper
long lastL = 0, lastR = 0;            // encoder counts at the previous step
float iL = 0, iR = 0;                 // I parts of the two wheel PI controllers
unsigned long lastStep = 0;           // time of the previous step
bool moving = false;                  // true while following
float v = 0;                          // forward speed (m/s), changed gently
int bigCount = 0;                     // how many steps in a row the angle was above 25 deg

// ---------------- UWB ----------------
// Each module sends a line like "P,0001,123cm" about 10 times per second.
void readUWB() {
  if (Serial1.available()) {
    String line = Serial1.readStringUntil('\n');
    float cm = line.substring(line.lastIndexOf(',') + 1).toFloat();   // number after the last comma
    if (line.startsWith("P") && cm > 0) {                              // only complete lines
      dL = dL + 0.3 * (cm / 100 - dL);                                 // smoothing: 30 % of the change
      timeL = millis();
    }
  }
  if (Serial2.available()) {
    String line = Serial2.readStringUntil('\n');
    float cm = line.substring(line.lastIndexOf(',') + 1).toFloat();
    if (line.startsWith("P") && cm > 0) {
      dR = dR + 0.3 * (cm / 100 - dR);
      timeR = millis();
    }
  }

  // Angle math: shopper position, x = sideways (+ = right), y = forward
  float L = dL - offset, R = dR, b = SPACING;
  float x = (L * L - R * R) / (2 * b);
  float y = sqrt(max(L * L - (x + b / 2) * (x + b / 2), 0.0));
  d = sqrt(x * x + y * y);
  angle = atan2(x, y + TO_AXLE);       // angle seen from the wheel axle (the cart turns around it)
}

// ---------------- MOTORS ----------------
// pwm from -255 (full backward) to 255 (full forward), 0 = brake
void setMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }   // forward
  else if (pwm < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }   // backward
  else              { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }   // brake
  analogWrite(en, pwm == 0 ? 255 : abs(pwm));
}

// Our first guess of the PWM a wheel needs for a speed (from the motor test)
float guessPWM(float speed) {
  if (speed == 0) return 0;
  float pwm = PWM_MIN + abs(speed) / V_TOP * (255 - PWM_MIN);
  return speed > 0 ? pwm : -pwm;
}

// ---------------- WHEEL PI CONTROLLERS ----------------
void wheels(float targetL, float targetR) {
  // 1. Measured wheel speeds: encoder counts in the last 20 ms -> m/s
  long cL = encL.read(), cR = encR.read();
  float speedL = (cL - lastL) / COUNTS_PER_M / 0.02;
  float speedR = (cR - lastR) / COUNTS_PER_M / 0.02;
  lastL = cL;
  lastR = cR;

  // 2. PI: PWM = guess + KP x error + I part (I part = errors added up over time)
  float errL = targetL - speedL;
  float errR = targetR - speedR;
  iL = (targetL == 0) ? 0 : constrain(iL + KI * errL * 0.02, -80, 80);
  iR = (targetR == 0) ? 0 : constrain(iR + KI * errR * 0.02, -80, 80);
  int pwmL = (targetL == 0) ? 0 : guessPWM(targetL) + KP * errL + iL;   // target 0 = brake
  int pwmR = (targetR == 0) ? 0 : guessPWM(targetR) + KP * errR + iR;

  setMotor(ENA, IN1, IN2, pwmL);
  setMotor(ENB, IN3, IN4, pwmR);
}

// One step (20 ms): read the UWB, control the wheels, wait for the rest of the 20 ms
void step(float targetL, float targetR) {
  readUWB();
  wheels(targetL, targetR);
  while (millis() - lastStep < 20) { }
  lastStep = millis();
}

// ---------------- TURN ----------------
void turn() {
  for (int i = 0; i < 35; i++) step(0, 0);                      // 1. stop (0.7 s)

  float sum = 0;                                                 // 2. stand still 1 s and
  for (int i = 0; i < 50; i++) { step(0, 0); sum += angle; }     //    average the angle
  float a = sum / 50;
  if (abs(a) < radians(10)) return;                              //    almost in front: no turn

  float arc = abs(a) * TRACK / 2;                                // 3. each wheel must roll this
  long start = encL.read();                                      //    arc (one forward, one back)
  for (int i = 0; i < 200; i++) {                                //    (give up after 4 s)
    if (abs(encL.read() - start) / COUNTS_PER_M >= arc) break;
    if (a > 0) step(TURN_SPEED, -TURN_SPEED);                    //    turn right
    else       step(-TURN_SPEED, TURN_SPEED);                    //    turn left
  }
  for (int i = 0; i < 10; i++) step(0, 0);                       //    brake
}

// ---------------- SETUP AND LOOP ----------------
void setup() {
  Serial1.begin(115200); Serial1.setTimeout(5);   // left UWB module
  Serial2.begin(115200); Serial2.setTimeout(5);   // right UWB module
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  // Calibration: the shopper stands straight in front, so left and right should
  // read the same. Wait 1 s for the readings to settle, then average the
  // difference for 5 s: that is the offset between the two modules.
  float sum = 0;
  for (int i = 0; i < 300; i++) {
    step(0, 0);
    if (i >= 50) sum += dL - dR;
  }
  offset = sum / 250;
}

void loop() {
  float target = 0;                                              // wanted forward speed (m/s)
  bool lost = millis() - timeL > 500 || millis() - timeR > 500 || d > 5;

  if (!lost) {
    if (d > 1.5) moving = true;                                  // start at 1.5 m
    if (d < 1.2) moving = false;                                 // stop at 1.2 m
    if (moving) target = constrain(KD * (d - 1.2), 0, V_MAX);    // distance P controller

    if (abs(angle) > radians(25)) bigCount++;                    // angle too big for
    else bigCount = 0;                                           // 25 steps (0.5 s): turn
    if (bigCount >= 25) {
      bigCount = 0;
      v = 0;
      moving = false;
      turn();
      return;
    }
  }

  if (v < target) v = min(v + 0.006, target);                   // speed up gently
  if (v > target) v = max(v - 0.02, target);                    // slow down quickly
  step(v, v);                                                    // both wheels at speed v
}
