// =====================================================================
//  RpmTest.ino  -  measures the real speed (rpm) of both motors
//  Arduino Mega 2560. Same pins, library and rpm formula as FollowCart_team.ino.
//  NEEDS the "Encoder" library by Paul Stoffregen (Tools > Manage Libraries).
//
//  WHY: we are not sure which motor we have. The JGB37-520 6 V exists as a
//  265 rpm version (gearbox 19:1, 836 encoder counts per wheel turn) and a
//  166 rpm version (gearbox 30:1, 1320 counts per wheel turn). The encoder
//  alone cannot tell them apart, so step 1 counts real wheel turns first.
//
//  HOW TO USE (Serial Monitor: 115200 baud, line ending "Newline")
//  WHEELS OFF THE GROUND (cart on a box). Lab supply at 8 V for step 2.
//
//  Step 1 - type c and Enter: counting test, motors free.
//     Put a piece of tape on each wheel. Turn each wheel FORWARD exactly 10
//     turns by hand (slowly, both wheels), then type c and Enter again.
//     The program prints the counts per wheel turn and which gearbox that is.
//     From then on it uses the measured number for the rpm.
//  Step 2 - type s and Enter: speed test. Both motors run forward at PWM
//     50, 100, 150, 200 and 255, 3 s each, and the program prints the rpm of
//     each wheel. PWM 255 = top speed.
//  Other commands:
//     a number from -255 to 255 and Enter: both motors at that PWM for 10 s,
//     rpm printed every 0.5 s (minus = backward).
//     x (or 0) and Enter: stop at once.
//
//  The rpm must be POSITIVE when the wheel turns forward. Negative = that
//  encoder counts backward: swap its C1 and C2 wires.
// =====================================================================
#include <Encoder.h>

// Motor L driver pins (A)
const int ENL = 5; // To control speed
const int IN1 = 6; // To control direction
const int IN2 = 7; // To control direction


// Motor R driver pins (B)
const int ENR = 10;
const int IN4 = 8; // inverse in3 et 4 in reality
const int IN3 = 9;

// Encoders (same as the cart)
Encoder encL(2, 22);  // left motor  (C1 on pin 2,  C2 on pin 22)
Encoder encR(18, 23); // right motor (C1 on pin 18, C2 on pin 23)

const float CPR_19 = 11 * 19 * 4; // 836 counts per wheel turn: gearbox 19:1 (265 rpm version)
const float CPR_30 = 11 * 30 * 4; // 1320 counts per wheel turn: gearbox 30:1 (166 rpm version)
const float WHEEL_CIRCUMFERENCE = PI * 0.065; // 65 mm wheels (m)

// Counts per wheel turn used to calculate the rpm (step 1 measures them)
float cprL = CPR_19;
float cprR = CPR_19;
bool cprMeasured = false;

// What the program is doing
const int IDLE = 0;
const int COUNTING = 1;
const int SWEEP = 2;
const int RUN = 3;
int mode = IDLE;

// Speed test (sweep)
const int SWEEP_STEPS = 5;
const int SWEEP_PWM[SWEEP_STEPS] = {50, 100, 150, 200, 255};
int sweepStep = 0;
bool settled = false;        // false = first second of a step (speed settling)
uint32_t stepStart = 0;
long startCountL = 0;
long startCountR = 0;

// Fixed PWM run
int runPwm = 0;
uint32_t runStart = 0;
uint32_t lastPrint = 0;
long lastCountL = 0;
long lastCountR = 0;

// What the user types
char cmd[16];
int cmdIndex = 0;
uint32_t lastCmdChar = 0;

void setup() {
  Serial.begin(115200);

  // Set motor driver pins to outputs
  pinMode(ENL, OUTPUT);
  pinMode(ENR, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  freeMotors();
  printHelp();
}

void loop() {
  readCommand();

  if (mode == COUNTING) {
    countingLoop();
  }
  else if (mode == SWEEP) {
    sweepLoop();
  }
  else if (mode == RUN) {
    runLoop();
  }
}

// =================================================
// STEP 1: COUNTING TEST (wheels turned by hand)
// =================================================

void startCounting() {
  freeMotors();
  encL.write(0);
  encR.write(0);
  mode = COUNTING;
  lastPrint = millis();
  Serial.println();
  Serial.println("COUNTING TEST: turn each wheel FORWARD exactly 10 turns by hand,");
  Serial.println("then type c and Enter again.");
}

void countingLoop() {
  // Show the counts twice per second
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("Left: ");
    Serial.print(encL.read());
    Serial.print(" counts   Right: ");
    Serial.print(encR.read());
    Serial.println(" counts");
  }
}

void endCounting() {
  mode = IDLE;
  long countL = encL.read();
  long countR = encR.read();

  Serial.println();
  Serial.println("RESULT of 10 turns:");
  float perTurnL = printWheelCount("Left wheel:  ", countL);
  float perTurnR = printWheelCount("Right wheel: ", countR);

  // Use the measured numbers if they look like a real count
  if (perTurnL > 100 && perTurnR > 100) {
    cprL = perTurnL;
    cprR = perTurnR;
    cprMeasured = true;
    Serial.println("These numbers are now used for the rpm. Put the same CPR in FollowCart_team.ino.");
  }
  else {
    Serial.println("Too few counts: check the encoder wires (5 V, GND, C1, C2), then try again.");
  }
  Serial.println();
}

// Prints the counts of one wheel and which gearbox that means. Returns counts per turn.
float printWheelCount(const char* name, long count) {
  float perTurn = abs(count) / 10.0;

  Serial.print(name);
  Serial.print(count);
  Serial.print(" counts = ");
  Serial.print(perTurn, 0);
  Serial.print(" per turn -> ");

  if (perTurn > 760 && perTurn < 910) {
    Serial.print("gearbox 19:1, the 265 rpm motor");
  }
  else if (perTurn > 1200 && perTurn < 1440) {
    Serial.print("gearbox 30:1, the 166 rpm motor");
  }
  else {
    Serial.print("not one of the two we expected (gearbox about ");
    Serial.print(perTurn / 44.0, 1);
    Serial.print(":1)");
  }
  if (count < 0) {
    Serial.print("   COUNTS BACKWARD: swap C1 and C2");
  }
  Serial.println();
  return perTurn;
}

// =================================================
// STEP 2: SPEED TEST (PWM 50 ... 255)
// =================================================

void startSweep() {
  mode = SWEEP;
  sweepStep = 0;
  Serial.println();
  Serial.println("SPEED TEST: wheels off the ground! 3 s per step.");
  if (!cprMeasured) {
    Serial.println("Step 1 not done: the rpm below assumes 836 counts per turn (19:1).");
    Serial.println("If the motor is really 30:1, the real rpm is 0.63 x these values.");
  }
  Serial.println("  PWM   left rpm   right rpm");
  startStep();
}

void startStep() {
  int pwm = SWEEP_PWM[sweepStep];
  setMotor(ENL, IN1, IN2, pwm);
  setMotor(ENR, IN3, IN4, pwm);
  stepStart = millis();
  settled = false;
}

void sweepLoop() {
  uint32_t now = millis();

  // First second: let the speed settle, then start counting
  if (!settled && now - stepStart >= 1000) {
    settled = true;
    startCountL = encL.read();
    startCountR = encR.read();
    stepStart = now;
  }

  // Count for 2 s, then print the rpm and go to the next PWM
  if (settled && now - stepStart >= 2000) {
    float seconds = (now - stepStart) / 1000.0;
    float rpmL = ((encL.read() - startCountL) / cprL) * (60.0 / seconds);
    float rpmR = ((encR.read() - startCountR) / cprR) * (60.0 / seconds);

    int pwm = SWEEP_PWM[sweepStep];
    printColumn(pwm, 5);
    printColumn(rpmL, 11);
    printColumn(rpmR, 12);
    if (abs(rpmL) < 5 || abs(rpmR) < 5) {
      Serial.print("   (a wheel does not turn at this PWM)");
    }
    else if (rpmL < 0 || rpmR < 0) {
      Serial.print("   (minus: that encoder counts backward, swap C1 and C2)");
    }
    Serial.println();

    sweepStep++;
    if (sweepStep < SWEEP_STEPS) {
      startStep();
    }
    else {
      stopMotors();
      mode = IDLE;
      printTopSpeed(rpmL, rpmR);
    }
  }
}

void printTopSpeed(float rpmL, float rpmR) {
  rpmL = abs(rpmL);
  rpmR = abs(rpmR);
  float rpm = (rpmL + rpmR) / 2;
  float speed = rpm * WHEEL_CIRCUMFERENCE / 60; // m/s

  Serial.println();
  Serial.print("TOP SPEED (PWM 255, no load): ");
  Serial.print(rpm, 0);
  Serial.print(" rpm = ");
  Serial.print(speed, 2);
  Serial.print(" m/s = ");
  Serial.print(speed * 3.6, 1);
  Serial.println(" km/h with 65 mm wheels");

  float faster = max(rpmL, rpmR);
  if (faster > 0) {
    Serial.print("Difference between the motors: ");
    Serial.print(abs(rpmL - rpmR) / faster * 100, 0);
    Serial.println(" %");
  }
  Serial.println("(The cart code guesses about 1 rpm per PWM, so 255 rpm at PWM 255.)");
  Serial.println();
}

// Prints a whole number right-aligned in a column of 'width' characters (for the table)
void printColumn(float value, int width) {
  char text[16];
  dtostrf(value, width, 0, text);
  Serial.print(text);
}

// =================================================
// FIXED PWM RUN (10 s)
// =================================================

void startRun(int pwm) {
  runPwm = constrain(pwm, -255, 255);
  setMotor(ENL, IN1, IN2, runPwm);
  setMotor(ENR, IN3, IN4, runPwm);
  mode = RUN;
  runStart = millis();
  lastPrint = millis();
  lastCountL = encL.read();
  lastCountR = encR.read();
  Serial.println();
  Serial.print("Both motors at PWM ");
  Serial.print(runPwm);
  Serial.println(" for 10 s (x = stop)");
}

void runLoop() {
  uint32_t now = millis();

  // Every 0.5 s: rpm from the counts of the last 0.5 s
  if (now - lastPrint >= 500) {
    float seconds = (now - lastPrint) / 1000.0;
    long countL = encL.read();
    long countR = encR.read();
    float rpmL = ((countL - lastCountL) / cprL) * (60.0 / seconds);
    float rpmR = ((countR - lastCountR) / cprR) * (60.0 / seconds);
    lastCountL = countL;
    lastCountR = countR;
    lastPrint = now;

    Serial.print("PWM ");
    Serial.print(runPwm);
    Serial.print(":  left ");
    Serial.print(rpmL, 0);
    Serial.print(" rpm   right ");
    Serial.print(rpmR, 0);
    Serial.println(" rpm");
  }

  if (now - runStart >= 10000) {
    stopMotors();
    mode = IDLE;
    Serial.println("Stopped");
  }
}

// =================================================
// MOTORS
// =================================================

// Same as the cart: pwm from -255 (full backward) to 255 (full forward), 0 = brake
void setMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(en, pwm);
  }
  else if (pwm < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(en, -pwm);
  }
  else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(en, 255);
  }
}

void stopMotors() {
  setMotor(ENL, IN1, IN2, 0);
  setMotor(ENR, IN3, IN4, 0);
}

// Driver off: the wheels turn freely (for turning them by hand)
void freeMotors() {
  analogWrite(ENL, 0);
  analogWrite(ENR, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// =================================================
// COMMANDS
// =================================================

void readCommand() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    lastCmdChar = millis();
    if (c == '\n' || c == '\r') {
      runCommand();
    }
    else if (cmdIndex < 15) {
      cmd[cmdIndex] = c;
      cmdIndex++;
    }
  }
  // Serial Monitor set to "No line ending": run the command after a short pause
  if (cmdIndex > 0 && millis() - lastCmdChar > 300) {
    runCommand();
  }
}

void runCommand() {
  if (cmdIndex == 0) {
    return; // Empty line
  }
  cmd[cmdIndex] = '\0';
  cmdIndex = 0;
  char first = cmd[0];

  // c: start the counting test, or end it if it is running
  if (first == 'c' || first == 'C') {
    if (mode == COUNTING) {
      endCounting();
    }
    else {
      stopMotors();
      startCounting();
    }
    return;
  }

  // Any other command first stops the motors
  stopMotors();
  mode = IDLE;

  if (first == 's' || first == 'S') {
    startSweep();
  }
  else if (first == 'x' || first == 'X') {
    Serial.println("Stopped");
  }
  else if (first == '-' || (first >= '0' && first <= '9')) {
    int pwm = atoi(cmd);
    if (pwm == 0) {
      Serial.println("Stopped");
    }
    else {
      startRun(pwm);
    }
  }
  else {
    printHelp();
  }
}

void printHelp() {
  Serial.println();
  Serial.println("RPM test. WHEELS OFF THE GROUND. Type a command and press Enter:");
  Serial.println("  c        step 1: counting test (turn each wheel 10 times by hand, then c again)");
  Serial.println("  s        step 2: speed test at PWM 50, 100, 150, 200, 255");
  Serial.println("  150      both motors at PWM 150 for 10 s (-150 = backward)");
  Serial.println("  x        stop");
  Serial.println();
}
