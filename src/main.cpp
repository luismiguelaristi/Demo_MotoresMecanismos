#include <Arduino.h>
#include <Servo.h>
#include <Stepper.h>

// CNC Shield V3 (UNO) pins for A4988 drivers.
constexpr uint8_t X_STEP_PIN = 2;
constexpr uint8_t Y_STEP_PIN = 3;
constexpr uint8_t X_DIR_PIN = 5;
constexpr uint8_t Y_DIR_PIN = 6;
constexpr uint8_t STEPPER_ENABLE_PIN = 8;

// Recommended pulse timing for reliable manual testing.
constexpr uint16_t STEP_PULSE_US = 700;

// A4988 setup for this shield: 200 step/rev motor, 1/2 microstepping.
// If you change the M0/M1/M2 jumpers, update this multiplier accordingly.
constexpr int32_t STEPS_PER_REV_A4988 = 200L * 2L;

// 28BYJ48 + ULN driver setup.
constexpr int32_t STEPS_PER_REV_28BYJ48 = 2048L;

// 28BYJ48 #1 recommended pins.
constexpr uint8_t B1_IN1_PIN = A0;
constexpr uint8_t B1_IN2_PIN = A1;
constexpr uint8_t B1_IN3_PIN = A2;
constexpr uint8_t B1_IN4_PIN = A3;

// 28BYJ48 #2 recommended pins.
constexpr uint8_t B2_IN1_PIN = A4;
constexpr uint8_t B2_IN2_PIN = A5;
constexpr uint8_t B2_IN3_PIN = 9;
constexpr uint8_t B2_IN4_PIN = 10;

// Servo signal pins (power servos from an external 5V supply).
constexpr uint8_t SERVO1_PIN = 11;
constexpr uint8_t SERVO2_PIN = 12;

Servo servo1;
Servo servo2;

// Pin order follows the ULN board IN1..IN4 order for each motor.
Stepper byjMotor1(STEPS_PER_REV_28BYJ48, B1_IN1_PIN, B1_IN3_PIN, B1_IN2_PIN, B1_IN4_PIN);
Stepper byjMotor2(STEPS_PER_REV_28BYJ48, B2_IN1_PIN, B2_IN3_PIN, B2_IN2_PIN, B2_IN4_PIN);

int servo1Angle = 90;
int servo2Angle = 90;

void printBanner();
void printHelp();
void processCommand(String line);
bool parseNumberToken(const String& token, float& valueOut);
void setA4988Enabled(bool enabled);
void moveA4988Axis(uint8_t stepPin, uint8_t dirPin, float degrees);
void moveByjMotor(Stepper& motor, float degrees, uint8_t in1Pin, uint8_t in2Pin, uint8_t in3Pin, uint8_t in4Pin);
void releaseByjMotor(uint8_t in1Pin, uint8_t in2Pin, uint8_t in3Pin, uint8_t in4Pin);
long degreesToA4988Steps(float degrees);
long degreesToByjSteps(float degrees);

void setup() {
  Serial.begin(115200);

  pinMode(X_STEP_PIN, OUTPUT);
  pinMode(Y_STEP_PIN, OUTPUT);
  pinMode(X_DIR_PIN, OUTPUT);
  pinMode(Y_DIR_PIN, OUTPUT);
  pinMode(STEPPER_ENABLE_PIN, OUTPUT);
  pinMode(B1_IN1_PIN, OUTPUT);
  pinMode(B1_IN2_PIN, OUTPUT);
  pinMode(B1_IN3_PIN, OUTPUT);
  pinMode(B1_IN4_PIN, OUTPUT);
  pinMode(B2_IN1_PIN, OUTPUT);
  pinMode(B2_IN2_PIN, OUTPUT);
  pinMode(B2_IN3_PIN, OUTPUT);
  pinMode(B2_IN4_PIN, OUTPUT);

  setA4988Enabled(false);
  releaseByjMotor(B1_IN1_PIN, B1_IN2_PIN, B1_IN3_PIN, B1_IN4_PIN);
  releaseByjMotor(B2_IN1_PIN, B2_IN2_PIN, B2_IN3_PIN, B2_IN4_PIN);

  byjMotor1.setSpeed(10);
  byjMotor2.setSpeed(10);

  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo1.write(servo1Angle);
  servo2.write(servo2Angle);

  printBanner();
  printHelp();
}

void loop() {
  if (!Serial.available()) {
    return;
  }

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) {
    return;
  }

  processCommand(line);
}

void printBanner() {
  Serial.println();
  Serial.println(F("=== Motor Tester: UNO + CNC Shield V3 ==="));
  Serial.println(F("A4988 motors on X and Y sockets"));
  Serial.println(F("2x 28BYJ48 via external ULN2803/ULN2003 boards"));
  Serial.println(F("2x Servo motors"));
  Serial.println();

  Serial.println(F("Recommended connections:"));
  Serial.println(F("- CNC Shield X: NEMA17 #1 + A4988 (already on shield)"));
  Serial.println(F("- CNC Shield Y: NEMA17 #2 + A4988 (already on shield)"));
  Serial.println(F("- 28BYJ48 #1 ULN IN1/IN2/IN3/IN4 -> A0/A1/A2/A3"));
  Serial.println(F("- 28BYJ48 #2 ULN IN1/IN2/IN3/IN4 -> A4/A5/D9/D10"));
  Serial.println(F("- Servo #1 signal -> D11"));
  Serial.println(F("- Servo #2 signal -> D12"));
  Serial.println(F("- IMPORTANT: Power servos and 28BYJ48 from external 5V"));
  Serial.println(F("- IMPORTANT: Join all grounds (UNO GND, shield GND, 5V supply GND)"));
  Serial.println();
}

void printHelp() {
  Serial.println(F("Commands (one per line):"));
  Serial.println(F("  HELP"));
  Serial.println(F("  X <deg>    -> move X-axis stepper by relative degrees"));
  Serial.println(F("  Y <deg>    -> move Y-axis stepper by relative degrees"));
  Serial.println(F("  B1 <deg>   -> move 28BYJ48 #1 by relative degrees"));
  Serial.println(F("  B2 <deg>   -> move 28BYJ48 #2 by relative degrees"));
  Serial.println(F("  S1 <deg>   -> set Servo #1 absolute angle (0..180)"));
  Serial.println(F("  S2 <deg>   -> set Servo #2 absolute angle (0..180)"));
  Serial.println(F("Examples:"));
  Serial.println(F("  X 90"));
  Serial.println(F("  Y -45"));
  Serial.println(F("  B1 180"));
  Serial.println(F("  S2 135"));
  Serial.println();
}

void processCommand(String line) {
  line.toUpperCase();
  line.trim();

  if (line.length() == 0) {
    Serial.println(F("Invalid command. Type HELP."));
    return;
  }

  int splitPos = line.indexOf(' ');
  String cmd = (splitPos < 0) ? line : line.substring(0, splitPos);

  if (cmd == "HELP") {
    printHelp();
    return;
  }

  if (splitPos < 0) {
    Serial.println(F("Missing value. Example: X 90"));
    return;
  }

  String valueToken = line.substring(splitPos + 1);
  valueToken.trim();
  if (valueToken.length() == 0) {
    Serial.println(F("Missing value. Example: X 90"));
    return;
  }

  float value = 0.0f;
  if (!parseNumberToken(valueToken, value)) {
    Serial.println(F("Invalid number. Example: X 90"));
    return;
  }

  if (cmd == "X") {
    moveA4988Axis(X_STEP_PIN, X_DIR_PIN, value);
    Serial.print(F("X moved by "));
    Serial.print(value, 2);
    Serial.println(F(" deg"));
    return;
  }

  if (cmd == "Y") {
    moveA4988Axis(Y_STEP_PIN, Y_DIR_PIN, value);
    Serial.print(F("Y moved by "));
    Serial.print(value, 2);
    Serial.println(F(" deg"));
    return;
  }

  if (cmd == "B1") {
    moveByjMotor(byjMotor1, value, B1_IN1_PIN, B1_IN2_PIN, B1_IN3_PIN, B1_IN4_PIN);
    Serial.print(F("B1 moved by "));
    Serial.print(value, 2);
    Serial.println(F(" deg"));
    return;
  }

  if (cmd == "B2") {
    moveByjMotor(byjMotor2, value, B2_IN1_PIN, B2_IN2_PIN, B2_IN3_PIN, B2_IN4_PIN);
    Serial.print(F("B2 moved by "));
    Serial.print(value, 2);
    Serial.println(F(" deg"));
    return;
  }

  if (cmd == "S1") {
    servo1Angle = constrain(static_cast<int>(value), 0, 180);
    servo1.write(servo1Angle);
    Serial.print(F("Servo S1 set to "));
    Serial.print(servo1Angle);
    Serial.println(F(" deg"));
    return;
  }

  if (cmd == "S2") {
    servo2Angle = constrain(static_cast<int>(value), 0, 180);
    servo2.write(servo2Angle);
    Serial.print(F("Servo S2 set to "));
    Serial.print(servo2Angle);
    Serial.println(F(" deg"));
    return;
  }

  Serial.println(F("Unknown command. Type HELP."));
}

bool parseNumberToken(const String& token, float& valueOut) {
  char valueBuffer[24];
  token.toCharArray(valueBuffer, sizeof(valueBuffer));

  char* endPtr = nullptr;
  valueOut = static_cast<float>(strtod(valueBuffer, &endPtr));
  if (endPtr == valueBuffer) {
    return false;
  }

  while (*endPtr == ' ' || *endPtr == '\t') {
    endPtr++;
  }

  return (*endPtr == '\0');
}

void moveA4988Axis(uint8_t stepPin, uint8_t dirPin, float degrees) {
  long steps = degreesToA4988Steps(degrees);
  if (steps == 0) {
    setA4988Enabled(false);
    return;
  }

  setA4988Enabled(true);

  bool dir = (steps >= 0);
  digitalWrite(dirPin, dir ? HIGH : LOW);
  steps = labs(steps);

  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(STEP_PULSE_US);
    digitalWrite(stepPin, LOW);
    delayMicroseconds(STEP_PULSE_US);
  }

  setA4988Enabled(false);
}

void setA4988Enabled(bool enabled) {
  // A4988 enable on CNC Shield V3 is active low.
  digitalWrite(STEPPER_ENABLE_PIN, enabled ? LOW : HIGH);
}

void moveByjMotor(Stepper& motor, float degrees, uint8_t in1Pin, uint8_t in2Pin, uint8_t in3Pin, uint8_t in4Pin) {
  long steps = degreesToByjSteps(degrees);
  if (steps == 0) {
    releaseByjMotor(in1Pin, in2Pin, in3Pin, in4Pin);
    return;
  }

  motor.step(static_cast<int>(steps));
  releaseByjMotor(in1Pin, in2Pin, in3Pin, in4Pin);
}

void releaseByjMotor(uint8_t in1Pin, uint8_t in2Pin, uint8_t in3Pin, uint8_t in4Pin) {
  digitalWrite(in1Pin, LOW);
  digitalWrite(in2Pin, LOW);
  digitalWrite(in3Pin, LOW);
  digitalWrite(in4Pin, LOW);
}

long degreesToA4988Steps(float degrees) {
  return lroundf((degrees * static_cast<float>(STEPS_PER_REV_A4988)) / 360.0f);
}

long degreesToByjSteps(float degrees) {
  return lroundf((degrees * static_cast<float>(STEPS_PER_REV_28BYJ48)) / 360.0f);
}