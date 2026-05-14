#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// =====================================
// PCA9685 SETUP
// =====================================
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);
#define SERVO_FREQ 50

// =====================================
// PCA9685 CHANNEL ASSIGNMENTS
// Change these if your servo ports differ
// =====================================
#define BASE_SERVO_CH      0
#define SHOULDER_SERVO_CH  1
#define ELBOW_SERVO_CH     2
#define GRIPPER_SERVO_CH   3

// =====================================
// JOYSTICK CONNECTIONS USING P18
// P18 pin 11 = A3
// P18 pin 10 = A4
// =====================================
#define JOY_X A3   // VRx -> P18 pin 11
#define JOY_Y A4   // VRy -> P18 pin 10

// =====================================
// INITIAL SERVO ANGLES
// =====================================
int baseAngle = 90;
int shoulderAngle = 90;
int elbowAngle = 90;
int gripperAngle = 90;

// =====================================
// GRIPPER PRESET ANGLES
// =====================================
const int gripperOpenAngle  = 90;
const int gripperCloseAngle = 30;

// =====================================
// SAFE LIMITS
// =====================================
const int BASE_MIN = 0;
const int BASE_MAX = 180;

const int SHOULDER_MIN = 15;
const int SHOULDER_MAX = 165;

const int ELBOW_MIN = 15;
const int ELBOW_MAX = 165;

const int GRIPPER_MIN = 10;
const int GRIPPER_MAX = 120;

// =====================================
// SERVO PULSE LIMITS
// Calibrate if needed
// =====================================
const int SERVOMIN = 110;
const int SERVOMAX = 510;

// =====================================
// SERVO DIRECTION FLAGS
// Change true if any servo moves opposite
// =====================================
bool invertBase = false;
bool invertShoulder = false;
bool invertElbow = false;
bool invertGripper = false;

// =====================================
// JOYSTICK CALIBRATION
// Start with these; update later if needed
// =====================================
int joystickCenterX = 512;
int joystickCenterY = 512;
const int deadBand = 80;
const int stepSize = 1;
unsigned long lastJoystickUpdate = 0;
const int joystickInterval = 20;

// =====================================
// SERIAL COMMAND BUFFER
// =====================================
String command = "";

// =====================================
// FUNCTION DECLARATION
// =====================================
void processCommand(String cmd);

// =====================================
// ANGLE TO PULSE
// =====================================
int angleToPulse(int angle) {
  return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

// =====================================
// APPLY DIRECTION
// =====================================
int applyDirection(int angle, bool invertFlag) {
  angle = constrain(angle, 0, 180);
  if (invertFlag) {
    angle = 180 - angle;
  }
  return angle;
}

// =====================================
// SET SERVO ANGLE
// =====================================
void setServoAngle(uint8_t channel, int angle, bool invertFlag = false) {
  int correctedAngle = applyDirection(angle, invertFlag);
  int pulse = angleToPulse(correctedAngle);
  pca.setPWM(channel, 0, pulse);
}

// =====================================
// SMOOTH SERVO MOVEMENT
// =====================================
void moveServoSmooth(uint8_t channel, int &currentAngle, int targetAngle, bool invertFlag = false, int stepDelay = 10) {
  targetAngle = constrain(targetAngle, 0, 180);

  if (currentAngle < targetAngle) {
    for (int a = currentAngle; a <= targetAngle; a++) {
      setServoAngle(channel, a, invertFlag);
      delay(stepDelay);
    }
  } else {
    for (int a = currentAngle; a >= targetAngle; a--) {
      setServoAngle(channel, a, invertFlag);
      delay(stepDelay);
    }
  }

  currentAngle = targetAngle;
}

// =====================================
// INITIALIZE ARM POSITION
// =====================================
void initializeServos() {
  setServoAngle(BASE_SERVO_CH, baseAngle, invertBase);
  delay(300);

  setServoAngle(SHOULDER_SERVO_CH, shoulderAngle, invertShoulder);
  delay(300);

  setServoAngle(ELBOW_SERVO_CH, elbowAngle, invertElbow);
  delay(300);

  setServoAngle(GRIPPER_SERVO_CH, gripperAngle, invertGripper);
  delay(300);
}

// =====================================
// JOYSTICK CONTROL FOR SHOULDER & ELBOW
// =====================================
void handleJoystick() {
  if (millis() - lastJoystickUpdate < joystickInterval) return;
  lastJoystickUpdate = millis();

  int xValue = analogRead(JOY_X);
  int yValue = analogRead(JOY_Y);

  // Shoulder control with X-axis
  if (xValue > joystickCenterX + deadBand) {
    shoulderAngle += stepSize;
  } 
  else if (xValue < joystickCenterX - deadBand) {
    shoulderAngle -= stepSize;
  }

  // Elbow control with Y-axis
  if (yValue > joystickCenterY + deadBand) {
    elbowAngle += stepSize;
  } 
  else if (yValue < joystickCenterY - deadBand) {
    elbowAngle -= stepSize;
  }

  shoulderAngle = constrain(shoulderAngle, SHOULDER_MIN, SHOULDER_MAX);
  elbowAngle = constrain(elbowAngle, ELBOW_MIN, ELBOW_MAX);

  setServoAngle(SHOULDER_SERVO_CH, shoulderAngle, invertShoulder);
  setServoAngle(ELBOW_SERVO_CH, elbowAngle, invertElbow);
}

// =====================================
// READ SERIAL COMMAND
// =====================================
void readSerialCommand() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (command.length() > 0) {
        processCommand(command);
        command = "";
      }
    } else {
      command += c;
    }
  }
}

// =====================================
// PROCESS COMMANDS
// Supported:
// 90
// base 120
// open
// close
// grip 60
// status
// testbase
// centerjoy
// =====================================
void processCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();

  if (cmd.length() == 0) return;

  if (cmd == "open") {
    int target = constrain(gripperOpenAngle, GRIPPER_MIN, GRIPPER_MAX);
    moveServoSmooth(GRIPPER_SERVO_CH, gripperAngle, target, invertGripper, 8);
    Serial.println("Gripper opened");
    return;
  }

  if (cmd == "close") {
    int target = constrain(gripperCloseAngle, GRIPPER_MIN, GRIPPER_MAX);
    moveServoSmooth(GRIPPER_SERVO_CH, gripperAngle, target, invertGripper, 8);
    Serial.println("Gripper closed");
    return;
  }

  if (cmd == "status") {
    Serial.print("Base: ");
    Serial.print(baseAngle);
    Serial.print(" | Shoulder: ");
    Serial.print(shoulderAngle);
    Serial.print(" | Elbow: ");
    Serial.print(elbowAngle);
    Serial.print(" | Gripper: ");
    Serial.print(gripperAngle);
    Serial.print(" | JoyX: ");
    Serial.print(analogRead(JOY_X));
    Serial.print(" | JoyY: ");
    Serial.println(analogRead(JOY_Y));
    return;
  }

  if (cmd == "testbase") {
    Serial.println("Testing base servo...");
    moveServoSmooth(BASE_SERVO_CH, baseAngle, 30, invertBase, 10);
    delay(500);
    moveServoSmooth(BASE_SERVO_CH, baseAngle, 150, invertBase, 10);
    delay(500);
    moveServoSmooth(BASE_SERVO_CH, baseAngle, 90, invertBase, 10);
    Serial.println("Base test complete");
    return;
  }

  if (cmd == "centerjoy") {
    joystickCenterX = analogRead(JOY_X);
    joystickCenterY = analogRead(JOY_Y);

    Serial.print("Joystick center saved. X=");
    Serial.print(joystickCenterX);
    Serial.print(" Y=");
    Serial.println(joystickCenterY);
    return;
  }

  if (cmd.startsWith("base ")) {
    String valuePart = cmd.substring(5);
    int angle = valuePart.toInt();

    if (angle >= BASE_MIN && angle <= BASE_MAX) {
      moveServoSmooth(BASE_SERVO_CH, baseAngle, angle, invertBase, 10);
      Serial.print("Base moved to: ");
      Serial.println(baseAngle);
    } else {
      Serial.println("Invalid base angle. Enter 0 to 180.");
    }
    return;
  }

  if (cmd.startsWith("grip ")) {
    String valuePart = cmd.substring(5);
    int angle = valuePart.toInt();

    if (angle >= GRIPPER_MIN && angle <= GRIPPER_MAX) {
      moveServoSmooth(GRIPPER_SERVO_CH, gripperAngle, angle, invertGripper, 8);
      Serial.print("Gripper moved to: ");
      Serial.println(gripperAngle);
    } else {
      Serial.println("Invalid gripper angle.");
    }
    return;
  }

  bool isNumber = true;
  for (int i = 0; i < cmd.length(); i++) {
    if (!isDigit(cmd[i])) {
      isNumber = false;
      break;
    }
  }

  if (isNumber) {
    int angle = cmd.toInt();

    if (angle >= BASE_MIN && angle <= BASE_MAX) {
      moveServoSmooth(BASE_SERVO_CH, baseAngle, angle, invertBase, 10);
      Serial.print("Base moved to: ");
      Serial.println(baseAngle);
    } else {
      Serial.println("Invalid base angle. Enter 0 to 180.");
    }
    return;
  }

  Serial.println("Unknown command");
  Serial.println("Use: 90 | base 120 | open | close | grip 60 | status | testbase | centerjoy");
}

// =====================================
// SETUP
// =====================================
void setup() {
  Serial.begin(9600);
  Wire.begin();

  pca.begin();
  pca.setPWMFreq(SERVO_FREQ);

  delay(1000);

  initializeServos();

  Serial.println("Robotic Arm Ready");
  Serial.println("Joystick connected on P18:");
  Serial.println("  VRx -> A3 (P18 pin 11)");
  Serial.println("  VRy -> A4 (P18 pin 10)");
  Serial.println("Commands:");
  Serial.println("  90");
  Serial.println("  base 120");
  Serial.println("  open");
  Serial.println("  close");
  Serial.println("  grip 60");
  Serial.println("  status");
  Serial.println("  testbase");
  Serial.println("  centerjoy");
  Serial.println("Keep joystick at center and type 'centerjoy' once after startup.");
}

// =====================================
// LOOP
// =====================================
void loop() {
  handleJoystick();
  readSerialCommand();
}