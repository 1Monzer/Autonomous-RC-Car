/* Project: Autonomous RC Car
 * Author: Monzer Sharabe
 * Date: Oct 2025
 * Controller_Nano.ino
 */
#include <SPI.h>
#include <Wire.h>
#include <nRF24L01.h>
#include <RF24.h>

//Radio Configuration
RF24 radio(7, 8);
const byte address[6] = "64241";
//Format: {PWM_A, DIG_A, PWM_B, DIG_B}
const uint8_t Right_MotorDriver[] = { 5, 4, 3, A4 };
const uint8_t Left_MotorDriver[] = { 6, A1, 9, A0 };
//Control Pins
const uint8_t sleepPin = A5;
const uint8_t RightMotors_Fault = A2;
const uint8_t LeftMotors_Fault = A3;
const uint8_t FaultLed = 2;  //Fault LED

//Joystick & Timeout Configuration
const int16_t JoystickMin = 200;
const int16_t JoystickMax = 800;
const uint16_t TimeOut = 1000;
byte JoystickHorn;
//Variables
uint8_t Potentiometer_Speed = 0;
uint8_t AutodriveState = 0;
//0 = Manual, 1 = Autodrive
uint8_t RadioAuto_cmd = 0;
uint8_t TiltMode = 6;
uint32_t LastPacketTime = 0;
const byte Buzzer_Pin = 10;
unsigned long Horn_StartTime = 0;
const unsigned long Horn_MinDur = 300;  //Minimum horn duration.
bool Horn_IsActive = false;

enum MotorDirection {
  DIR_STOP,
  DIR_FORWARD,
  DIR_BACKWARD,
  DIR_LEFT,
  DIR_RIGHT
};

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);

  pinMode(FaultLed, OUTPUT);
  digitalWrite(FaultLed, LOW);
  pinMode(Buzzer_Pin, OUTPUT);
  pinMode(sleepPin, OUTPUT);
  pinMode(LeftMotors_Fault, INPUT_PULLUP);
  pinMode(RightMotors_Fault, INPUT_PULLUP);

  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(Right_MotorDriver[i], OUTPUT);
    pinMode(Left_MotorDriver[i], OUTPUT);
    digitalWrite(Right_MotorDriver[i], LOW);
    digitalWrite(Left_MotorDriver[i], LOW);
  }

  //Radio Setup
  radio.begin();
  radio.setPALevel(RF24_PA_HIGH);
  radio.setDataRate(RF24_250KBPS);
  radio.setChannel(100);
  radio.openReadingPipe(0, address);
  radio.startListening();

  toggleMotorSleep(true);
}

void loop() {
  if (checkFault()) return;

  if (radio.available()) {
    processRadioPacket();
  } else if (AutodriveState == 0 && LastPacketTime != 0) {
    //Timeout if no received data for more than 1 second.
    if (millis() - LastPacketTime > TimeOut) {
      executeMotorCommand(DIR_STOP, 0);
      toggleMotorSleep(true);
      LastPacketTime = 0;
    }
  }

  //Handle Autodrive Commands
  if (Serial.available()) {
    processSerialCommands();
  }

  if (Horn_IsActive) {
    if (JoystickHorn != 2 && (millis() - Horn_StartTime >= Horn_MinDur)) {
      noTone(Buzzer_Pin);
      Horn_IsActive = false;
    }
  }
}

bool checkFault() {
  //If any fault in the motor drivers is detected, stop the motors and turn on the Fault LED.
  if (digitalRead(LeftMotors_Fault) == LOW || digitalRead(RightMotors_Fault) == LOW) {
    digitalWrite(FaultLed, HIGH);
    executeMotorCommand(DIR_STOP, 0);
    return true;
  }
  digitalWrite(FaultLed, LOW);
  return false;
}

void processRadioPacket() {
  int16_t packetData[6];
  radio.read(&packetData, sizeof(packetData));
  LastPacketTime = millis();

  int16_t xAxis = packetData[0];
  int16_t yAxis = packetData[1];
  RadioAuto_cmd = packetData[2];
  Potentiometer_Speed = packetData[3];
  TiltMode = packetData[4];
  JoystickHorn = packetData[5];

  manageAutodriveState();

  if (AutodriveState == 0) {
    if (TiltMode == 6) {
      processJoystick(xAxis, yAxis, Potentiometer_Speed);
    } else {
      processTilt(TiltMode, Potentiometer_Speed);
    }
  }

  if (JoystickHorn == 2) {
    if (!Horn_IsActive) {
      tone(Buzzer_Pin, 440);
      Horn_IsActive = true;
    }
    Horn_StartTime = millis();
  }
}

void manageAutodriveState() {
  if (RadioAuto_cmd == 1 && AutodriveState == 0) {
    executeMotorCommand(DIR_STOP, 0);
    Serial.write(9);  //9 means Autodrive is activated.
    AutodriveState = 1;
  }
  // Transition FROM Autodrive
  else if (RadioAuto_cmd == 0 && AutodriveState == 1) {
    Serial.write(8);  //8 means Autodrive is disabled.
    executeMotorCommand(DIR_STOP, 0);
    AutodriveState = 0;
  }
}

void processSerialCommands() {
  while (Serial.available()) {
    char cmd = Serial.read();
    if (AutodriveState == 1) {
      switch (cmd) {
        case 2: executeMotorCommand(DIR_FORWARD, Potentiometer_Speed); break;
        case 6: executeMotorCommand(DIR_LEFT, Potentiometer_Speed); break;
        case 7: executeMotorCommand(DIR_RIGHT, Potentiometer_Speed); break;
        case 4: executeMotorCommand(DIR_STOP, 0); break;
      }
    }
  }
}

void processJoystick(int16_t xAxis, int16_t yAxis, uint8_t speed) {
  toggleMotorSleep(false);
  if (xAxis < JoystickMin) executeMotorCommand(DIR_BACKWARD, speed);
  else if (xAxis > JoystickMax) executeMotorCommand(DIR_FORWARD, speed);
  else if (yAxis < JoystickMin) executeMotorCommand(DIR_LEFT, speed);
  else if (yAxis > JoystickMax) executeMotorCommand(DIR_RIGHT, speed);
  else executeMotorCommand(DIR_STOP, 0);
}

void processTilt(uint8_t tVal, uint8_t speed) {
  toggleMotorSleep(false);
  switch (tVal) {
    case 1: executeMotorCommand(DIR_FORWARD, speed); break;
    case 2: executeMotorCommand(DIR_BACKWARD, speed); break;
    case 3: executeMotorCommand(DIR_RIGHT, speed); break;
    case 4: executeMotorCommand(DIR_LEFT, speed); break;
    default: executeMotorCommand(DIR_STOP, 0); break;
  }
}

void executeMotorCommand(MotorDirection dir, uint8_t speed) {
  uint8_t invSpeed = 255 - speed;
  switch (dir) {
    case DIR_STOP:
      SetMotorState(0, LOW, 0, LOW, 0, LOW, 0, LOW);
      break;
    case DIR_FORWARD:
      SetMotorState(invSpeed, HIGH, invSpeed, HIGH, speed, LOW, speed, LOW);
      break;
    case DIR_BACKWARD:
      SetMotorState(speed, LOW, speed, LOW, invSpeed, HIGH, invSpeed, HIGH);
      break;
    case DIR_LEFT:
      SetMotorState(invSpeed, HIGH, invSpeed, HIGH, invSpeed, HIGH, invSpeed, HIGH);
      break;
    case DIR_RIGHT:
      SetMotorState(speed, LOW, speed, LOW, speed, LOW, speed, LOW);
      break;
  }
}

void SetMotorState(uint8_t m1_1, uint8_t m1_2, uint8_t m1_3, uint8_t m1_4,
                   uint8_t m2_1, uint8_t m2_2, uint8_t m2_3, uint8_t m2_4) {
  analogWrite(Right_MotorDriver[0], m1_1);
  digitalWrite(Right_MotorDriver[1], m1_2);
  analogWrite(Right_MotorDriver[2], m1_3);
  digitalWrite(Right_MotorDriver[3], m1_4);

  analogWrite(Left_MotorDriver[0], m2_1);
  digitalWrite(Left_MotorDriver[1], m2_2);
  analogWrite(Left_MotorDriver[2], m2_3);
  digitalWrite(Left_MotorDriver[3], m2_4);
}

inline void toggleMotorSleep(bool enable) {
  digitalWrite(sleepPin, enable ? LOW : HIGH);
}
