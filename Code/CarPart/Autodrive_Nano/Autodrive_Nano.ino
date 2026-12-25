/* Project: Autonomous RC Car
 * Author: Monzer Sharabe
 * Date: Oct 2025
 * Autodrive_Nano.ino
 */
#include <SPI.h>
#include <Wire.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <NewPing.h>

//Radio Configuration
RF24 radio(8, 7);
const byte address[6] = "73624";
//Ultrasonic Sensors Configuration
#define Sensors 5
#define MaxDistance 60       //Maximum read distance is 60 to reduce reading & reaction time for each sensor.
#define Sensors_Interval 15  //15ms delay between each sensor to prevent crosstalk.

NewPing sonar[Sensors] = {
  NewPing(A3, A2, MaxDistance),  //Sensor 0 (Front)
  NewPing(A5, A4, MaxDistance),  //Sensor 1 (Front Left)
  NewPing(A1, A0, MaxDistance),  //Sensor 2 (Front Right)
  NewPing(4, 5, MaxDistance),    //Sensor 3 (Left)
  NewPing(10, 9, MaxDistance)    //Sensor 4 (Right)
};

volatile int distances[Sensors];
unsigned long pingTimer[Sensors];
const int FS_DIST = 35;   //Front sensor stop threshold (cm), this has been set to 35 to give enough time for the sensors to react.
const int FLR_DIST = 25;  //Front Left & Right sensor stop threshold (cm), this has been set to 25 because the sensors are places diagonally.

//Variables
//Used volatile for values that change outside of the loop, so the complier doesnt just cache them.
volatile unsigned long PulseCount_Right = 0;
volatile unsigned long PulseCount_Left = 0;
unsigned int RightRPM = 0;
unsigned int LeftRPM = 0;
unsigned long lastRpmCalcTime = 0;
const int pulsesPerRevolution = 20;  //Amount of holes in the RPM disc.
const int Autodrive_LED = 6;

enum AutoState { STATE_OFF = 1,
                 STATE_DRIVING = 2,
                 STATE_OBSTACLE = 3,
                 STATE_TURNING = 4 };
int currentAutoState = STATE_OFF;
unsigned long obstacleTimer = 0;
int turnDirection = 4;  //Starting direction is STOP.

//Serial Variables
byte lastSentCommand = 0;
unsigned long lastCommandTime = 0;
const int interval = 15;  //15ms interval prevents flooding the motor controllers serial buffer.

//Battery voltage divider pin.
const byte BATT_PIN = A6;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  pinMode(Autodrive_LED, OUTPUT);

  //RPM Configuration
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), countPulseLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(3), countPulseRight, RISING);

  //Radio Setup
  if (radio.begin()) {
    radio.openWritingPipe(address);
    radio.setPALevel(RF24_PA_HIGH);
    radio.setDataRate(RF24_250KBPS);
    radio.setChannel(110);  //Channel set to 110 to avoid interference with WIFI & Motor Controller receive channel (ch100).
    radio.stopListening();
  }

  //Stagger sonar ping timings.
  pingTimer[0] = millis() + 75;
  for (uint8_t i = 1; i < Sensors; i++) {
    pingTimer[i] = pingTimer[i - 1] + Sensors_Interval;
  }
}

void loop() {
  processSerialInput();  //Read Commands
  calculateRPM();        //Calculate Speed
  ReadSensors();         //Read Sensors
  runAutodriveLogic();   //Decide Motion & Send Command
  TransmitData();        //Send Data
}

void sendCommand(byte cmd) {
  //Only send if the command changed or if its been a while (interval).
  //This prevents flooding the Motor Controller buffer.
  if (cmd != lastSentCommand || (millis() - lastCommandTime > interval)) {
    Serial.write(cmd);
    lastSentCommand = cmd;
    lastCommandTime = millis();
  }
}

void ReadSensors() {
  for (uint8_t i = 0; i < Sensors; i++) {
    if (millis() >= pingTimer[i]) {
      pingTimer[i] += Sensors_Interval * Sensors;
      int dist = sonar[i].ping_cm();
      if (dist == 0) dist = MaxDistance;  //NewPing returns 0 if no echo is received. We treat this as a clear path (MaxDistance) to avoid false-positive stops.
      distances[i] = dist;
    }
  }
}

void runAutodriveLogic() {
  digitalWrite(Autodrive_LED, (currentAutoState != STATE_OFF) ? HIGH : LOW);  //If Autodrive mode is ON, turn on LED.
  if (currentAutoState == STATE_OFF) return;

  //State: Driving
  if (currentAutoState == STATE_DRIVING) {
    bool blocked = (distances[0] < FS_DIST) || (distances[1] < FLR_DIST) || (distances[2] < FLR_DIST);

    if (blocked) {
      sendCommand(4);  //Stop
      obstacleTimer = millis();
      currentAutoState = STATE_OBSTACLE;
    } else {
      sendCommand(2);  //Forward
    }
  }

  //State: Waiting
  else if (currentAutoState == STATE_OBSTACLE) {
    if (millis() - obstacleTimer > 70) {
      //Pick direction with more space
      if (distances[4] < distances[3]) turnDirection = 6;  // Turn Left
      else turnDirection = 7;                              // Turn Right
      currentAutoState = STATE_TURNING;
    }
  }

  //State: Turning
  else if (currentAutoState == STATE_TURNING) {
    bool frontClear = distances[0] >= FS_DIST;
    bool flClear = distances[1] >= FLR_DIST;
    bool frClear = distances[2] >= FLR_DIST;
    if (frontClear && flClear && frClear) {
      sendCommand(4);  //Stop turning
      currentAutoState = STATE_DRIVING;
    } else {
      sendCommand(turnDirection);
    }
  }
}

void processSerialInput() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 9) currentAutoState = STATE_DRIVING;
    else if (c == 8) {
      currentAutoState = STATE_OFF;
      sendCommand(4);  //Stop
    }
  }
}

void calculateRPM() {
  if (millis() - lastRpmCalcTime >= 1000) {
    noInterrupts();
    unsigned long p1 = PulseCount_Right;
    unsigned long p2 = PulseCount_Left;
    PulseCount_Right = 0;
    PulseCount_Left = 0;
    interrupts();
    RightRPM = (p1 * 60) / pulsesPerRevolution;
    LeftRPM = (p2 * 60) / pulsesPerRevolution;
    lastRpmCalcTime = millis();
  }
}

//Convert battery voltage to percentage (0–100%).
//Voltage divider: R1=1.6k, R2=1.6k.
//870 raw ADC value equals ~8.5v (Full 2 18650 batteries), 573 equals ~5.6V (empty).
int getBatteryPercent() {
  int raw = analogRead(BATT_PIN);
  if (raw < 573 || raw > 870) return -1;
  long pct = (long)(raw - 573) * 100 / 287;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (int)pct;
}

void TransmitData() {
  int16_t data[8] = {
    (int16_t)LeftRPM, (int16_t)RightRPM,
    (int16_t)distances[0], (int16_t)distances[1], (int16_t)distances[2],
    (int16_t)distances[3], (int16_t)distances[4], (int16_t)getBatteryPercent()
  };
  radio.write(&data, sizeof(data));
}

void countPulseRight() {
  PulseCount_Right++;
}
void countPulseLeft() {
  PulseCount_Left++;
}
