/* Project: Autonomous RC Car
 * Author: Monzer Sharabe
 * Date: Oct 2025
 * Remote_Nano.ino
 */
//Libraries
#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

//Tilt Sensor instalization
#define MPU_ADDR 0x68  //MPU6050 I2C addres

//Radio instalization
RF24 radio(9, 8);
const byte addressrx[6] = "64241";
const byte addresstx[6] = "73624";
unsigned long lastRxTime = 0;
const unsigned int Radio_Timeout = 2000;

//Screen instalization
#define TFT_CS A0
#define TFT_DC 6
#define TFT_RST 10
Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);

//Bitmaps
static const unsigned char PROGMEM image_arrow_left_a[] = { 0x20, 0x40, 0xfe, 0x40, 0x20 };
static const unsigned char PROGMEM image_arrow_diagnal_left_bits[] = { 0xff, 0x00, 0xff, 0x00, 0xf0, 0x00, 0xf0, 0x00, 0xcc, 0x00, 0xcc, 0x00, 0xc3, 0x00, 0xc3, 0x00, 0x00, 0xc0, 0x00, 0xc0 };
static const unsigned char PROGMEM image_arrow_diagonal_right_up_bits[] = { 0x78, 0x18, 0x28, 0x48, 0x80 };
static const unsigned char PROGMEM image_arrow_diagonal_left_up_bits[] = { 0xf0, 0xc0, 0xa0, 0x90, 0x08 };
static const unsigned char PROGMEM image_arrow_right_bits[] = { 0x08, 0x04, 0xfe, 0x04, 0x08 };
static const unsigned char PROGMEM Other_cover_up[] = { 0xe0, 0x00, 0x38, 0x00, 0x0c, 0x00, 0x06, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00, 0x80, 0x00, 0x80 };
static const unsigned char PROGMEM coverup_bits[] = { 0x03, 0x80, 0x0e, 0x00, 0x18, 0x00, 0x30, 0x00, 0x60, 0x00, 0x40, 0x00, 0x80, 0x00, 0x80, 0x00 };
static const unsigned char PROGMEM image_imgbitmap_png_bits[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7f, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0xc0, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x03, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x70, 0x00, 0x00, 0x70, 0x00, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x01, 0x80, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x40, 0x03, 0xff, 0xfe, 0x00, 0x10, 0x00, 0x00, 0x60, 0x3e, 0x00, 0x03, 0xe0, 0x10, 0x00, 0x00, 0x60, 0xe0, 0x00, 0x00, 0x38, 0x30, 0x00, 0x00, 0x21, 0x80, 0x00, 0x00, 0x0c, 0x20, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x06, 0x20, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x02, 0x20, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x02, 0x60, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00, 0x02, 0xe0, 0x00, 0x00, 0x7a, 0x00, 0x00, 0x00, 0x02, 0xf0, 0x00, 0x00, 0xdb, 0x00, 0x00, 0x00, 0x02, 0xd8, 0x00, 0x01, 0x95, 0x00, 0x00, 0x00, 0x07, 0xec, 0x00, 0x06, 0x75, 0x00, 0x00, 0x00, 0x05, 0x73, 0x00, 0x04, 0xf5, 0x00, 0x00, 0x00, 0x05, 0x79, 0x00, 0x05, 0x37, 0x80, 0x00, 0x00, 0x07, 0x67, 0x80, 0x06, 0x32, 0x80, 0x00, 0x00, 0x0e, 0x63, 0x00, 0x00, 0x32, 0x8f, 0xff, 0xff, 0x8a, 0x60, 0x00, 0x00, 0x32, 0xfc, 0x00, 0x00, 0xfa, 0x60, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00, 0x06, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x06, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x29, 0x00, 0x00, 0x00, 0x06, 0xe0, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x06, 0xe0, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x06, 0xe0, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x06, 0xe0, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x02, 0xa0, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x02, 0xa0, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 0x03, 0x20, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x20, 0x1f, 0xff, 0xff, 0xc0, 0x20, 0x00, 0x00, 0x20, 0x70, 0x00, 0x00, 0x70, 0x20, 0x00, 0x00, 0x20, 0xc0, 0x00, 0x00, 0x18, 0x20, 0x00, 0x00, 0x20, 0x80, 0x00, 0x00, 0x08, 0x20, 0x00, 0x00, 0x20, 0x80, 0x00, 0x00, 0x0c, 0x20, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x11, 0x00, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x11, 0x00, 0x00, 0x00, 0x06, 0x40, 0x00, 0x00, 0x19, 0x00, 0x00, 0x00, 0x06, 0x40, 0x00, 0x00, 0x09, 0x80, 0x00, 0x00, 0x04, 0xc0, 0x00, 0x00, 0x0c, 0xc0, 0x00, 0x00, 0x08, 0x80, 0x00, 0x00, 0x04, 0x60, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x02, 0x30, 0x00, 0x00, 0x62, 0x00, 0x00, 0x00, 0x01, 0x8e, 0x00, 0x03, 0x84, 0x00, 0x00, 0x00, 0x00, 0xc3, 0xe0, 0x3e, 0x18, 0x00, 0x00, 0x00, 0x00, 0x38, 0x3f, 0xe0, 0x60, 0x00, 0x00, 0x00, 0x00, 0x0f, 0xc0, 0x1f, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7f, 0xf0, 0x00, 0x00, 0x00 };
static const unsigned char PROGMEM image_car_bits[] = { 0x01, 0xfc, 0x00, 0x02, 0x26, 0x00, 0x04, 0x23, 0x00, 0x7f, 0xff, 0xc0, 0xb7, 0xfd, 0xe0, 0xeb, 0xfa, 0xe0, 0x55, 0xf5, 0x40, 0x08, 0x02, 0x00 };
static const unsigned char PROGMEM image_diagnal_up_arrow[] = { 0xff, 0xff, 0x00, 0xff, 0xff, 0x00, 0xff, 0xff, 0x00, 0xff, 0xff, 0x00, 0xff, 0x00, 0x00, 0xff, 0x00, 0x00, 0xff, 0x00, 0x00, 0xff, 0x00, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0x00, 0x00, 0xf0, 0x00, 0x00, 0xf0, 0x00, 0x00, 0xf0, 0x00, 0x00, 0xf0 };
static const unsigned char PROGMEM image_diagnal_up_arrowright[] = { 0x0f, 0xff, 0xf0, 0x0f, 0xff, 0xf0, 0x0f, 0xff, 0xf0, 0x0f, 0xff, 0xf0, 0x00, 0x0f, 0xf0, 0x00, 0x0f, 0xf0, 0x00, 0x0f, 0xf0, 0x00, 0x0f, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x00, 0xf0, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0x0f, 0x00, 0xf0, 0xf0, 0x00, 0x00, 0xf0, 0x00, 0x00, 0xf0, 0x00, 0x00, 0xf0, 0x00, 0x00 };
static const unsigned char PROGMEM image_left_arrow[] = { 0x03, 0x80, 0x00, 0x03, 0x80, 0x00, 0x03, 0x80, 0x00, 0x1c, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x1c, 0x00, 0x00, 0xff, 0xff, 0xf8, 0xff, 0xff, 0xf8, 0xff, 0xff, 0xf8, 0x1c, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x03, 0x80, 0x00, 0x03, 0x80, 0x00, 0x03, 0x80, 0x00 };
static const unsigned char PROGMEM Monzers_Motors_Font[] = { 0x1c, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0xe0, 0x38, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0x60, 0x70, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x60, 0xa0, 0x00, 0x00, 0x00, 0x00, 0x14, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0xa0, 0xe0, 0x01, 0x00, 0x00, 0x00, 0x14, 0x2c, 0x1e, 0x77, 0x1f, 0x8e, 0xec, 0x06, 0x80, 0xa1, 0x60, 0xf3, 0xc7, 0x9d, 0x8d, 0x16, 0x4c, 0x63, 0x3b, 0x21, 0x32, 0x50, 0x0d, 0x80, 0xb2, 0x63, 0x19, 0x18, 0xca, 0x1b, 0x26, 0x48, 0xc3, 0x33, 0x02, 0x62, 0x60, 0x0c, 0x81, 0x32, 0x46, 0x1b, 0x30, 0xcc, 0x19, 0x26, 0x99, 0xc3, 0x62, 0x04, 0x64, 0x40, 0x06, 0x01, 0x34, 0xce, 0x1a, 0x70, 0xc8, 0x0c, 0x27, 0x19, 0x87, 0x62, 0x08, 0xf8, 0xc0, 0x03, 0x01, 0x38, 0xcc, 0x3a, 0x61, 0xd8, 0x06, 0x27, 0x11, 0x86, 0x42, 0x10, 0xc0, 0x80, 0x23, 0x01, 0x38, 0x8c, 0x32, 0x61, 0x90, 0x46, 0x42, 0x31, 0x8c, 0x4d, 0x20, 0xc4, 0x80, 0x33, 0x02, 0x11, 0x8c, 0x66, 0x63, 0x10, 0x66, 0xf4, 0x7c, 0xf0, 0xce, 0x39, 0x79, 0x80, 0x2e, 0x07, 0xa3, 0xe7, 0x87, 0x3c, 0x30, 0x5c, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const unsigned char PROGMEM Welcome_Font[] = { 0xfb, 0xce, 0x01, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x20, 0x21, 0x86, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x20, 0x21, 0x84, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x20, 0x31, 0x88, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x40, 0x33, 0x88, 0x38, 0x87, 0xc7, 0x9d, 0xce, 0x1c, 0x40, 0x35, 0x90, 0xc9, 0x8c, 0xd8, 0xca, 0xf6, 0x64, 0x40, 0x34, 0x91, 0x89, 0x98, 0x30, 0xcc, 0xcc, 0xc4, 0x40, 0x38, 0xa1, 0x91, 0x30, 0x70, 0xd9, 0xcc, 0xc8, 0x80, 0x38, 0xa3, 0xe1, 0x30, 0x61, 0xd9, 0x89, 0xf0, 0x80, 0x10, 0xc3, 0x03, 0x30, 0x61, 0x91, 0x09, 0x80, 0x00, 0x10, 0x83, 0x13, 0x71, 0x63, 0x11, 0x1b, 0x88, 0x00, 0x20, 0x81, 0xe3, 0x9e, 0x3c, 0x33, 0x1c, 0xf1, 0x80 };

int lastAutoState = -1;  //-1 forces first update

//Pin configuration
const uint8_t AutoSw = 4;    // Autodrive switch (D4)
const uint8_t Button = 7;    // Main button (D7)
const byte potPin = A1;      // Potentiometer input
const byte BATT_PIN = A6;    // Battery voltage sensor (2 1.6k resistors)
const byte joystickPin = 2;  //Joystick Button for horn
const uint8_t AutodriveLED = 3;  //Green LED: ON only when Autodrive is on AND connected to the car

//State Variables
byte autodrive = 0;
byte tilt = 0;
byte received = 1;
bool tiltEnabled = false;
byte Joystick_Button;

//Screen & UI State Flags
bool controlsScreenShown = false;
bool infoScreenShown = false;
bool waitingScreenShown = false;
bool gaugesDrawn = false;
bool prevReceived = true;

//Autodrve / Tilt Notification State
byte lastAutodriveState = 0;
unsigned long autodriveNotifyStartTime = 0;
bool autodriveNotifyShowing = false;
unsigned long tiltNotifyStartTime = 0;
bool tiltNotifyShowing = false;
bool lastTiltStateDrawn = false;

//Sensor Data (RAW)
int16_t rpm1 = 0;
int16_t rpm2 = 0;
int16_t frontDist = 0;
int16_t frontLeftDist = 0;
int16_t frontRightDist = 0;
int16_t leftDist = 0;
int16_t rightDist = 0;
//Vehicle data & gauge values
int rpm = 0;
long kmhVal = 0;
byte currentPercent[3] = { 0, 0, 0 };
int lastNeedleAngle10[3] = { 2250, 2250, 2250 };
int lastPowerPercentArr[3] = { -1, -1, -1 };
char prevStrArr[3][12];

int lastInfoPower = -100;
long lastInfoKmhVal = -1000;
int lastDistVals[5] = { -999, -999, -999, -999, -999 };
int lastInfoAuto = -1;

const unsigned long DIST_UPDATE_INTERVAL = 100;  //Car ultrasonic sensors update rate (ms).
unsigned long lastDistUpdateMillis = 0;
//Gauge layout & constants
const byte gaugeX[3] = { 64, 99, 28 };
const byte gaugeY[3] = { 90, 39, 39 };
const byte outerRadius = 26;
const byte innerRadius = 20;
//Max KMH is around 12.63.
const long MAX_KMH_VAL = 12630;
const int GAUGE_START_ANGLE_10 = 2250;
long lastKmhValueVal = -1000;

//Battery Monitring
int lastBattPctShown = -2;
unsigned long lastBattReadMillis = 0;
const unsigned long BATT_READ_DEBOUNCE = 60000UL;  //60 second min time required to update battery.
int carBattVal = -1;
int lastCarBattShown = -2;
unsigned long lastCarBattReadMillis = 0;

//Helper to save program storage space.
//Helper for horizontal lines (saves space in dC and dWS).
void dL(byte y, uint16_t color) __attribute__((noinline));
void dL(byte y, uint16_t color) {
  tft.drawLine(0, y, 127, y, color);
}

//Helper to setup cursor and color (reduces inline duplication)
void sTC(int x, int y, uint16_t c) {
  tft.setCursor(x, y);
  tft.setTextColor(c);
}

//Noinline overloads to save Flash.
void pT(int x, int y, uint16_t c, const __FlashStringHelper* val) __attribute__((noinline));
void pT(int x, int y, uint16_t c, const __FlashStringHelper* val) {
  sTC(x, y, c);
  tft.print(val);
}

void pT(int x, int y, uint16_t c, int val) __attribute__((noinline));
void pT(int x, int y, uint16_t c, int val) {
  sTC(x, y, c);
  tft.print(val);
}

void pT(int x, int y, uint16_t c, char val) __attribute__((noinline));
void pT(int x, int y, uint16_t c, char val) {
  sTC(x, y, c);
  tft.print(val);
}

void pT(int x, int y, uint16_t c, const char* val) __attribute__((noinline));
void pT(int x, int y, uint16_t c, const char* val) {
  sTC(x, y, c);
  tft.print(val);
}

//Helper to draw needle (integrated calculation to save flash).
void dN(byte g, int angle10, uint16_t color, bool isErase) {
  int cx = gaugeX[g];
  int cy = gaugeY[g];
  int r = innerRadius - (isErase ? 1 : 2);
  float rad = angle10 * 0.00174533;  //Convert 0.1deg to rad
  int tipX = cx + (int)(r * cos(rad));
  int tipY = cy + (int)(r * sin(rad));

  for (int i = -1; i <= 1; i++) {
    for (int j = -1; j <= 1; j++) {
      tft.drawLine(cx + i, cy + j, tipX + i, tipY + j, color);
    }
  }
  if (isErase) {
    //Extra lines for erasing thicker needle.
    for (int i = -1; i <= 1; i++) {
      tft.drawLine(cx + i, cy - 2, tipX + i, tipY - 2, color);
      tft.drawLine(cx + i, cy + 2, tipX + i, tipY + 2, color);
    }
    tft.fillCircle(tipX, tipY, 2, color);
  }
}

//Draw Gauge Arc (Using integer angles).
void dGA(byte g, int start10, int end10, uint16_t c) {
  const byte centerX = gaugeX[g];
  const byte centerY = gaugeY[g];
  const byte inR = innerRadius;
  const byte outR = outerRadius;
  int step = (start10 > end10) ? -5 : 5;  // 0.5 degrees * 10
  int safeCount = 0;
  int angle10 = start10;
  while (safeCount < 1000) {
    if (step < 0 && angle10 < end10) break;
    if (step > 0 && angle10 > end10) break;

    float rad = angle10 * 0.00174533;
    float cosRad = cos(rad);
    float sinRad = sin(rad);
    for (byte r = inR + 1; r < outR; r++) {
      int x = centerX + (int)(r * cosRad);
      int y = centerY + (int)(r * sinRad);
      tft.drawPixel(x, y, c);
    }
    angle10 += step;
    safeCount++;
  }
}

int batteryPercentOrError() {
  int raw = analogRead(BATT_PIN);
  if (raw < 573 || raw > 870) return -1;
  long pct = (long)(raw - 573) * 100 / 287;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (int)pct;
}

void dB(int pct, int txtX, int fillX) {
  tft.setTextSize(1);
  tft.fillRect(txtX, 2, 25, 8, ST77XX_BLACK);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(txtX, 2);

  if (pct < 0) {
    tft.print(F("ERR"));  //Empty bar on error
    tft.fillRect(fillX, 3, 13, 5, ST77XX_BLACK);
  } else {
    if (pct == 100) tft.print(F("100%"));
    else {
      tft.print(pct);
      tft.print('%');
    }
    tft.drawRect(fillX - 1, 2, 15, 7, 0xFFFF);
    tft.drawRect(fillX - 3, 3, 3, 5, 0xFFFF);
    // Erase inner content
    tft.fillRect(fillX, 3, 13, 5, ST77XX_BLACK);
    // Calculate fill width (0 to 13 pixels)
    int fillWidth = map(pct, 0, 100, 0, 13);
    if (fillWidth > 0) {
      uint16_t fillColor = (pct < 15) ? 0xE904 : 0x2F05;
      int startX = fillX + (13 - fillWidth);
      tft.fillRect(startX, 3, fillWidth, 5, fillColor);
    }
  }
}

void uBd(bool redraw = false) {
  //Just redraw LAST value if valid (prevents flickering)
  if (redraw) {
    if (lastBattPctShown != -2) {
      dB(lastBattPctShown, 88, 112);
      return;
    }
  } else {
    if (millis() - lastBattReadMillis < BATT_READ_DEBOUNCE) return;
  }

  int cur = batteryPercentOrError();
  bool shouldUpdate = false;

  if (lastBattPctShown == -2) shouldUpdate = true;
  else if (lastBattPctShown < 0 || cur < 0) shouldUpdate = (lastBattPctShown != cur);
  else {
    int diff = cur - lastBattPctShown;
    //Update rules: 60 second passes:
    //Increase 2% or more, update, drop 5% or more, or incrase 1% ignore.
    if (diff >= 2) shouldUpdate = true;
    else if (diff <= 0 && diff >= -5) shouldUpdate = true;
    else shouldUpdate = false;
  }

  if (shouldUpdate) {
    lastBattPctShown = cur;
    dB(lastBattPctShown, 88, 112);
  }

  if (!redraw || lastBattPctShown != -2) lastBattReadMillis = millis();
}

void uCB(bool redraw = false) {
  if (redraw) {
    if (lastCarBattShown != -2) {
      dB(lastCarBattShown, 2, 24);
      return;
    }
  } else {
    if (millis() - lastCarBattReadMillis < BATT_READ_DEBOUNCE) return;
  }

  int cur = carBattVal;
  bool shouldUpdate = false;

  if (lastCarBattShown == -2) shouldUpdate = true;
  else if (lastCarBattShown < 0 || cur < 0) shouldUpdate = (lastCarBattShown != cur);
  else {
    int diff = cur - lastCarBattShown;
    //Update rules: 60 second passes:
    //Increase 2% or more, update, drop 5% or more, or incrase 1% ignore.
    if (diff >= 2) shouldUpdate = true;
    else if (diff <= 0 && diff >= -5) shouldUpdate = true;
    else shouldUpdate = false;
  }

  if (shouldUpdate) {
    lastCarBattShown = cur;
    dB(lastCarBattShown, 2, 24);
  }

  if (!redraw || lastCarBattShown != -2) lastCarBattReadMillis = millis();
}

void uG(byte gaugeId, int percent) {
  if (gaugeId == 1) {
    int k1 = kmhVal / 100;
    int k2 = lastKmhValueVal / 100;
    if (lastKmhValueVal >= 0 && abs(k1 - k2) < 1 && lastPowerPercentArr[gaugeId] != -1) return;
    lastKmhValueVal = kmhVal;
  } else {
    if (abs(percent - lastPowerPercentArr[gaugeId]) < 1 && lastPowerPercentArr[gaugeId] != -1) return;
  }

  const byte centerX = gaugeX[gaugeId];
  const byte centerY = gaugeY[gaugeId];
  const byte inR = innerRadius;
  const byte outR = outerRadius;

  int currentAngle10 = 2250 - (27 * percent);
  bool increasing = (percent > lastPowerPercentArr[gaugeId]);
  int drawStartAngle10 = increasing ? lastNeedleAngle10[gaugeId] : currentAngle10;
  int drawEndAngle10 = increasing ? currentAngle10 : lastNeedleAngle10[gaugeId];
  uint16_t fillColor = increasing ? 0xEF7D : ST77XX_BLACK;
  dGA(gaugeId, drawStartAngle10, drawEndAngle10, fillColor);
  tft.drawCircle(centerX, centerY, outR, ST77XX_WHITE);
  tft.drawCircle(centerX, centerY, inR, 0xEF7D);
  dN(gaugeId, lastNeedleAngle10[gaugeId], ST77XX_BLACK, true);
  dN(gaugeId, currentAngle10, 0xE8EC, false);

  tft.fillCircle(centerX, centerY, 3, ST77XX_WHITE);

  char newStr[12];
  newStr[0] = '\0';
  if (gaugeId == 0) {
    itoa(percent, newStr, 10);
    strcat(newStr, "%");
  } else if (gaugeId == 1) {
    int intPart = kmhVal / 1000;
    int decPart = (kmhVal % 1000) / 100;
    itoa(intPart, newStr, 10);
    strcat(newStr, ".");
    char temp[2];
    itoa(abs(decPart), temp, 10);
    strcat(newStr, temp);
  } else {
    itoa(rpm, newStr, 10);
  }

  int prevX, prevY;
  gDcXY(gaugeId, prevStrArr[gaugeId], prevX, prevY);
  tft.setTextSize(1);
  pT(prevX, prevY, ST77XX_BLACK, prevStrArr[gaugeId]);

  int newXpx, newYpx;
  gDcXY(gaugeId, newStr, newXpx, newYpx);

  uint16_t txtC = (percent >= 95) ? ST77XX_RED : ST77XX_WHITE;
  pT(newXpx, newYpx, txtC, newStr);

  strcpy(prevStrArr[gaugeId], newStr);
  lastNeedleAngle10[gaugeId] = currentAngle10;
  lastPowerPercentArr[gaugeId] = percent;
}

//Draw Notification Box.
void dNB(bool en, int textY) {
  tft.setTextSize(1);
  uint16_t bg = en ? 0x4AB : 0xF206;
  tft.fillRect(10, 41, 109, 42, bg);
  tft.drawRect(10, 40, 109, 43, 0xFFFF);
  pT(textY, 58, en ? 0xFFA0 : 0x0, en ? F("Activated") : F("Disabled"));
}

void sTn(bool isEnabled) {
  if (tiltNotifyShowing) clearNotification();

  dNB(isEnabled, isEnabled ? 38 : 41);
  if (isEnabled) {
    tft.setTextSize(1);
    pT(38, 45, ST77XX_WHITE, F("Tilt Mode"));
    pT(14, 71, ST77XX_WHITE, F("Joystick Mode:Off"));
    tiltNotifyShowing = true;
    tiltNotifyStartTime = millis();
  } else {
    tft.setTextSize(1);
    pT(38, 46, ST77XX_WHITE, F("Tilt Mode"));
    pT(14, 70, ST77XX_WHITE, F("Joystick Mode: On"));
    tiltNotifyShowing = true;
    tiltNotifyStartTime = millis();
  }
}

void cB() {
  static unsigned long pressStartTime = 0;
  static bool pressed = false;
  static bool actionTaken = false;

  static bool gaugesDrawnPtr = false;

  int buttonState = digitalRead(Button);
  if (buttonState == LOW) {  // Button is PRESSED
    if (!pressed) {
      pressStartTime = millis();
      pressed = true;
      actionTaken = false;  // Reset action flag
    }

    //Check for Long Press (Tilt) IMMEDIATELY while holding
    if (received == 0 && !actionTaken) {
      if (millis() - pressStartTime >= 1000) {
        tiltEnabled = !tiltEnabled;
        sTn(tiltEnabled);
        actionTaken = true;  //Mark action as taken so we don't trigger short press later
      }
    }

  } else {  // Button is RELEASED
    if (pressed) {
      //Trigger Short Press ONLY if long press didn't happen
      if (!actionTaken) {
        if (received == 1) {
          if (controlsScreenShown) {

            waitingScreenShown = false;
            controlsScreenShown = false;
          } else {
            dC();
          }
        } else {
          infoScreenShown = !infoScreenShown;
          tft.fillScreen(ST77XX_BLACK);
          gaugesDrawn = false;
          lastInfoPower = -100;
          lastInfoKmhVal = -1000;
          rGsFr();
        }
      }
      pressed = false;
    }
  }
}

void dC() {
  waitingScreenShown = false;
  controlsScreenShown = true;
  tft.fillScreen(ST77XX_BLACK);
  tft.drawBitmap(-1, 0, image_diagnal_up_arrow, 20, 20, 0x2750);
  dL(159, 0x24BE);
  tft.setTextSize(3);
  pT(90, 1, 0xE8EC, F("2"));
  dL(114, 0x24BE);
  tft.drawBitmap(107, 1, image_diagnal_up_arrowright, 20, 20, 0xE8EC);
  tft.drawBitmap(0, 43, image_left_arrow, 21, 15, 0xFFFF);
  pT(22, 40, 0xFFFF, F("3"));
  pT(22, 119, 0xFE40, F("4"));
  tft.setTextSize(1);
  pT(87, 26, 0x7E1, F("This is"));
  pT(87, 35, 0xF206, F("  power"));
  pT(88, 45, 0x1FE3, F("switch!"));
  pT(88, 35, 0x7E1, F("a"));
  tft.drawLine(85, -1, 85, 53, 0x24BE);
  pT(37, 120, 0x4763, F("This knob is to"));
  pT(101, 130, 0xF206, F("power"));
  pT(38, 130, 0x55E, F("control"));
  pT(-6, 141, 0x4F85, F(" of the motors!"));
  tft.drawLine(0, 38, 84, 38, 0x24BE);
  tft.setTextSize(3);
  pT(17, -1, 0x2750, F("1"));
  dL(92, 0x24BE);
  tft.setTextSize(1);
  pT(0, 95, 0x1F7D, F("Press button   to go"));
  pT(41, 44, 0xFFFF, F("Holding"));
  tft.drawBitmap(0, 122, image_left_arrow, 21, 15, 0xFE62);
  pT(40, 54, 0xFFFF, F("it"));
  pT(75, 95, 0xFFFF, F(" "));
  pT(55, 54, 0xFFFF, F("for 1 second"));
  pT(81, 130, 0x4F65, F("the"));
  pT(0, 104, 0x1F7D, F("to previous menu."));
  pT(0, 63, 0xFFFF, F("switches   tilt mode!"));
  pT(51, 63, 0xFFFF, F("to"));
  pT(67, 63, 0xFFFF, F("tilt"));
  pT(27, 1, 0x5FA, F("This"));
  pT(55, 1, 0x5FA, F("Swtch"));
  pT(31, 11, 0x55E, F("toggles"));
  pT(0, 21, 0x5FA, F("between"));
  pT(44, 21, 0xD3A2, F("Manual"));
  pT(45, 21, 0xD540, F("Manual"));
  pT(0, 30, 0x35A, F("autodrive mode"));
  pT(78, 95, 0xFFFF, F("3"));
  pT(1, 30, 0x7EB, F("autodrive mode"));
  pT(80, 21, 0x5FA, F("&"));
  dL(114, 0x24BE);
  pT(0, 73, 0xFFFF, F("Clicking it normally"));
  tft.drawLine(86, 53, 128, 53, 0x24BE);
  pT(0, 82, 0xFFFF, F("switches menus."));
}

void rGsFr() {
  for (byte i = 0; i < 3; ++i) {
    lastPowerPercentArr[i] = -1;
    lastNeedleAngle10[i] = GAUGE_START_ANGLE_10;
    prevStrArr[i][0] = '\0';
  }
  //Reset distance sensors.
  for (byte i = 0; i < 5; i++) lastDistVals[i] = -999;
}

void gDcXY(byte gaugeId, const char* str, int& outX, int& outY) {
  byte len = strlen(str);
  if (gaugeId == 0) {
    outX = 65 - (len * 3);
    outY = (len < 4) ? 100 : 98;
  } else if (gaugeId == 1) {
    outX = 100 - (len * 3);
    outY = 47;
  } else {
    if (len == 1) outX = 23;
    else if (len == 2) outX = 20;
    else if (len == 3) outX = 18;
    else outX = 17;
    if (len < 3) outY = 49;
    else outY = (len == 3) ? 48 : 47;
  }
}

void sAn(bool isEnabled) {
  // Clear the notification if another is showing or if we are toggling off.
  if (autodriveNotifyShowing) clearNotification();

  dNB(isEnabled, isEnabled ? 38 : 41);
  if (isEnabled) {
    tft.setTextSize(1);
    pT(20, 45, ST77XX_WHITE, F("Autodrive Mode:"));
    pT(17, 71, ST77XX_WHITE, F("Manual Mode: Off"));
    autodriveNotifyShowing = true;
    autodriveNotifyStartTime = millis();
  } else {
    tft.setTextSize(1);
    pT(20, 46, ST77XX_WHITE, F("Autodrive Mode:"));
    pT(20, 70, ST77XX_WHITE, F("Manual Mode: On"));

    autodriveNotifyShowing = true;
    autodriveNotifyStartTime = millis();
  }
}

void rGa() {
  tft.fillRect(10, 40, 109, 43, ST77XX_BLACK);
  tft.setTextSize(1);
  pT(91, 68, ST77XX_WHITE, F("KMH"));
  pT(20, 68, ST77XX_WHITE, F("RPM"));
  for (byte g = 0; g < 3; g++) {
    if (lastPowerPercentArr[g] != -1) {
      dGA(g, GAUGE_START_ANGLE_10, lastNeedleAngle10[g], ST77XX_BLACK);
      dN(g, lastNeedleAngle10[g], ST77XX_BLACK, true);
    }
    lastPowerPercentArr[g] = -1;
    lastNeedleAngle10[g] = GAUGE_START_ANGLE_10;
  }
}

//Get Color based on Distance.
uint16_t gCo(int d) {
  if (d <= 0) return 0xF800;
  // ERR
  if (d <= 10) return 0xE8EC;
  if (d <= 20) return 0xBE48;
  if (d <= 39) return 0x1639;
  return 0x266A;  // >= 40
}

void pDv(int val, uint16_t c, int y, int xE, int x1, int x2, int x3) {
  tft.setTextSize(2);
  if (val <= 0) pT(xE, y, c, F("ERR"));
  else if (val == 60) pT(x3, y, c, F("60+"));
  //Handle 60 as 60+ since the sensors read a maximum of 60.
  else if (val <= 9) pT(x1, y, c, val);
  else if (val >= 100) pT(x3, y, c, val);
  else pT(x2, y, c, val);
}

//Optimized Lookup table for uSd coordinates {y, xE, x1, x2, x3}
const uint8_t uSd_coords[] PROGMEM = {
  22, 48, 59, 53, 48,  // ID 0
  30, 5, 28, 16, 5,    // ID 1
  30, 91, 91, 91, 91,  // ID 2
  73, 0, 24, 12, 0,    // ID 3
  73, 94, 94, 94, 94   // ID 4
};
//id: 0=Front, 1=FL, 2=FR, 3=Left, 4=Right
void uSd(byte id, int val, bool force) {
  if (!force && abs(val - lastDistVals[id]) < 2) return;
  uint16_t c = gCo(val);

  if (id == 0) {  //Front (Top)
    // 1. Erase old area (Text, arrow, lines)
    if (!force) {
      tft.setTextSize(1);
      tft.drawLine(59, 38, 69, 38, 0x0);
      tft.drawLine(69, 39, 72, 39, 0x0);
      tft.drawLine(59, 39, 56, 39, 0x0);
      tft.fillRect(47, 21, 36, 16, 0x0);
    }
  } else if (id == 1) {  //Front Left
    if (!force) {
      tft.setTextSize(1);
      tft.fillRect(4, 29, 43, 15, 0x0);
      tft.drawBitmap(45, 41, coverup_bits, 9, 8, 0x0);
    }
  } else if (id == 2) {  //Front Right
    if (!force) {
      tft.setTextSize(1);
      tft.fillRect(89, 28, 38, 16, 0x0);
      tft.drawBitmap(83, 38, image_arrow_diagonal_right_up_bits, 5, 5, 0x0);
      tft.drawBitmap(75, 41, Other_cover_up, 9, 8, 0x0);
    }
  } else if (id == 3) {  //Left
    if (!force) {
      tft.fillRect(0, 71, 35, 17, 0x0);
      tft.drawBitmap(35, 84, image_arrow_left_a, 7, 5, 0x0);
      tft.drawRect(44, 79, 2, 15, 0x0);
    }
    tft.drawRect(44, 79, 2, 15, c);
    tft.drawBitmap(35, 84, image_arrow_left_a, 7, 5, c);
  } else if (id == 4) {  //Right
    if (!force) {
      tft.fillRect(93, 72, 35, 16, 0x0);
      tft.drawBitmap(86, 85, image_arrow_right_bits, 7, 5, 0x0);
    }
    tft.setTextSize(1);
    tft.drawRect(83, 79, 2, 15, c);
    tft.drawBitmap(86, 85, image_arrow_right_bits, 7, 5, c);
  }

  byte base = id * 5;
  pDv(val, c,
      pgm_read_byte(&uSd_coords[base]),
      pgm_read_byte(&uSd_coords[base + 1]),
      pgm_read_byte(&uSd_coords[base + 2]),
      pgm_read_byte(&uSd_coords[base + 3]),
      pgm_read_byte(&uSd_coords[base + 4]));
  if (id == 0) {
    tft.setTextSize(1);
    tft.drawLine(59, 38, 69, 38, c);
    tft.drawLine(69, 39, 72, 39, c);
    tft.drawLine(59, 39, 56, 39, c);
  } else if (id == 1) {
    tft.drawBitmap(42, 38, image_arrow_diagonal_left_up_bits, 5, 5, c);
    tft.drawBitmap(45, 41, coverup_bits, 9, 8, c);
  } else if (id == 2) {
    tft.setTextSize(1);
    tft.drawBitmap(83, 38, image_arrow_diagonal_right_up_bits, 5, 5, c);
    tft.drawBitmap(75, 41, Other_cover_up, 9, 8, c);
  }
  lastDistVals[id] = val;
}

void clearInfoNotificationArea() {
  tft.fillRect(10, 40, 109, 44, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.drawBitmap(34, 30, image_imgbitmap_png_bits, 57, 93, 0xFFFF);
  pT(27, 44, 0xFFFF, F("cm"));
  pT(92, 44, 0xFFFF, F("cm"));
  pT(59, 39, 0xFFFF, F("cm"));

  tft.fillRect(47, 21, 36, 16, 0x0);
  tft.fillRect(4, 29, 43, 15, 0x0);
  tft.fillRect(89, 28, 38, 16, 0x0);
  uSd(0, frontDist, true);
  uSd(1, frontLeftDist, true);
  uSd(2, frontRightDist, true);
  uSd(3, leftDist, true);
  uSd(4, rightDist, true);
}

void clearNotification() {
  if (infoScreenShown) {
    clearInfoNotificationArea();
  } else {
    rGa();
  }
}

void dInfoS() {
  dL(10, 0xFFFF);
  tft.setTextWrap(false);
  tft.drawRect(0, 0, 62, 11, ST77XX_WHITE);
  tft.drawRect(86, 0, 42, 11, ST77XX_WHITE);
  tft.drawBitmap(40, 2, image_car_bits, 19, 8, 0xFFFF);
  dL(138, 0xFFFF);

  tft.drawBitmap(1, 141, image_arrow_diagnal_left_bits, 10, 10, 0xFFFF);

  pT(14, 142, 0xFFFF, F("Press button 3 to"));
  pT(1, 151, 0xFFFF, F("go to previous menu."));

  tft.drawBitmap(34, 30, image_imgbitmap_png_bits, 57, 93, 0xFFFF);

  pT(8, 12, 0x35A, F("Autodrive mode"));
  pT(9, 12, 0x7EB, F("Autodrive mode"));

  tft.fillRect(94, 12, 30, 10, ST77XX_BLACK);
  int initAuto = digitalRead(AutoSw);
  if (initAuto == HIGH) {
    pT(94, 12, 0x35A, F(":On"));
    pT(95, 12, 0x7EB, F(":On"));
  } else {
    pT(94, 12, 0x35A, F(":Off"));
    pT(95, 12, 0x7EB, F(":Off"));
  }
  lastInfoAuto = initAuto;
  pT(84, 129, 0xEEB, F("KMH:"));
  pT(1, 129, 0xF000, F("Power:"));

  dL(126, 0xFFFF);
  tft.setTextSize(1);
  pT(27, 44, 0xFFFF, F("cm"));
  pT(92, 44, 0xFFFF, F("cm"));
  pT(59, 39, 0xFFFF, F("cm"));
  pT(95, 88, 0xFFFF, F("cm"));
  pT(21, 88, 0xFFFF, F("cm"));

  uBd(true);
  uCB(true);
  uSd(0, frontDist, true);
  uSd(1, frontLeftDist, true);
  uSd(2, frontRightDist, true);
  uSd(3, leftDist, true);
  uSd(4, rightDist, true);
}

void uInfoD(int potPercent, long kmhValInput) {
  tft.setTextSize(1);
  tft.setTextWrap(false);

  int curAuto = digitalRead(AutoSw);
  if (curAuto != lastInfoAuto) {
    tft.fillRect(94, 12, 30, 10, ST77XX_BLACK);
    if (curAuto == HIGH) {  // On
      pT(94, 12, 0x35A, F(":On"));
      pT(95, 12, 0x7EB, F(":On"));
    } else {  // Off
      pT(94, 12, 0x35A, F(":Off"));
      pT(95, 12, 0x7EB, F(":Off"));
    }
    lastInfoAuto = curAuto;
  }

  if (abs(potPercent - lastInfoPower) > 1) {
    tft.fillRect(38, 129, 30, 8, ST77XX_BLACK);
    tft.setCursor(38, 129);
    tft.setTextColor(0x55E);
    tft.print(potPercent);
    tft.print('%');
    lastInfoPower = potPercent;
  }

  if (abs(kmhValInput - lastInfoKmhVal) > 100) {  // >0.1 change
    tft.fillRect(109, 129, 20, 8, ST77XX_BLACK);
    tft.setCursor(109, 129);
    tft.setTextColor(0x55E);
    int val = kmhValInput / 100;  // 0.1 units
    tft.print(val / 10);
    tft.print('.');
    tft.print(val % 10);
    lastInfoKmhVal = kmhValInput;
  }

  if (!autodriveNotifyShowing && !tiltNotifyShowing) {
    if (millis() - lastDistUpdateMillis > DIST_UPDATE_INTERVAL) {
      uSd(0, frontDist, false);
      uSd(1, frontLeftDist, false);
      uSd(2, frontRightDist, false);
      uSd(3, leftDist, false);
      uSd(4, rightDist, false);
      lastDistUpdateMillis = millis();
    }
  }

  uBd(false);
  uCB(false);
}

void setup() {
  pinMode(AutoSw, INPUT);
  pinMode(Button, INPUT_PULLUP);
  pinMode(joystickPin, INPUT_PULLUP);
  pinMode(AutodriveLED, OUTPUT);
  radio.begin();
  radio.openWritingPipe(addressrx);
  radio.openReadingPipe(1, addresstx);
  radio.setPALevel(RF24_PA_HIGH);
  radio.setDataRate(RF24_250KBPS);

  Wire.begin();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  // PWR_MGMT_1 register
  Wire.write((byte)0);
  // Wake up MPU6050
  Wire.endTransmission(true);
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(2);
  for (byte g = 0; g < 3; ++g) prevStrArr[g][0] = '\0';
  rGsFr();

  lastAutodriveState = digitalRead(AutoSw);
}
void mpuGetMotion6(int16_t* ax, int16_t* ay, int16_t* az, int16_t* gx, int16_t* gy, int16_t* gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  //Starting register for accelerometer data.
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  *ax = (Wire.read() << 8) | Wire.read();
  *ay = (Wire.read() << 8) | Wire.read();
  *az = (Wire.read() << 8) | Wire.read();
  *gx = (Wire.read() << 8) | Wire.read();
  *gy = (Wire.read() << 8) | Wire.read();
  *gz = (Wire.read() << 8) | Wire.read();
}
void loop() {
  cB();
  int Joystick_Button1 = digitalRead(joystickPin);
  if (Joystick_Button1 == LOW) {
    Joystick_Button = 2;
  } else {
    Joystick_Button = 1;
  }
  // Check buttons
  int currentAutoState = digitalRead(AutoSw);

  if (gaugesDrawn && !infoScreenShown) {
    if (currentAutoState != lastAutoState) {
      tft.fillRect(102, 129, 24, 10, 0x0000);
      if (currentAutoState == HIGH) {
        pT(101, 131, 0x77E, F(":On"));
      } else {
        pT(101, 131, 0xE8EC, F(":Off"));
      }
      lastAutoState = currentAutoState;
    }

    if (tiltEnabled != lastTiltStateDrawn) {
      tft.fillRect(55, 130, 25, 9, 0x0);
      // Clear area
      if (tiltEnabled) pT(55, 131, 0x27AC, F(":On"));
      else pT(55, 131, 0xE8EC, F(":Off"));
      lastTiltStateDrawn = tiltEnabled;
    }
  }


  if (received == 0 && !waitingScreenShown && !controlsScreenShown) {
    if (currentAutoState != lastAutodriveState) {
      bool autodriveEnabled = (currentAutoState == HIGH);
      sAn(autodriveEnabled);
      lastAutodriveState = currentAutoState;
    }
  }

  if (received == 0) {
    radio.stopListening();
    radio.setChannel(100);
    delay(3);

    int16_t ax, ay, az, gx, gy, gz;
    mpuGetMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    int threshold = 5000;
    if (tiltEnabled) {
      if (ay > threshold) tilt = 1;
      else if (ay < -threshold) tilt = 2;
      else if (ax > threshold) tilt = 3;
      else if (ax < -threshold) tilt = 4;
      else tilt = 5;
    } else tilt = 6;
    if (currentAutoState == HIGH) autodrive = 1;
    else if (autodrive == HIGH) autodrive = 0;

    int xAxis = analogRead(A3);
    int yAxis = analogRead(A2);
    byte newpot = map(analogRead(potPin), 0, 1023, 255, 20);
    int16_t data[6] = { xAxis, yAxis, autodrive, newpot, tilt, Joystick_Button };
    radio.write(&data, sizeof(data));
  }

  radio.startListening();
  radio.setChannel(110);
  delay(3);

  unsigned long startMillis = millis();
  bool gotData = false;
  while (millis() - startMillis < 40) {
    if (radio.available()) {
      int16_t rxData[8];
      radio.read(&rxData, sizeof(rxData));

      rpm1 = rxData[0];
      rpm2 = rxData[1];
      frontDist = rxData[2];
      frontLeftDist = rxData[3];
      frontRightDist = rxData[4];
      leftDist = rxData[5];
      rightDist = rxData[6];

      carBattVal = rxData[7];
      received = 0;
      lastRxTime = millis();
      gotData = true;
      break;
    }
  }

  if (!gotData && millis() - lastRxTime > Radio_Timeout) {
    received = 1;
  }

  //Green LED: only on when Autodrive is enabled AND still connected to the car.
  digitalWrite(AutodriveLED, (autodrive == 1 && received == 0) ? HIGH : LOW);

  if (autodriveNotifyShowing && (millis() - autodriveNotifyStartTime >= 1000)) {
    clearNotification();
    autodriveNotifyShowing = false;
  }

  if (tiltNotifyShowing && (millis() - tiltNotifyStartTime >= 1000)) {
    clearNotification();
    tiltNotifyShowing = false;
  }

  // State machine logic
  if (received == 1) {
    // DISCONNECTED LOGIC
    if (!waitingScreenShown) {
      if (!controlsScreenShown) {
        dWS();
        waitingScreenShown = true;
        controlsScreenShown = false;
        gaugesDrawn = false;
        infoScreenShown = false;

        autodriveNotifyShowing = false;
        tiltNotifyShowing = false;
      }
    }
  } else {
    if (prevReceived == 1) {
      rGsFr();
      waitingScreenShown = false;
      controlsScreenShown = false;
      gaugesDrawn = false;  //Force redraw of static elements
      infoScreenShown = false;
      //Start at gauge screen on connect
      autodriveNotifyShowing = false;
      tiltNotifyShowing = false;
      lastAutodriveState = currentAutoState;
    }
    rpm = rpm1;
    //kmh = (rpm * 0.21038 * 60.0) / 1000.0.
    // Fixed point calc: 12623 approx 12.6228 * 1000.
    kmhVal = ((long)rpm * 12623) / 1000;
    if (rpm == 0) kmhVal = 0;
    byte newpot = map(analogRead(potPin), 0, 1023, 255, 20);
    int rawPercent = map(newpot, 20, 255, 0, 100);
    currentPercent[0] = (rawPercent / 2) * 2;
    if (currentPercent[0] > 100) currentPercent[0] = 100;

    if (infoScreenShown) {
      if (!gaugesDrawn) {
        dInfoS();
        gaugesDrawn = true;
      }

      uInfoD(currentPercent[0], kmhVal);
    } else {


      if (!gaugesDrawn) {
        tft.fillScreen(ST77XX_BLACK);
        dSe();
        gaugesDrawn = true;
      }
      if (!autodriveNotifyShowing && !tiltNotifyShowing) {
        currentPercent[1] = map(kmhVal / 10, 0, MAX_KMH_VAL / 10, 0, 100);
        currentPercent[2] = constrain(map(rpm, 0, 1000, 0, 100), 0, 100);
        uG(0, currentPercent[0]);
        uG(1, currentPercent[1]);
        uG(2, currentPercent[2]);

        uBd(false);
        uCB(false);
      }
    }
  }

  prevReceived = received;
}

void dWS() {
  if (!waitingScreenShown) {
    tft.fillScreen(0x0000);
    tft.setTextWrap(false);
    tft.drawBitmap(5, 9, Monzers_Motors_Font, 120, 13, 0xFFFF);
    tft.drawBitmap(31, 27, Welcome_Font, 67, 12, 0xFFD);
    dL(45, 0x24BE);
    tft.setFont();
    pT(0, 49, 0xE502, F("Waiting    connection"));
    pT(45, 49, 0xE502, F("for"));
    pT(0, 58, 0xE502, F("to the"));
    pT(42, 58, 0xE082, F("vehicle."));

    pT(1, 68, 0x055E, F("Please make sure the"));
    pT(0, 77, 0x055E, F("vehicle is turned"));
    pT(107, 77, 0x2749, F("on!"));

    dL(122, 0x24BE);
    pT(0, 86, 0xF33, F("Once it         , it"));
    pT(47, 86, 0x7ED, F("connects"));
    pT(1, 95, 0xF33, F("will "));

    tft.drawBitmap(93, 58, image_car_bits, 19, 8, 0xFFFF);

    pT(31, 95, 0xE6A1, F("automatically"));
    pT(0, 104, 0xF33, F("continue to the main"));
    pT(1, 112, 0xF33, F("menu."));

    pT(0, 137, 0x07E2, F("Press that button to"));
    pT(0, 146, 0x700, F("      the controls!"));

    tft.drawBitmap(0, 125, image_arrow_diagnal_left_bits, 14, 10, 0xFFFF);
    dL(159, 0x24BE);
    pT(0, 146, 0x5FA, F("learn "));
    waitingScreenShown = true;
  }
}

void dSe() {
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.drawRect(0, 0, 62, 11, ST77XX_WHITE);
  tft.drawRect(86, 0, 42, 11, ST77XX_WHITE);

  uCB(true);
  tft.drawBitmap(40, 2, image_car_bits, 19, 8, ST77XX_WHITE);
  uBd(true);
  dL(10, ST77XX_WHITE);

  tft.drawCircle(gaugeX[0], gaugeY[0], outerRadius, ST77XX_WHITE);
  tft.drawCircle(gaugeX[0], gaugeY[0], innerRadius, 0xEF7D);
  tft.fillCircle(gaugeX[0], gaugeY[0], 3, ST77XX_WHITE);
  pT(50, 118, ST77XX_WHITE, F("Power"));
  tft.drawCircle(gaugeX[1], gaugeY[1], outerRadius, ST77XX_WHITE);
  tft.drawCircle(gaugeX[1], gaugeY[1], innerRadius, 0xEF7D);
  tft.fillCircle(gaugeX[1], gaugeY[1], 2, ST77XX_WHITE);
  pT(91, 68, ST77XX_WHITE, F("KMH"));
  tft.drawCircle(gaugeX[2], gaugeY[2], outerRadius, ST77XX_WHITE);
  tft.drawCircle(gaugeX[2], gaugeY[2], innerRadius, 0xEF7D);
  tft.fillCircle(gaugeX[2], gaugeY[2], 2, ST77XX_WHITE);
  pT(20, 68, ST77XX_WHITE, F("RPM"));
  tft.drawBitmap(1, 141, image_arrow_diagnal_left_bits, 10, 10, 0xFFFF);
  pT(14, 142, ST77XX_WHITE, F("Press button 3 to"));
  pT(1, 151, ST77XX_WHITE, F("go to next menu."));
  dL(139, 0xFFFF);
  dL(128, 0xFFFF);
  tft.drawLine(81, 129, 81, 139, 0xFFFF);
  pT(1, 131, 0x5FA, F("Tilt Mode"));
  tft.fillRect(55, 130, 25, 9, 0x0);
  if (tiltEnabled) pT(55, 131, 0x27AC, F(":On"));
  else pT(55, 131, 0xE8EC, F(":Off"));
  lastTiltStateDrawn = tiltEnabled;

  pT(83, 131, 0x1FAB, F("AuM"));
  tft.fillRect(102, 129, 24, 10, 0x0000);
  int initAuto = digitalRead(AutoSw);
  if (initAuto == HIGH) {
    pT(101, 131, 0x77E, F(":On"));
  } else {
    pT(101, 131, 0xE8EC, F(":Off"));
  }
  for (byte g = 0; g < 3; ++g) {
    char initStr[12];
    initStr[0] = '\0';
    if (g == 0) strcpy(initStr, "0%");
    else if (g == 1) strcpy(initStr, "0.0");
    else strcpy(initStr, "0");
    int px, py;
    gDcXY(g, initStr, px, py);
    pT(px, py, ST77XX_WHITE, initStr);
    strcpy(prevStrArr[g], initStr);
  }
}
