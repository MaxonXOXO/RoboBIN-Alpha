#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <algorithm> 
#include <Wire.h>
#include <math.h>
#include "Adafruit_TCS34725.h"

// ==========================================================
// FUNCTION PROTOTYPES
// ==========================================================
void logEvent(String category, String message);
void attachLidServo();
void detachLidServo();
void attachBinServos();
void detachBinServos();
void attachBOMotors();
void detachBOMotors();
void stopMotors();
void moveForwardSmooth();
void moveBackward();
void pivotRightSmooth();
void pivotLeftSmooth();
void spinRightSmooth();
void spinLeftSmooth();
void handleMagneticLoss();
void navigateUntilMarker(bool returningHome);
void performUTurn();
void runDumpSequence();
void handleNormalCycle();
void handleManualControl();
void updateInternalData();
void updateStandbyLED();
void setLED(int r, int g, int b);
void scanChannels();
bool initColorSensor();
void scanI2CDevices(TwoWire &wire, String wireName);

// Callbacks
void onSend(const wifi_tx_info_t *tx_info, esp_now_send_status_t status);
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);

// ==========================================================
// PIN DEFINITIONS
// ==========================================================
const int IR_PIN = 32;       
const int TRIG_PIN = 2;      
const int ECHO_PIN = 15;     
const int LID_SERVO_PIN = 4;     
const int SERVO_LEFT_PIN = 16;   
const int SERVO_RIGHT_PIN = 17;  
#define IN1 14 
#define IN2 27 
#define IN3 26 
#define IN4 25 
#define ENA 13 
#define ENB 12 
const int RGB_R = 33; 
const int RGB_G = 23; 
const int RGB_B = 5;

// I2C Pins
const int MAG_SDA = 21;
const int MAG_SCL = 22;
const int COLOR_SDA = 18;
const int COLOR_SCL = 19;

// ==========================================================
// CONFIGURATION
// ==========================================================
TwoWire I2C_Mag = TwoWire(0);   
TwoWire I2C_Color = TwoWire(1); 
const int QMC5883P_ADDR = 0x2C;
const int QMC5883P_ALT_ADDR = 0x0D;
const int X_LSB_REG = 0x01;
Adafruit_TCS34725 tcs;

const int TCS34725_ADDR = 0x29;
const int TCS34725_ALT_ADDR = 0x39;

// --- Thresholds & Speeds ---
const long STRIP_THRESHOLD = 8000; 
const long MARKER_THRESHOLD = 18000; 
const float GREEN_TO_RED_RATIO_THRESHOLD = 0.85;
const int BASE_SPEED = 210;  
const int TURN_SPEED = 210;  
int searchStage = 0; 
unsigned long lostTime = 0;

const int BIN_HEIGHT = 15;        
const int FULL_THRESHOLD = 3;    
const int FLIP_TRIGGER_PERCENT = 80; 
const int OPEN_DELAY = 2500;    
const int COOLDOWN_TIME = 2000;
const int RETURN_POWER_HOLD_MS = 1000;

// --- Servo Positions ---
const int LEFT_INITIAL = 90; 
const int LEFT_DUMP = 180;        
const int RIGHT_INITIAL = 90; 
const int RIGHT_DUMP = 0;         
const int LID_CLOSED = 0; 
const int LID_OPEN = 90;

// --- Sensor status flags ---
bool colorSensorOK = false;
bool magSensorOK = false;

Servo lidServo; Servo servoLeft; Servo servoRight;

// ==========================================================
// SIMPLIFIED DATA STRUCTURE
// ==========================================================
struct __attribute__((packed)) DataStruct { 
  int32_t lidStatus;      // 0: Closed, 1: Open, -1: Scanning
  int32_t fillLevel;      // 0-100%
  int32_t rawDistance;    // Raw sensor reading
  int32_t controlMode;    // 0: Auto, 1: Manual (from gateway)
  int32_t joyX;           // Manual: 1:Fwd, 2:Bwd
  int32_t joyY;           // Manual: 1:Left, 2:Right
  int32_t manualDump;     // Manual: 1:Trigger dump
};

DataStruct myData; 
esp_now_peer_info_t peerInfo;
uint8_t gatewayMac[] = {0x08, 0xA6, 0xF7, 0xB1, 0x51, 0x00}; // Main gateway for auto mode
uint8_t manualMac[] = {0xD4, 0xE9, 0xF4, 0xB4, 0xFF, 0x04};  // Manual controller MAC

bool isBusy = false; 
bool foundGateway = false; 
bool lidServoAttached = false; 
bool binServosAttached = false; 
bool boMotorsAttached = false;
unsigned long lidCloseTime = 0;
unsigned long lastAttemptTime = 0;
unsigned long lastManualCmdTime = 0;
const int pwmFreq = 5000;
const int pwmResolution = 8;

// ==========================================================
// LOGGING & LEDS
// ==========================================================
void logEvent(String category, String message) {
  Serial.print("["); Serial.print(millis()); Serial.print("] ");
  Serial.print(category); Serial.print(": "); Serial.println(message);
}

void setLED(int r, int g, int b) {
  digitalWrite(RGB_R, r ? HIGH : LOW); 
  digitalWrite(RGB_G, g ? HIGH : LOW); 
  digitalWrite(RGB_B, b ? HIGH : LOW);
}

void updateStandbyLED() {
  if (!colorSensorOK || !magSensorOK) {
    if ((millis() / 200) % 2 == 0) setLED(1, 0, 0);
    else setLED(0, 0, 0);
  } else if (myData.fillLevel < 30) setLED(0, 0, 1);
  else if (myData.fillLevel < 60) setLED(1, 1, 0);
  else if (myData.fillLevel < FLIP_TRIGGER_PERCENT) setLED(1, 0, 1);
  else setLED(1, 0, 0);
}

// ==========================================================
// I2C SCANNING AND SENSOR INITIALIZATION
// ==========================================================
void scanI2CDevices(TwoWire &wire, String wireName) {
  logEvent("I2C", "Scanning " + wireName + " bus...");
  byte error, address;
  int nDevices = 0;
  
  for (address = 1; address < 127; address++) {
    wire.beginTransmission(address);
    error = wire.endTransmission();
    
    if (error == 0) {
      logEvent("I2C", "Device found at 0x" + String(address, HEX));
      nDevices++;
    }
  }
  
  if (nDevices == 0) logEvent("I2C", "No devices found on " + wireName);
  else logEvent("I2C", String(nDevices) + " devices found on " + wireName);
}

bool initColorSensor() {
  logEvent("SENSOR", "Initializing TCS34725 color sensor...");
  
  for (int attempt = 0; attempt < 3; attempt++) {
    if (tcs.begin(TCS34725_ADDR, &I2C_Color)) {
      logEvent("SENSOR", "TCS34725 found at 0x29");
      colorSensorOK = true;
      return true;
    }
    
    if (tcs.begin(TCS34725_ALT_ADDR, &I2C_Color)) {
      logEvent("SENSOR", "TCS34725 found at 0x39");
      colorSensorOK = true;
      return true;
    }
    
    delay(100);
  }
  
  logEvent("ERROR", "TCS34725 initialization failed");
  scanI2CDevices(I2C_Color, "Color I2C");
  colorSensorOK = false;
  return false;
}

bool initMagnetometer() {
  logEvent("SENSOR", "Initializing QMC5883P magnetometer...");
  
  I2C_Mag.beginTransmission(QMC5883P_ADDR);
  if (I2C_Mag.endTransmission() == 0) {
    logEvent("SENSOR", "QMC5883P found at 0x2C");
    
    I2C_Mag.beginTransmission(QMC5883P_ADDR); 
    I2C_Mag.write(0x0A);
    I2C_Mag.write(0xCF);
    I2C_Mag.endTransmission();
    
    I2C_Mag.beginTransmission(QMC5883P_ADDR); 
    I2C_Mag.write(0x0B);
    I2C_Mag.write(0x08);
    I2C_Mag.endTransmission();
    
    magSensorOK = true;
    return true;
  }
  
  logEvent("ERROR", "QMC5883P not found");
  scanI2CDevices(I2C_Mag, "Magnetometer I2C");
  magSensorOK = false;
  return false;
}

// ==========================================================
// SERVO & MOTOR MANAGEMENT
// ==========================================================
void attachLidServo() { 
  if (!lidServoAttached) { 
    logEvent("SERVO", "Attaching Lid");
    lidServo.setPeriodHertz(50);
    lidServo.attach(LID_SERVO_PIN, 500, 2500); 
    lidServoAttached = true; 
  } 
}

void detachLidServo() { 
  if (lidServoAttached) { 
    logEvent("SERVO", "Detaching Lid");
    lidServo.detach(); 
    lidServoAttached = false; 
  } 
}

void attachBinServos() { 
  if (!binServosAttached) { 
    logEvent("SERVO", "Attaching Bins");
    servoLeft.setPeriodHertz(50);
    servoRight.setPeriodHertz(50);
    servoLeft.attach(SERVO_LEFT_PIN, 500, 2400); 
    servoRight.attach(SERVO_RIGHT_PIN, 500, 2400); 
    binServosAttached = true; 
  } 
}

void detachBinServos() { 
  if (binServosAttached) { 
    logEvent("SERVO", "Detaching Bins");
    servoLeft.detach(); 
    servoRight.detach(); 
    binServosAttached = false; 
  } 
}

void attachBOMotors() {
  if (!boMotorsAttached) {
    logEvent("MOTORS", "Attaching Motors");
    ledcAttach(ENA, pwmFreq, pwmResolution); 
    ledcAttach(ENB, pwmFreq, pwmResolution); 
    boMotorsAttached = true;
  }
}

void detachBOMotors() {
  if (boMotorsAttached) {
    logEvent("MOTORS", "Detaching Motors");
    ledcDetach(ENA); 
    ledcDetach(ENB);
    pinMode(ENA, OUTPUT); 
    digitalWrite(ENA, LOW);
    pinMode(ENB, OUTPUT); 
    digitalWrite(ENB, LOW);
    digitalWrite(IN1, LOW); 
    digitalWrite(IN2, LOW); 
    digitalWrite(IN3, LOW); 
    digitalWrite(IN4, LOW);
    boMotorsAttached = false;
  }
}

// ==========================================================
// BIN MECHANICS
// ==========================================================
void moveBinToDump() { 
  attachBinServos(); 
  servoLeft.write(LEFT_DUMP); 
  delay(150); 
  servoRight.write(RIGHT_DUMP); 
  delay(1500); 
}

void moveBinToInitial() { 
  attachBinServos(); 
  for (int i = 90; i >= 0; i--) { 
    servoLeft.write(LEFT_INITIAL + i); 
    servoRight.write(RIGHT_INITIAL - i); 
    delay(10); 
  } 
  servoLeft.write(LEFT_INITIAL); 
  servoRight.write(RIGHT_INITIAL); 
  delay(RETURN_POWER_HOLD_MS); 
}

void setBinInitialDirect() { 
  attachBinServos(); 
  servoLeft.write(LEFT_INITIAL); 
  servoRight.write(RIGHT_INITIAL); 
  delay(1000); 
}

void setLidClosed() { 
  attachLidServo(); 
  lidServo.write(LID_CLOSED); 
  delay(1000); 
}

void setLidOpen() { 
  attachLidServo(); 
  lidServo.write(LID_OPEN); 
  delay(1000); 
}

void runDumpSequence() {
  logEvent("DUMP", "Starting dump sequence");
  setLED(1, 1, 1);
  setLidOpen(); 
  moveBinToDump(); 
  delay(3000); 
  moveBinToInitial(); 
  setLidClosed();
  detachLidServo(); 
  detachBinServos();
}

// ==========================================================
// MOTOR COMMANDS
// ==========================================================
void stopMotors() {
  if(boMotorsAttached) { 
    ledcWrite(ENA, 0); 
    ledcWrite(ENB, 0); 
  }
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, LOW);
}

void moveForwardSmooth() {
  ledcWrite(ENA, BASE_SPEED); 
  ledcWrite(ENB, BASE_SPEED);
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH);  
}

void moveBackward() {
  ledcWrite(ENA, BASE_SPEED); 
  ledcWrite(ENB, BASE_SPEED);
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW); 
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);  
}

void spinRightSmooth() {
  ledcWrite(ENA, TURN_SPEED); 
  ledcWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH); 
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);  
}

void spinLeftSmooth() {
  ledcWrite(ENA, TURN_SPEED); 
  ledcWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH);  
}

void pivotRightSmooth() {
  ledcWrite(ENA, TURN_SPEED); 
  ledcWrite(ENB, 0); 
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, LOW);  
}

void pivotLeftSmooth() {
  ledcWrite(ENA, 0); 
  ledcWrite(ENB, TURN_SPEED);
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW); 
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH); 
}

// ==========================================================
// NAVIGATION FUNCTIONS (AUTO MODE)
// ==========================================================
void handleMagneticLoss() {
  if (searchStage == 0) { 
    searchStage = 1; 
    lostTime = millis(); 
  }
  unsigned long timeSinceLost = millis() - lostTime;
  
  if (searchStage == 1) {
    pivotRightSmooth(); 
    if (timeSinceLost > 300) { 
      searchStage = 2; 
      lostTime = millis(); 
    }
  } else if (searchStage == 2) {
    pivotLeftSmooth(); 
    if (timeSinceLost > 700) { 
      searchStage = 3; 
    }
  } else { 
    spinRightSmooth(); 
  }
}

bool getUltrasonicDistance(int &distance) {
  if (lidServoAttached) detachLidServo(); 
  if (binServosAttached) detachBinServos();
  
  long totalDuration = 0; 
  int validSamples = 0;
  
  for (int sample = 0; sample < 3; sample++) {
    digitalWrite(TRIG_PIN, LOW); 
    delayMicroseconds(2); 
    digitalWrite(TRIG_PIN, HIGH); 
    delayMicroseconds(10); 
    digitalWrite(TRIG_PIN, LOW);
    long duration = pulseIn(ECHO_PIN, HIGH, 20000);
    if (duration > 0) { 
      totalDuration += duration; 
      validSamples++; 
    } 
    delay(30); 
  }
  
  if (validSamples > 0) {
    distance = (totalDuration / validSamples) * 0.034 / 2;
    if (distance < 2 || distance > 200) { 
      distance = BIN_HEIGHT; 
      return false; 
    } 
    return true;
  }
  distance = BIN_HEIGHT; 
  return false;
}

void navigateUntilMarker(bool returningHome) {
  logEvent("NAV", returningHome ? "Heading HOME" : "Heading to DUMP");
  
  while (true) {
    if (colorSensorOK) {
      uint16_t r, g, b, c;
      tcs.getRawData(&r, &g, &b, &c);
      float greenToRedRatio = (float)g / r;
      
      if (greenToRedRatio < GREEN_TO_RED_RATIO_THRESHOLD) {
        stopMotors();
        if ((millis() / 250) % 2 == 0) setLED(1, 0, 0);
        else setLED(0, 0, 0);
        delay(50);
        continue;
      }
    }
    
    if (magSensorOK) {
      int16_t x, y, z;
      I2C_Mag.beginTransmission(QMC5883P_ADDR); 
      I2C_Mag.write(X_LSB_REG); 
      I2C_Mag.endTransmission(false); 
      I2C_Mag.requestFrom(QMC5883P_ADDR, 6);

      if (I2C_Mag.available() == 6) {
        x = (I2C_Mag.read() | (I2C_Mag.read() << 8)); 
        y = (I2C_Mag.read() | (I2C_Mag.read() << 8)); 
        z = (I2C_Mag.read() | (I2C_Mag.read() << 8));
        long magnitude = sqrt((long)x*x + (long)y*y + (long)z*z);
        
        if (magnitude > MARKER_THRESHOLD) {
          stopMotors(); 
          logEvent("NAV", "MARKER ZONE DETECTED"); 
          delay(1000); 
          return; 
        } 
        else if (magnitude > STRIP_THRESHOLD) {
          moveForwardSmooth(); 
          searchStage = 0;
          if (returningHome) setLED(0, 1, 0);
          else setLED(1, 0, 0);
        } else {
          handleMagneticLoss();
          if ((millis() / 250) % 2 == 0) setLED(1, 0, 0);
          else setLED(0, 0, 0);
        }
      }
    } else {
      moveForwardSmooth();
      if (returningHome) setLED(0, 1, 0);
      else setLED(1, 0, 0);
    }
    
    delay(20);
  }
}

void performUTurn() {
  logEvent("NAV", "U-Turn");
  setLED(0, 1, 1);
  spinRightSmooth(); 
  delay(1200); 
  
  if (magSensorOK) {
    while (true) {
      int16_t x, y, z;
      I2C_Mag.beginTransmission(QMC5883P_ADDR); 
      I2C_Mag.write(X_LSB_REG); 
      I2C_Mag.endTransmission(false); 
      I2C_Mag.requestFrom(QMC5883P_ADDR, 6);

      if (I2C_Mag.available() == 6) {
        x = (I2C_Mag.read() | (I2C_Mag.read() << 8)); 
        y = (I2C_Mag.read() | (I2C_Mag.read() << 8)); 
        z = (I2C_Mag.read() | (I2C_Mag.read() << 8));
        if (sqrt((long)x*x + (long)y*y + (long)z*z) > STRIP_THRESHOLD) {
          stopMotors(); 
          break; 
        }
      }
      delay(20);
    }
  } else {
    stopMotors();
  }
  
  delay(1000); 
}

// ==========================================================
// SIMPLIFIED MANUAL CONTROL
// ==========================================================
void handleManualControl() {
  static unsigned long lastCommandTime = 0;
  
  // Handle dump trigger
  if (myData.manualDump == 1) {
    isBusy = true;
    logEvent("MANUAL", "Manual dump triggered");
    runDumpSequence();
    myData.manualDump = 0;
    isBusy = false;
    lastCommandTime = millis();
    return;
  }

  attachBOMotors();
  
  // Update command timestamp if joystick active
  if (myData.joyX != 0 || myData.joyY != 0) {
    lastCommandTime = millis();
  }
  
  // Only move if command is recent (within last 500ms)
  if (millis() - lastCommandTime < 500) {
    if (myData.joyX == 1) {
      moveForwardSmooth();
      setLED(0, 0, 1); // Blue
    } else if (myData.joyX == 2) {
      moveBackward();
      setLED(0, 0, 1); // Blue
    } else if (myData.joyY == 1) {
      spinLeftSmooth();
      setLED(0, 0, 1); // Blue
    } else if (myData.joyY == 2) {
      spinRightSmooth();
      setLED(0, 0, 1); // Blue
    } else {
      stopMotors();
      updateStandbyLED();
    }
  } else {
    stopMotors();
    updateStandbyLED();
  }
}

// ==========================================================
// AUTO MODE CYCLE
// ==========================================================
void updateInternalData() {
  int dist;
  if (getUltrasonicDistance(dist)) {
    myData.rawDistance = dist; 
  } else {
    myData.rawDistance = BIN_HEIGHT;
  }
  myData.rawDistance = constrain(myData.rawDistance, 2, BIN_HEIGHT + 10);
  myData.fillLevel = map(myData.rawDistance, BIN_HEIGHT, FULL_THRESHOLD, 0, 100);
  myData.fillLevel = constrain(myData.fillLevel, 0, 100);
  logEvent("DATA", "Fill: " + String(myData.fillLevel) + "%");
}

void handleNormalCycle() {
  isBusy = true;
  setLED(0, 1, 0);
  
  myData.lidStatus = 1;
  if (foundGateway) esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));

  setLidOpen(); 
  delay(OPEN_DELAY); 
  setLidClosed(); 
  detachLidServo(); 
  delay(1000); 
  updateInternalData();
  
  updateStandbyLED();
  
  myData.lidStatus = 0; 
  if (foundGateway) { 
    esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData)); 
  }

  if (myData.fillLevel >= FLIP_TRIGGER_PERCENT) {
    attachBOMotors();        
    navigateUntilMarker(false);
    detachBOMotors();        
    runDumpSequence();
    attachBOMotors();        
    performUTurn();
    navigateUntilMarker(true);
    performUTurn();
    detachBOMotors();       
    delay(1000);
    updateInternalData();
    updateStandbyLED();      
  }

  lidCloseTime = millis();
  isBusy = false;
}

// ==========================================================
// ESP-NOW COMMUNICATION
// ==========================================================
void scanChannels() {
  static int chan = 1;
  chan++; if (chan > 13) chan = 1;
  esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE);
  if (esp_now_is_peer_exist(gatewayMac)) esp_now_del_peer(gatewayMac);
  peerInfo.channel = chan; 
  esp_now_add_peer(&peerInfo);
}

void onSend(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) foundGateway = true; 
  else if (foundGateway) foundGateway = false;
}

// SIMPLIFIED RECEIVE - Just update values, no complex logic
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(DataStruct)) {
    DataStruct temp;
    memcpy(&temp, data, sizeof(temp));
    
    logEvent("CMD", String(temp.controlMode ? "MAN" : "AUT") + 
             " X:" + String(temp.joyX) + " Y:" + String(temp.joyY));
    
    myData.controlMode = temp.controlMode;
    myData.joyX = temp.joyX;
    myData.joyY = temp.joyY;
    myData.manualDump = temp.manualDump;
  }
}

// ==========================================================
// SETUP
// ==========================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  logEvent("BOOT", "Starting initialization...");
  
  pinMode(IR_PIN, INPUT_PULLUP); 
  pinMode(TRIG_PIN, OUTPUT); 
  pinMode(ECHO_PIN, INPUT);
  pinMode(IN1, OUTPUT); 
  pinMode(IN2, OUTPUT); 
  pinMode(IN3, OUTPUT); 
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); 
  pinMode(ENB, OUTPUT);
  pinMode(RGB_R, OUTPUT); 
  pinMode(RGB_G, OUTPUT); 
  pinMode(RGB_B, OUTPUT);

  for(int i = 0; i < 6; i++) {
    setLED(0, 0, 1); delay(250);
    setLED(0, 0, 0); delay(250);
  }

  ESP32PWM::allocateTimer(0); 
  ESP32PWM::allocateTimer(1); 
  ESP32PWM::allocateTimer(2);
  detachBOMotors();

  I2C_Mag.begin(MAG_SDA, MAG_SCL, 100000);
  delay(100);
  I2C_Color.begin(COLOR_SDA, COLOR_SCL, 100000);
  delay(100);
  
  scanI2CDevices(I2C_Mag, "Magnetometer Bus");
  scanI2CDevices(I2C_Color, "Color Sensor Bus");
  
  initMagnetometer();
  initColorSensor();

  lidServo.setPeriodHertz(50); 
  servoLeft.setPeriodHertz(50); 
  servoRight.setPeriodHertz(50);
  setBinInitialDirect(); 
  detachBinServos(); 
  setLidClosed(); 
  detachLidServo();

  WiFi.mode(WIFI_STA); 
  WiFi.disconnect();
  
  if (esp_now_init() == ESP_OK) {
    esp_now_register_send_cb(onSend);
    esp_now_register_recv_cb(onDataRecv);
    memcpy(peerInfo.peer_addr, gatewayMac, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);
    logEvent("ESP-NOW", "Initialized");
  } else {
    logEvent("ERROR", "ESP-NOW init failed");
  }

  myData.lidStatus = 0;
  myData.fillLevel = 0;
  myData.rawDistance = BIN_HEIGHT;
  myData.controlMode = 0;
  myData.joyX = 0;
  myData.joyY = 0;
  myData.manualDump = 0;
  
  updateInternalData();
  updateStandbyLED();
  
  logEvent("BOOT", "Ready");
}

// ==========================================================
// MAIN LOOP - SIMPLIFIED
// ==========================================================
void loop() {
  if (myData.controlMode == 1) {
    // MANUAL MODE - Just respond to commands
    handleManualControl();
  } else {
    // AUTO MODE - Normal operation
    if (!isBusy && digitalRead(IR_PIN) == LOW && (millis() - lidCloseTime > COOLDOWN_TIME)) {
      delay(50);
      if (digitalRead(IR_PIN) == LOW) handleNormalCycle();
    }
  }

  // Background communication - only to main gateway
  if (!isBusy && (millis() - lastAttemptTime >= 1000)) {
    lastAttemptTime = millis(); 
    if (!foundGateway) {
      myData.lidStatus = -1;
      scanChannels();
    }
    esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));
  }
  delay(10);
}