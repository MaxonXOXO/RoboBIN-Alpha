#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <algorithm> // Required for median filter (sorting)

// Pin Definitions
const int IR_PIN = 13;
const int SERVO_PIN = 18;
const int TRIG_PIN = 5;
const int ECHO_PIN = 21;

// Configuration
const int BIN_HEIGHT = 13;       // 15cm = 0% Full
const int FULL_THRESHOLD = 3;    // 3cm = 100% Full
const int LID_OPEN_ANGLE = 100;
const int LID_CLOSED_ANGLE = 0;
const int OPEN_DELAY = 2500;     

// Gateway MAC Address
uint8_t gatewayMac[] = {0x08, 0xA6, 0xF7, 0xB1, 0x51, 0x00};

/* -------- DATA STRUCTURE -------- */
struct __attribute__((packed)) DataStruct {
  int32_t lidStatus;      
  int32_t fillLevel;      
  int32_t rawDistance;    
};

DataStruct myData;
esp_now_peer_info_t peerInfo;

/* -------- STATE VARIABLES -------- */
int currentChannel = 1;
bool foundGateway = false;
unsigned long lastAttemptTime = 0;
const int SCAN_INTERVAL = 1000;   

Servo lidServo;
bool isLidOpen = false;
unsigned long lidCloseTime = 0;
const int COOLDOWN_TIME = 2000; 

/* -------- SEND CALLBACK -------- */
void onSend(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    if (!foundGateway) {
      Serial.printf("\n✨ Master Found on Channel %d!\n", currentChannel);
      foundGateway = true;
    }
  } else if (foundGateway) {
    foundGateway = false;
    Serial.println("\n📡 Connection lost. Scanning...");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IR_PIN, INPUT_PULLUP); 
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  ESP32PWM::allocateTimer(0);
  lidServo.setPeriodHertz(50);
  lidServo.detach();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) return;
  esp_now_register_send_cb(onSend);

  memcpy(peerInfo.peer_addr, gatewayMac, 6);
  peerInfo.encrypt = false;
  
  Serial.println("System Initialized. 15cm-3cm Snappy Logic.");
}

void loop() {
  // --- 1. Event: IR Triggered ---
  if (digitalRead(IR_PIN) == LOW && !isLidOpen && (millis() - lidCloseTime > COOLDOWN_TIME)) {
    delay(50); // Debounce
    if (digitalRead(IR_PIN) == LOW) {
      handleFullBinCycle();
    }
  }

  // --- 2. Connection Management (Auto-Scan) ---
  // This is critical for ESP-NOW to work when the Master is on a WiFi channel
  if (!foundGateway) {
    unsigned long currentMillis = millis();
    if (currentMillis - lastAttemptTime >= SCAN_INTERVAL) {
      lastAttemptTime = currentMillis;
      scanChannels();
      
      // Send a dummy packet to test the channel
      myData.lidStatus = -1; 
      esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));
    }
  }
}

void handleFullBinCycle() {
  isLidOpen = true; 
  myData.lidStatus = 1;
  
  Serial.println(">>> CYCLE START: User Detected");
  
  // Attach and Open
  lidServo.attach(SERVO_PIN, 500, 2400); 
  delay(50); 
  lidServo.write(LID_OPEN_ANGLE);
  
  // Send status immediately
  if (foundGateway) esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));

  delay(OPEN_DELAY); 
  
  // Close
  lidServo.write(LID_CLOSED_ANGLE);
  delay(1200); 
  lidServo.detach(); 

  // --- MEASURE FILL LEVEL AFTER CLOSING ---
  Serial.println(">>> Action: Lid Closed. Measuring Fill Level...");
  delay(500); // Settle time
  
  calculateAndSendFill();
  
  lidCloseTime = millis();
  isLidOpen = false; 
  Serial.println(">>> CYCLE END: Status Updated");
}

void calculateAndSendFill() {
  const int numReadings = 5;
  int readings[numReadings];

  // Snappy Burst for accuracy
  for(int i = 0; i < numReadings; i++) {
    digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long duration = pulseIn(ECHO_PIN, HIGH, 25000);
    readings[i] = (duration > 0) ? (duration * 0.034 / 2) : BIN_HEIGHT;
    delay(10); 
  }

  std::sort(readings, readings + numReadings);
  int medianDistance = readings[numReadings / 2];

  // Map 15cm (0%) to 3cm (100%)
  int percentage = map(medianDistance, BIN_HEIGHT, FULL_THRESHOLD, 0, 100);
  percentage = constrain(percentage, 0, 100);
  
  myData.lidStatus = 0; 
  myData.fillLevel = percentage;
  myData.rawDistance = medianDistance;

  Serial.printf("Result: %d cm | Fill Level: %d%%\n", medianDistance, percentage);
  
  if (foundGateway) esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));
}

void scanChannels() {
  currentChannel++;
  if (currentChannel > 13) currentChannel = 1;
  esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_is_peer_exist(gatewayMac)) esp_now_del_peer(gatewayMac);
  peerInfo.channel = currentChannel;
  esp_now_add_peer(&peerInfo);
  Serial.printf("Searching for Master on Ch %d...\r", currentChannel);
}