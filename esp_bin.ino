#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>

// Pin Definitions
const int IR_PIN = 13;
const int SERVO_PIN = 18;
const int TRIG_PIN = 5;
const int ECHO_PIN = 21;

// Configuration
const int BIN_HEIGHT = 16;
const int LID_OPEN_ANGLE = 100;
const int LID_CLOSED_ANGLE = 0;
const int OPEN_DELAY = 2000;

// Gateway MAC Address (Master ESP32)
uint8_t gatewayMac[] = {0x08, 0xA6, 0xF7, 0xB1, 0x51, 0x00};

/* -------- DATA STRUCTURE (Aligned with Master) -------- */
struct __attribute__((packed)) DataStruct {
  int32_t lidStatus;      // 0: Closed, 1: Open
  int32_t irTriggered;    // 0: No, 1: Yes
  int32_t distance;       // Raw distance in cm
};

DataStruct myData;
esp_now_peer_info_t peerInfo;

/* -------- SCANNING STATE -------- */
int currentChannel = 1;
bool foundGateway = false;
unsigned long lastAttemptTime = 0;
const int SCAN_INTERVAL = 1000;  // 1 second per channel during scan
const int STEADY_INTERVAL = 2000; // Update cloud every 2 seconds when locked

// Components
Servo lidServo;
int lastDistance = -1;
bool isLidOpen = false;

/* -------- SEND CALLBACK -------- */
void onSend(const uint8_t *mac_addr, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    if (!foundGateway) {
      Serial.printf("\n✨ Master Found and Locked on Channel %d!\n", currentChannel);
      foundGateway = true;
    }
  } else {
    if (foundGateway) {
      Serial.println("\n📡 Connection lost. Starting Auto-Scan...");
      foundGateway = false;
    }
  }
}

void setup() {
  Serial.begin(115200);

  // 1. Hardware Pins
  pinMode(IR_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  lidServo.setPeriodHertz(50);
  lidServo.attach(SERVO_PIN, 500, 2400); 
  lidServo.write(LID_CLOSED_ANGLE);

  // 2. WiFi Setup
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  // 3. Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("Error initializing ESP-NOW");
    return;
  }

  esp_now_register_send_cb(onSend);

  // 4. Peer Config Template
  memcpy(peerInfo.peer_addr, gatewayMac, 6);
  peerInfo.encrypt = false;
  
  Serial.println("Smart Dustbin: Auto-Scanning for Master...");
}

void loop() {
  // --- A. Lid Logic (Real-time) ---
  int irStatus = digitalRead(IR_PIN);
  if (irStatus == LOW && !isLidOpen) {
    handleLidOpening();
  }

  // --- B. ESP-NOW Scanning & Sending Logic ---
  unsigned long currentMillis = millis();
  unsigned long interval = foundGateway ? STEADY_INTERVAL : SCAN_INTERVAL;

  if (currentMillis - lastAttemptTime >= interval) {
    lastAttemptTime = currentMillis;

    if (!foundGateway) {
      // Rotate through channels 1-13
      currentChannel++;
      if (currentChannel > 13) currentChannel = 1;
      
      // Force hardware to new channel
      esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE);
      
      // Update peer registration
      if (esp_now_is_peer_exist(gatewayMac)) {
        esp_now_del_peer(gatewayMac);
      }
      peerInfo.channel = currentChannel;
      esp_now_add_peer(&peerInfo);
      
      Serial.printf("Searching Channel %d...\r", currentChannel);
    }

    // Update Telemetry Data
    if (!isLidOpen) {
      updateDistance();
    }
    
    myData.lidStatus = isLidOpen ? 1 : 0;
    myData.irTriggered = (irStatus == LOW) ? 1 : 0;

    // Send the packet
    esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));
  }
}

void handleLidOpening() {
  isLidOpen = true;
  lidServo.write(LID_OPEN_ANGLE);
  Serial.println("Action: Lid Open");
  
  // High priority status update
  myData.lidStatus = 1;
  esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));

  delay(OPEN_DELAY);
  
  lidServo.write(LID_CLOSED_ANGLE);
  delay(800); 
  
  isLidOpen = false;
  myData.lidStatus = 0;
  lastDistance = -1; // Force new reading next loop
  Serial.println("Action: Lid Closed");
  
  esp_now_send(gatewayMac, (uint8_t *) &myData, sizeof(myData));
}

void updateDistance() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  int currentDistance = duration * 0.034 / 2;
  
  if (duration > 0) {
    myData.distance = currentDistance;
    if (currentDistance != lastDistance) {
      lastDistance = currentDistance;
      Serial.print("Monitoring Dist: "); Serial.print(lastDistance); Serial.println(" cm");
    }
  }
}