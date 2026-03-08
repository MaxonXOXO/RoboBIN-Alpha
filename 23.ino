#define BLYNK_TEMPLATE_ID "TMPL3cNrCwckM"
#define BLYNK_TEMPLATE_NAME "Robo Bin"
#define BLYNK_AUTH_TOKEN "TyQeBi0xabNrg_b1zGYIX2LvkoK2UyCK"

#define BLYNK_PRINT Serial
#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <esp_now.h>
#include <esp_wifi.h>

char ssid[] = "hotspot";
char pass[] = "admin123";

struct __attribute__((packed)) DataStruct {
  int32_t lidStatus;
  int32_t fillLevel;
  int32_t rawDistance;
  int32_t controlMode;
  int32_t joyX;
  int32_t joyY;
  int32_t manualDump;
};

DataStruct outgoingData;  // Renamed to clarify this is data WE send
DataStruct incomingData;
DataStruct lastBlynkData; 

// IMPORTANT: This MUST match the robot's gatewayMac
uint8_t robotMac[] = {0x08, 0xA6, 0xF7, 0xB1, 0x51, 0x00};  // Changed to match robot

#define VPIN_LID_STATUS    V1  
#define VPIN_FILL_PERCENT  V0
#define V_MODE             V2
#define V_JOY_X            V3
#define V_JOY_Y            V4
#define V_DUMP_BTN         V5
#define V_DUMP_LED         V6

void sendToRobot() {
  esp_err_t result = esp_now_send(robotMac, (uint8_t *) &outgoingData, sizeof(outgoingData));
  if (result == ESP_OK) {
    Serial.println("Command sent to robot");
  } else {
    Serial.println("Failed to send command");
  }
}

BLYNK_WRITE(V_MODE) { 
  outgoingData.controlMode = param.asInt(); 
  Serial.printf("Mode set to: %s\n", outgoingData.controlMode ? "MANUAL" : "AUTO");
  sendToRobot(); 
}

BLYNK_WRITE(V_JOY_X) { 
  if (outgoingData.controlMode == 1) {
    outgoingData.joyX = param.asInt(); 
    sendToRobot(); 
    
    // Auto-reset joystick after 100ms to prevent continuous movement
    delay(100);
    outgoingData.joyX = 0;
    sendToRobot();
  }
}

BLYNK_WRITE(V_JOY_Y) { 
  if (outgoingData.controlMode == 1) {
    outgoingData.joyY = param.asInt(); 
    sendToRobot(); 
    
    // Auto-reset joystick after 100ms
    delay(100);
    outgoingData.joyY = 0;
    sendToRobot();
  }
}

BLYNK_WRITE(V_DUMP_BTN) { 
  if (param.asInt() == 1) {
    outgoingData.manualDump = 1;
    Serial.println("Manual dump triggered");
    sendToRobot(); 
    
    // Auto-reset dump trigger
    delay(100);
    outgoingData.manualDump = 0;
    sendToRobot();
    
    Blynk.virtualWrite(V_DUMP_BTN, 0);
  }
}

void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(DataStruct)) {
    memcpy(&incomingData, data, sizeof(incomingData));
    
    bool statusChanged = (incomingData.lidStatus != lastBlynkData.lidStatus);
    bool fillChanged = (abs(incomingData.fillLevel - lastBlynkData.fillLevel) >= 2);

    if (statusChanged || fillChanged) {
      Blynk.virtualWrite(VPIN_LID_STATUS, incomingData.lidStatus);
      Blynk.virtualWrite(VPIN_FILL_PERCENT, incomingData.fillLevel);
      
      if (incomingData.manualDump == 1 || incomingData.lidStatus == 1) {
        Blynk.virtualWrite(V_DUMP_LED, 255); 
      } else {
        Blynk.virtualWrite(V_DUMP_LED, 0);
      }
      
      lastBlynkData = incomingData; 
      
      Serial.printf("Robot -> Lid: %d | Fill: %d%% | Mode: %s | RSSI: %d\n", 
                    incomingData.lidStatus, 
                    incomingData.fillLevel,
                    incomingData.controlMode ? "MANUAL" : "AUTO",
                    info->rx_ctrl->rssi);
    }
  }
}

void setup() {
  Serial.begin(115200);
  
  // Initialize data structures
  memset(&outgoingData, 0, sizeof(outgoingData));
  memset(&incomingData, 0, sizeof(incomingData));
  lastBlynkData.lidStatus = -1;
  lastBlynkData.fillLevel = -1;

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
  esp_wifi_set_ps(WIFI_PS_NONE);
  
  Serial.println("✅ Blynk Master Online");

  if (esp_now_init() != ESP_OK) {
    Serial.println("❌ ESP-NOW Init Failed");
    return;
  }

  esp_now_register_recv_cb(onReceive);
  
  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, robotMac, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("❌ Failed to add robot peer");
  } else {
    Serial.println("✅ Robot peer added successfully");
  }
}

void loop() {
  Blynk.run();
}