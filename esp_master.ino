#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <ThingerESP32.h>

/* -------- THINGER.IO CREDENTIALS -------- */
#define USERNAME            "Gauth_xo"
#define DEVICE_ID           "espbin"
#define DEVICE_CREDENTIAL   "yl_qfg8SuidJRq%D"

/* -------- WIFI CONFIG -------- */
#define WIFI_SSID           "S20fe"
#define WIFI_PASSWORD       "admin123"

ThingerESP32 thing(USERNAME, DEVICE_ID, DEVICE_CREDENTIAL);

/* -------- DATA STRUCTURE (Must match Slave) -------- */
struct __attribute__((packed)) DataStruct {
  int32_t lidStatus;
  int32_t irTriggered;
  int32_t distance;
};

DataStruct incomingData;

/* -------- RECEIVE CALLBACK (Corrected for Core 3.0.7) -------- */
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len == sizeof(DataStruct)) {
    memcpy(&incomingData, data, sizeof(incomingData));
    Serial.printf("📥 ESP-NOW Received | Lid: %d | Dist: %d | RSSI: %d\n", 
                  incomingData.lidStatus, incomingData.distance, info->rx_ctrl->rssi);
  }
}

void setup() {
  Serial.begin(115200);

  // 1. Connect to WiFi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  // 2. DISABLE POWER SAVING (Critical for ESP-NOW + WiFi)
  esp_wifi_set_ps(WIFI_PS_NONE);
  
  Serial.println("\n✅ Gateway Online");
  Serial.print("📡 WiFi Channel: "); Serial.println(WiFi.channel());
  Serial.print("🆔 My MAC Address: "); Serial.println(WiFi.macAddress());

  // 3. Init ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW Init Failed");
    return;
  }

  // Use the correct cast for the 3.0.x core
  esp_now_register_recv_cb(esp_now_recv_cb_t(onReceive));

  // 4. Cloud Resource
  thing["bin_data"] >> [](pson& out){
    out["lid_status"] = incomingData.lidStatus;
    out["ir_triggered"] = incomingData.irTriggered;
    out["distance_cm"] = incomingData.distance;
  };
}

void loop() {
  thing.handle();
}