/*
 * Sky-Spy Remote ID Receiver - ESP32-C6 Adaptation
 * Based on colonelpanichacks/Sky-Spy
 * Modified for ESP32-C6 (single-core RISC-V, WiFi 6, BLE 5)
 *
 * NeoPixel LED colors:
 * - RED flash    = new drone detected for the first time
 * - BLUE flash   = known drone sending updated data
 * - GREEN pulse  = heartbeat (drone still in range)
 * - OFF          = no drones detected
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <nvs_flash.h>
#include "opendroneid.h"
#include "odid_wifi.h"
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <Adafruit_NeoPixel.h>

// ESP32-C6 Feather NeoPixel
#define NEOPIXEL_PIN 9
#define NEOPIXEL_POWER_PIN 20
#define NUM_PIXELS 1

Adafruit_NeoPixel pixel(NUM_PIXELS, NEOPIXEL_PIN, NEO_GRB + NEO_KHZ800);

struct id_data {
  uint8_t  mac[6];
  int      rssi;
  uint32_t last_seen;
  char     op_id[ODID_ID_SIZE + 1];
  char     uav_id[ODID_ID_SIZE + 1];
  double   lat_d;
  double   long_d;
  double   base_lat_d;
  double   base_long_d;
  int      altitude_msl;
  int      height_agl;
  int      speed;
  int      heading;
  int      flag;
};

void callback(void *, wifi_promiscuous_pkt_type_t);
void send_json_fast(const id_data *UAV);
void buzzerTask(void *parameter);

#define MAX_UAVS 8
id_data uavs[MAX_UAVS] = {0};
unsigned long last_status = 0;
unsigned long last_heartbeat = 0;

volatile bool device_in_range = false;
volatile bool trigger_detection_beep = false;   // New drone (RED)
volatile bool trigger_update_flash = false;     // Existing drone update (BLUE)
volatile bool trigger_heartbeat_beep = false;   // Heartbeat (GREEN)
static portMUX_TYPE buzzerMux = portMUX_INITIALIZER_UNLOCKED;

static QueueHandle_t printQueue;

// Returns pointer to UAV slot. Sets *is_new to true if this is a new drone
id_data* next_uav(uint8_t* mac, bool *is_new) {
  *is_new = false;
  for (int i = 0; i < MAX_UAVS; i++) {
    if (memcmp(uavs[i].mac, mac, 6) == 0)
      return &uavs[i];
  }
  *is_new = true;
  for (int i = 0; i < MAX_UAVS; i++) {
    if (uavs[i].mac[0] == 0)
      return &uavs[i];
  }
  return &uavs[0];
}

// BLE scanning removed - causes hangs on ESP32-C6 with WiFi promiscuous mode

void ledTask(void *parameter) {
  for (;;) {
    // Check for NEW drone detection (RED)
    portENTER_CRITICAL(&buzzerMux);
    bool do_detection = trigger_detection_beep;
    if (do_detection) trigger_detection_beep = false;
    portEXIT_CRITICAL(&buzzerMux);

    if (do_detection) {
      Serial.println("NEW DRONE DETECTED!");
      // 3 bright red flashes
      for (int i = 0; i < 3; i++) {
        pixel.setPixelColor(0, pixel.Color(255, 0, 0));
        pixel.show();
        vTaskDelay(pdMS_TO_TICKS(150));
        pixel.setPixelColor(0, 0);
        pixel.show();
        vTaskDelay(pdMS_TO_TICKS(100));
      }
    }

    // Check for EXISTING drone update (BLUE)
    portENTER_CRITICAL(&buzzerMux);
    bool do_update = trigger_update_flash;
    if (do_update) trigger_update_flash = false;
    portEXIT_CRITICAL(&buzzerMux);

    if (do_update) {
      // Quick blue flash
      pixel.setPixelColor(0, pixel.Color(0, 0, 255));
      pixel.show();
      vTaskDelay(pdMS_TO_TICKS(50));
      pixel.setPixelColor(0, 0);
      pixel.show();
    }

    // Check for heartbeat (GREEN)
    portENTER_CRITICAL(&buzzerMux);
    bool do_heartbeat = trigger_heartbeat_beep;
    if (do_heartbeat) trigger_heartbeat_beep = false;
    portEXIT_CRITICAL(&buzzerMux);

    if (do_heartbeat) {
      Serial.println("Heartbeat: Drone still in range");
      // Gentle green pulse
      for (int b = 0; b <= 100; b += 10) {
        pixel.setPixelColor(0, pixel.Color(0, b, 0));
        pixel.show();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
      for (int b = 100; b >= 0; b -= 10) {
        pixel.setPixelColor(0, pixel.Color(0, b, 0));
        pixel.show();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }

    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

void send_json_fast(const id_data *UAV) {
  char mac_str[18];
  snprintf(mac_str, sizeof(mac_str), "%02x:%02x:%02x:%02x:%02x:%02x",
           UAV->mac[0], UAV->mac[1], UAV->mac[2],
           UAV->mac[3], UAV->mac[4], UAV->mac[5]);
  char json_msg[384];
  snprintf(json_msg, sizeof(json_msg),
    "{\"mac\":\"%s\",\"rssi\":%d,\"drone_lat\":%.6f,\"drone_long\":%.6f,"
    "\"drone_altitude\":%d,\"height_agl\":%d,\"speed\":%d,\"heading\":%d,"
    "\"pilot_lat\":%.6f,\"pilot_long\":%.6f,\"basic_id\":\"%s\",\"op_id\":\"%s\","
    "\"src\":\"wifi\"}",
    mac_str, UAV->rssi, UAV->lat_d, UAV->long_d,
    UAV->altitude_msl, UAV->height_agl, UAV->speed, UAV->heading,
    UAV->base_lat_d, UAV->base_long_d, UAV->uav_id, UAV->op_id);
  Serial.println(json_msg);
}

void callback(void *buffer, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;

  wifi_promiscuous_pkt_t *packet = (wifi_promiscuous_pkt_t *)buffer;
  uint8_t *payload = packet->payload;
  int length = packet->rx_ctrl.sig_len;

  // NAN Action Frames
  static const uint8_t nan_dest[6] = {0x51, 0x6f, 0x9a, 0x01, 0x00, 0x00};
  if (length > 16 && memcmp(nan_dest, &payload[4], 6) == 0) {
    ODID_UAS_Data localUAS;
    memset(&localUAS, 0, sizeof(localUAS));
    char mac_buf[6];
    if (odid_wifi_receive_message_pack_nan_action_frame(&localUAS, mac_buf, payload, length) == 0) {
      id_data UAV;
      memset(&UAV, 0, sizeof(UAV));
      memcpy(UAV.mac, &payload[10], 6);
      UAV.rssi = packet->rx_ctrl.rssi;
      UAV.last_seen = millis();

      if (localUAS.BasicIDValid[0])
        strncpy(UAV.uav_id, (char *)localUAS.BasicID[0].UASID, ODID_ID_SIZE);
      if (localUAS.LocationValid) {
        UAV.lat_d = localUAS.Location.Latitude;
        UAV.long_d = localUAS.Location.Longitude;
        UAV.altitude_msl = (int)localUAS.Location.AltitudeGeo;
        UAV.height_agl = (int)localUAS.Location.Height;
        UAV.speed = (int)localUAS.Location.SpeedHorizontal;
        UAV.heading = (int)localUAS.Location.Direction;
      }
      if (localUAS.SystemValid) {
        UAV.base_lat_d = localUAS.System.OperatorLatitude;
        UAV.base_long_d = localUAS.System.OperatorLongitude;
      }
      if (localUAS.OperatorIDValid)
        strncpy(UAV.op_id, (char *)localUAS.OperatorID.OperatorId, ODID_ID_SIZE);

      bool is_new = false;
      id_data* storedUAV = next_uav(UAV.mac, &is_new);
      *storedUAV = UAV;
      storedUAV->flag = 1;

      portENTER_CRITICAL_ISR(&buzzerMux);
      if (is_new) {
        trigger_detection_beep = true;
      } else {
        trigger_update_flash = true;
      }
      device_in_range = true;
      last_heartbeat = millis();
      portEXIT_CRITICAL_ISR(&buzzerMux);

      {
        id_data tmp = *storedUAV;
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSendFromISR(printQueue, &tmp, &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
      }
    }
  }
  // WiFi Beacon Frames with Vendor IE
  else if (payload[0] == 0x80 && length > 38) {
    int offset = 36;
    while (offset + 2 < length) {
      int typ = payload[offset];
      int len = payload[offset + 1];
      if (len == 0 || offset + 2 + len > length) break;  // Bounds check
      if ((typ == 0xdd) && (len >= 5) &&
          (((payload[offset + 2] == 0x90 && payload[offset + 3] == 0x3a && payload[offset + 4] == 0xe6)) ||
           ((payload[offset + 2] == 0xfa && payload[offset + 3] == 0x0b && payload[offset + 4] == 0xbc)))) {
        int j = offset + 7;
        int remaining = (offset + 2 + len) - j;
        if (j < length && remaining > 0) {
          ODID_UAS_Data localUAS;
          memset(&localUAS, 0, sizeof(localUAS));
          odid_message_process_pack(&localUAS, &payload[j], remaining);

          id_data UAV;
          memset(&UAV, 0, sizeof(UAV));
          memcpy(UAV.mac, &payload[10], 6);
          UAV.rssi = packet->rx_ctrl.rssi;
          UAV.last_seen = millis();

          if (localUAS.BasicIDValid[0])
            strncpy(UAV.uav_id, (char *)localUAS.BasicID[0].UASID, ODID_ID_SIZE);
          if (localUAS.LocationValid) {
            UAV.lat_d = localUAS.Location.Latitude;
            UAV.long_d = localUAS.Location.Longitude;
            UAV.altitude_msl = (int)localUAS.Location.AltitudeGeo;
            UAV.height_agl = (int)localUAS.Location.Height;
            UAV.speed = (int)localUAS.Location.SpeedHorizontal;
            UAV.heading = (int)localUAS.Location.Direction;
          }
          if (localUAS.SystemValid) {
            UAV.base_lat_d = localUAS.System.OperatorLatitude;
            UAV.base_long_d = localUAS.System.OperatorLongitude;
          }
          if (localUAS.OperatorIDValid)
            strncpy(UAV.op_id, (char *)localUAS.OperatorID.OperatorId, ODID_ID_SIZE);

          bool is_new_b = false;
          id_data* storedUAV = next_uav(UAV.mac, &is_new_b);
          *storedUAV = UAV;
          storedUAV->flag = 1;

          portENTER_CRITICAL_ISR(&buzzerMux);
          if (is_new_b) {
            trigger_detection_beep = true;
          } else {
            trigger_update_flash = true;
          }
          device_in_range = true;
          last_heartbeat = millis();
          portEXIT_CRITICAL_ISR(&buzzerMux);

          {
            id_data tmp = *storedUAV;
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            xQueueSendFromISR(printQueue, &tmp, &xHigherPriorityTaskWoken);
            if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
          }
        }
      }
      offset += len + 2;
    }
  }
}

void printerTask(void *param) {
  id_data UAV;
  for (;;) {
    if (xQueueReceive(printQueue, &UAV, portMAX_DELAY)) {
      send_json_fast(&UAV);
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);  // Extra delay for C6 USB CDC

  Serial.println("\n========================================");
  Serial.println("Sky-Spy Remote ID Receiver (ESP32-C6)");
  Serial.println("WiFi scanning active | NeoPixel enabled");
  Serial.println("RED=New drone  BLUE=Update  GREEN=Heartbeat");
  Serial.println("========================================");

  // Power on NeoPixel (shared with I2C power on C6 Feather)
  pinMode(NEOPIXEL_POWER_PIN, OUTPUT);
  digitalWrite(NEOPIXEL_POWER_PIN, HIGH);
  delay(10);

  // Initialize NeoPixel
  pixel.begin();
  pixel.setBrightness(50);
  pixel.show();

  // Boot sequence: R -> G -> B
  pixel.setPixelColor(0, pixel.Color(255, 0, 0));
  pixel.show(); delay(200);
  pixel.setPixelColor(0, pixel.Color(0, 255, 0));
  pixel.show(); delay(200);
  pixel.setPixelColor(0, pixel.Color(0, 0, 255));
  pixel.show(); delay(200);
  pixel.setPixelColor(0, 0);
  pixel.show();

  nvs_flash_init();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_wifi_set_promiscuous(true);
  esp_wifi_set_promiscuous_rx_cb(&callback);
  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE);

  printQueue = xQueueCreate(MAX_UAVS, sizeof(id_data));

  // ESP32-C6 is single core - use xTaskCreate
  xTaskCreate(printerTask, "PrinterTask", 10000, NULL, 1, NULL);
  xTaskCreate(ledTask, "LEDTask", 4096, NULL, 1, NULL);

  memset(uavs, 0, sizeof(uavs));

  Serial.println("Scanning for Remote ID beacons...");
}

void loop() {
  unsigned long current_millis = millis();

  if ((current_millis - last_status) > 60000UL) {
    Serial.println("still scanning...");
    last_status = current_millis;
  }

  portENTER_CRITICAL(&buzzerMux);
  bool in_range = device_in_range;
  portEXIT_CRITICAL(&buzzerMux);

  if (in_range) {
    if (current_millis - last_heartbeat >= 5000) {
      portENTER_CRITICAL(&buzzerMux);
      trigger_heartbeat_beep = true;
      portEXIT_CRITICAL(&buzzerMux);
      last_heartbeat = current_millis;
    }

    bool drone_still_detected = false;
    for (int i = 0; i < MAX_UAVS; i++) {
      if (uavs[i].mac[0] != 0 && (current_millis - uavs[i].last_seen) < 7000) {
        drone_still_detected = true;
        break;
      }
    }

    if (!drone_still_detected) {
      Serial.println("Drone out of range");
      portENTER_CRITICAL(&buzzerMux);
      device_in_range = false;
      portEXIT_CRITICAL(&buzzerMux);
    }
  }
}
