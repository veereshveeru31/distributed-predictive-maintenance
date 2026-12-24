#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <esp_task_wdt.h>

// ---------- Pins ----------
#define DHT_PIN    4
#define GAS_PIN    34
#define FLAME_PIN  27
#define ESTOP_PIN  13
#define BUZZER_PIN 25
#define LED_PIN    2

// ---------- Network ----------
#define WIFI_SSID   "Wokwi-GUEST"
#define WIFI_PASS   ""
#define MQTT_BROKER "broker.emqx.io"
#define MQTT_PORT   1883
#define NODE_ID     2
#define FW_VERSION  1
#define WDT_TIMEOUT_S 20
#define TOPIC_UPSTREAM   "veeresh-inunity/factory/line1/nodeB/up"
#define TOPIC_DOWNSTREAM "veeresh-inunity/factory/line1/nodeB/down"

// ---------- Thresholds (hysteresis) ----------
#define TEMP_WARN_ON   60.0f
#define TEMP_WARN_OFF  55.0f
#define TEMP_CRIT_ON   80.0f
#define TEMP_CRIT_OFF  75.0f
#define GAS_WARN_ON    2000
#define GAS_WARN_OFF   1700
#define GAS_CRIT_ON    3000

// ---------- Protocol ----------
#define FRAME_START_BYTE 0xA5
enum MsgType : uint8_t { MSG_TELEMETRY = 1, MSG_HEARTBEAT = 2, MSG_ALERT = 3, MSG_COMMAND = 4, MSG_ACK = 5 };
enum CmdCode : uint8_t { CMD_SAFE_SHUTDOWN = 0x10, CMD_OPERATOR_RESET = 0x11 };

#pragma pack(push, 1)
struct BinaryHeader { uint8_t startByte, nodeId, msgType; uint16_t seqNum; uint8_t payloadLen; };
struct NodeBTelemetryPayload {
  int16_t  temp_x100;
  uint16_t hum_x100;
  uint16_t gas_raw;
  uint8_t  state;
  uint8_t  flags;      // bit0 tempValid, bit1 flame, bit2 estop
};
struct HeartbeatPayload { uint8_t state; uint8_t fwVersion; uint32_t uptimeSec; };
#pragma pack(pop)

uint16_t calcCRC16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

// ---------- Shared state ----------
enum NodeState : uint8_t { BOOT, NORMAL, WARNING, CRITICAL, SAFE_SHUTDOWN };
const char* stateNames[] = {"BOOT", "NORMAL", "WARNING", "CRITICAL", "SAFE_SHUTDOWN"};

struct Shared {
  NodeState state = BOOT;
  float temp = 0, hum = 0;
  bool  tempValid = false;
  int   gas = 0;
  bool  flame = false;
  bool  estopPressed = false;
  bool  estopLatched = false;
  bool  resetRequested = false;
  uint16_t txSeq = 0;
  bool  pendingAlert = false;
  uint8_t alertRetries = 0;
  unsigned long lastAlertTxMs = 0;
} sys;

SemaphoreHandle_t stateMutex;
TaskHandle_t safetyTaskHandle = NULL;
DHT dht(DHT_PIN, DHT22);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

volatile unsigned long lastEstopMs = 0;
void IRAM_ATTR estopISR() {                       // ISR only wakes the safety task
  unsigned long now = millis();
  if (now - lastEstopMs > 50) {
    lastEstopMs = now;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(safetyTaskHandle, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

// ---------- Frame builder ----------
void sendBinaryFrame(uint8_t msgType, const void* payload, uint8_t payloadLen) {
  if (!mqtt.connected() || payloadLen > 32) return;
  uint8_t frame[64];
  BinaryHeader hdr;
  hdr.startByte = FRAME_START_BYTE;
  hdr.nodeId = NODE_ID;
  hdr.msgType = msgType;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  hdr.seqNum = sys.txSeq++;
  xSemaphoreGive(stateMutex);
  hdr.payloadLen = payloadLen;
  memcpy(frame, &hdr, sizeof(hdr));
  if (payloadLen) memcpy(frame + sizeof(hdr), payload, payloadLen);
  size_t bodyLen = sizeof(hdr) + payloadLen;
  uint16_t crc = calcCRC16(frame, bodyLen);
  memcpy(frame + bodyLen, &crc, 2);
  mqtt.publish(TOPIC_UPSTREAM, frame, bodyLen + 2);
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (length < sizeof(BinaryHeader) + 2 || payload[0] != FRAME_START_BYTE) return;
  uint16_t rxCrc;
  memcpy(&rxCrc, payload + length - 2, 2);
  if (rxCrc != calcCRC16(payload, length - 2)) return;
  BinaryHeader* hdr = (BinaryHeader*)payload;
  if (hdr->nodeId != NODE_ID && hdr->nodeId != 0xFF) return;

  if (hdr->msgType == MSG_ACK) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    sys.pendingAlert = false;
    xSemaphoreGive(stateMutex);
  } else if (hdr->msgType == MSG_COMMAND && hdr->payloadLen >= 1) {
    uint8_t cmd = payload[sizeof(BinaryHeader)];
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (cmd == CMD_SAFE_SHUTDOWN) { sys.state = SAFE_SHUTDOWN; Serial.println("[MQTT] Remote SAFE_SHUTDOWN"); }
    else if (cmd == CMD_OPERATOR_RESET) sys.resetRequested = true;
    xSemaphoreGive(stateMutex);
    uint8_t ack[2] = {cmd, 1};
    sendBinaryFrame(MSG_ACK, ack, 2);
  }
}

// ---------- TASK 1: sensors ----------
void SensorTask(void*) {
  esp_task_wdt_add(NULL);
  unsigned long lastDht = 0;
  for (;;) {
    esp_task_wdt_reset();
    int gas = analogRead(GAS_PIN);
    bool flame = (digitalRead(FLAME_PIN) == LOW);
    bool estop = (digitalRead(ESTOP_PIN) == LOW);

    float t = NAN, h = NAN;
    bool readDht = (millis() - lastDht >= 2000);
    if (readDht) { lastDht = millis(); t = dht.readTemperature(); h = dht.readHumidity(); }

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    sys.gas = gas; sys.flame = flame; sys.estopPressed = estop;
    if (readDht) {
      if (isnan(t) || isnan(h)) sys.tempValid = false;
      else { sys.temp = t; sys.hum = h; sys.tempValid = true; }
    }
    xSemaphoreGive(stateMutex);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ---------- TASK 2: safety (highest priority) ----------
void SafetyTask(void*) {
  esp_task_wdt_add(NULL);
  int currentBuzzerFreq = 0;   // tracks active tone so we don't restart it every 20 ms

  for (;;) {
    esp_task_wdt_reset();
    uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));   // wakes at once on e-stop

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (notified) sys.estopLatched = true;

    NodeState prev = sys.state, next = prev;
    bool hard = sys.estopLatched || sys.flame || sys.gas >= GAS_CRIT_ON;
    bool faultActive = sys.estopPressed || sys.flame || sys.gas >= GAS_WARN_OFF ||
                       (sys.tempValid && sys.temp >= TEMP_WARN_OFF);

    if (sys.resetRequested) {
      sys.resetRequested = false;
      if (prev == SAFE_SHUTDOWN && !faultActive) {
        sys.estopLatched = false; next = NORMAL; hard = false;
        Serial.println("Operator reset accepted -> NORMAL");
      } else {
        Serial.printf("Reset DENIED (state=%s, estop=%d, flame=%d, gas=%d, temp=%.1f)\n",
                      stateNames[prev], sys.estopPressed, sys.flame, sys.gas, sys.temp);
      }
    }

    if (hard) next = SAFE_SHUTDOWN;
    else if (prev != SAFE_SHUTDOWN) {
      bool tc = sys.tempValid && sys.temp >= TEMP_CRIT_ON;
      switch (prev) {
        case BOOT: next = NORMAL; break;
        case NORMAL:
          if (tc) next = CRITICAL;
          else if ((sys.tempValid && sys.temp >= TEMP_WARN_ON) || sys.gas >= GAS_WARN_ON) next = WARNING;
          break;
        case WARNING:
          if (tc) next = CRITICAL;
          else if ((!sys.tempValid || sys.temp < TEMP_WARN_OFF) && sys.gas < GAS_WARN_OFF) next = NORMAL;
          break;
        case CRITICAL:
          if (sys.tempValid && sys.temp < TEMP_CRIT_OFF) next = WARNING;
          break;
        default: break;
      }
    }
    if (next != prev) {
      sys.state = next;
      Serial.printf(">> STATE %s -> %s\n", stateNames[prev], stateNames[next]);
      if (next == CRITICAL || next == SAFE_SHUTDOWN) {
        sys.pendingAlert = true; sys.alertRetries = 0; sys.lastAlertTxMs = 0;
      }
    }
    NodeState st = sys.state;
    xSemaphoreGive(stateMutex);

    unsigned long now = millis();
    int desiredFreq = 0;
    switch (st) {
      case NORMAL: case BOOT:
        digitalWrite(LED_PIN, LOW);
        desiredFreq = 0;
        break;
      case WARNING:
        digitalWrite(LED_PIN, (now / 500) % 2);
        desiredFreq = 0;
        break;
      case CRITICAL:
        digitalWrite(LED_PIN, (now / 150) % 2);
        desiredFreq = ((now / 150) % 2) ? 2000 : 0;
        break;
      case SAFE_SHUTDOWN:
        digitalWrite(LED_PIN, HIGH);
        desiredFreq = 1000;
        break;
    }

    if (desiredFreq != currentBuzzerFreq) {
      if (desiredFreq == 0) noTone(BUZZER_PIN);
      else tone(BUZZER_PIN, desiredFreq);
      currentBuzzerFreq = desiredFreq;
    }
  }
}

// ---------- TASK 3: communications ----------
void CommsTask(void*) {
  esp_task_wdt_add(NULL);
  unsigned long lastTel = 0, lastHb = 0, lastMqtt = 0;
  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(mqttCallback);

  for (;;) {
    esp_task_wdt_reset();
    if (WiFi.status() == WL_CONNECTED) {
      if (!mqtt.connected() && millis() - lastMqtt > 5000) {
        lastMqtt = millis();
        String id = "NodeB_Safety_" + String(random(0xffff), HEX);
        esp_task_wdt_reset();
        if (mqtt.connect(id.c_str())) {
          mqtt.subscribe(TOPIC_DOWNSTREAM);
          Serial.println("[MQTT] Node B connected to broker");
        }
        esp_task_wdt_reset();
      }
      if (mqtt.connected()) mqtt.loop();
    }

    unsigned long now = millis();

    if (now - lastHb >= 1000) {
      lastHb = now;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      HeartbeatPayload hb = {(uint8_t)sys.state, FW_VERSION, (uint32_t)(now / 1000)};
      NodeState st = sys.state; float t = sys.temp; int g = sys.gas; bool f = sys.flame; bool tv = sys.tempValid;
      xSemaphoreGive(stateMutex);
      sendBinaryFrame(MSG_HEARTBEAT, &hb, sizeof(hb));
      Serial.printf("[%s] T=%.1f%s gas=%d flame=%d\n", stateNames[st], t, tv ? "" : "(INVALID)", g, f);
    }

    if (now - lastTel >= 500) {
      lastTel = now;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      NodeBTelemetryPayload tel;
      tel.temp_x100 = (int16_t)(sys.temp * 100.0f);
      tel.hum_x100  = (uint16_t)(sys.hum * 100.0f);
      tel.gas_raw   = (uint16_t)sys.gas;
      tel.state     = (uint8_t)sys.state;
      tel.flags     = (sys.tempValid ? 1 : 0) | (sys.flame ? 2 : 0) | (sys.estopPressed ? 4 : 0);
      xSemaphoreGive(stateMutex);
      sendBinaryFrame(MSG_TELEMETRY, &tel, sizeof(tel));
    }

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    bool retry = sys.pendingAlert && sys.alertRetries < 3 && (now - sys.lastAlertTxMs >= 500);
    uint8_t code = (uint8_t)sys.state;
    if (retry) { sys.alertRetries++; sys.lastAlertTxMs = now; }
    xSemaphoreGive(stateMutex);
    if (retry) sendBinaryFrame(MSG_ALERT, &code, 1);

    while (Serial.available()) {
      char c = Serial.read();
      if (c == 'R' || c == 'r') {
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        sys.resetRequested = true;
        xSemaphoreGive(stateMutex);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);
  dht.begin();
  pinMode(FLAME_PIN, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);

  esp_task_wdt_config_t wdt = { .timeout_ms = WDT_TIMEOUT_S * 1000, .idle_core_mask = 0, .trigger_panic = true };
  esp_task_wdt_reconfigure(&wdt);

  stateMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(SafetyTask, "Safety", 4096, NULL, 4, &safetyTaskHandle, 1);
  xTaskCreatePinnedToCore(SensorTask, "Sensor", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(CommsTask,  "Comms",  6144, NULL, 1, NULL, 0);
  attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), estopISR, FALLING);   // after the task exists
  Serial.println("Node B (Environment + Safety) initialized. Type R to reset after SAFE_SHUTDOWN.");
}

void loop() { vTaskDelete(NULL); }