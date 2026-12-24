#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <arduinoFFT.h>
#include <esp_task_wdt.h>
#include <math.h>

// ==========================================
// 1. HARDWARE PINS & NETWORK CONFIG
// ==========================================
#define SDA_PIN       21
#define SCL_PIN       22
#define LOAD_POT_PIN  34
#define LED_PIN       2

#define WIFI_SSID     "Wokwi-GUEST"
#define WIFI_PASS     ""
#define MQTT_BROKER "broker.emqx.io"
#define MQTT_PORT     1883

#define NODE_ID       1
#define FW_VERSION    1
#define WDT_TIMEOUT_S 20

#define TOPIC_UPSTREAM   "veeresh-inunity/factory/line1/nodeA/up"
#define TOPIC_DOWNSTREAM "veeresh-inunity/factory/line1/nodeA/down"

// ==========================================
// 2. THRESHOLDS (HYSTERESIS)
// ==========================================
#define VIB_WARN_ON     2.5f
#define VIB_WARN_OFF    2.0f
#define VIB_CRIT_ON     5.0f
#define VIB_CRIT_OFF    4.2f

#define LOAD_WARN_ON    2600
#define LOAD_WARN_OFF   2300
#define LOAD_CRIT_ON    3500
#define LOAD_CRIT_OFF   3200

// ==========================================
// 3. FFT CONFIGURATION
// ==========================================
#define SAMPLES         256
#define SAMPLING_FREQ   1000.0

double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, SAMPLING_FREQ);

// ==========================================
// 4. BINARY PROTOCOL
// ==========================================
#define FRAME_START_BYTE 0xA5

enum MsgType : uint8_t {
  MSG_TELEMETRY = 0x01,
  MSG_HEARTBEAT = 0x02,
  MSG_ALERT     = 0x03,
  MSG_COMMAND   = 0x04,
  MSG_ACK       = 0x05
};

enum CmdCode : uint8_t {
  CMD_SAFE_SHUTDOWN  = 0x10,
  CMD_OPERATOR_RESET = 0x11,
  CMD_OTA_MANIFEST   = 0x20
};

#pragma pack(push, 1)
struct BinaryHeader {
  uint8_t  startByte;
  uint8_t  nodeId;
  uint8_t  msgType;
  uint16_t seqNum;
  uint8_t  payloadLen;
};

struct NodeATelemetryPayload {
  uint16_t rms_x100;
  uint16_t peakFreq_x10;
  uint16_t kurtosis_x100;
  uint16_t load_raw;
  uint8_t  state;
  uint8_t  sensorFlags;
};

struct HeartbeatPayload {
  uint8_t  state;
  uint8_t  fwVersion;
  uint32_t uptimeSec;
};
#pragma pack(pop)

uint16_t calcCRC16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

// ==========================================
// 5. SHARED STATE & FREERTOS HANDLES
// ==========================================
enum NodeState : uint8_t {
  BOOT          = 0,
  NORMAL        = 1,
  WARNING       = 2,
  CRITICAL      = 3,
  SAFE_SHUTDOWN = 4
};
const char* stateNames[] = {"BOOT", "NORMAL", "WARNING", "CRITICAL", "SAFE_SHUTDOWN"};

struct MotorMetrics {
  float rmsVib;
  float peakFreq;
  float kurtosis;
  int   loadRaw;
  bool  mpuValid;
  bool  loadValid;
  bool  anomalyDetected;
};

struct SharedSystemState {
  NodeState state;
  MotorMetrics latest;
  uint16_t txSeq;
  bool pendingAlertAck;
  uint8_t alertRetries;
  unsigned long lastAlertTxMs;
};

SharedSystemState sysState = {BOOT, {0, 0, 0, 0, false, true, false}, 0, false, 0, 0};
SemaphoreHandle_t stateMutex;
QueueHandle_t metricsQueue;

Adafruit_MPU6050 mpu;
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// ==========================================
// 6. BINARY FRAME BUILDER & MQTT HANDLER
// ==========================================
void sendBinaryFrame(uint8_t msgType, const void* payload, uint8_t payloadLen) {
  if (!mqtt.connected() || payloadLen > 32) return;

  uint8_t frame[64];
  BinaryHeader hdr;
  hdr.startByte  = FRAME_START_BYTE;
  hdr.nodeId     = NODE_ID;
  hdr.msgType    = msgType;

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  hdr.seqNum     = sysState.txSeq++;
  xSemaphoreGive(stateMutex);

  hdr.payloadLen = payloadLen;

  memcpy(frame, &hdr, sizeof(BinaryHeader));
  if (payloadLen > 0 && payload != nullptr) {
    memcpy(frame + sizeof(BinaryHeader), payload, payloadLen);
  }

  size_t bodyLen = sizeof(BinaryHeader) + payloadLen;
  uint16_t crc = calcCRC16(frame, bodyLen);
  memcpy(frame + bodyLen, &crc, sizeof(uint16_t));

  mqtt.publish(TOPIC_UPSTREAM, frame, bodyLen + sizeof(uint16_t));
}

void mqttCallback(char* topic, byte* payload, unsigned int length) {
  if (length < sizeof(BinaryHeader) + 2) return;
  if (payload[0] != FRAME_START_BYTE) return;

  uint16_t rxCrc;
  memcpy(&rxCrc, payload + length - 2, 2);
  if (rxCrc != calcCRC16(payload, length - 2)) return;

  BinaryHeader* hdr = (BinaryHeader*)payload;
  if (hdr->nodeId != NODE_ID && hdr->nodeId != 0xFF) return;

  if (hdr->msgType == MSG_ACK) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    sysState.pendingAlertAck = false;
    xSemaphoreGive(stateMutex);
    Serial.println("[MQTT] Alert ACK received from Gateway");
  } else if (hdr->msgType == MSG_COMMAND && hdr->payloadLen >= 1) {
    uint8_t cmd = payload[sizeof(BinaryHeader)];
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (cmd == CMD_SAFE_SHUTDOWN) {
      sysState.state = SAFE_SHUTDOWN;
      Serial.println("[MQTT] Remote SAFE_SHUTDOWN received");
    } else if (cmd == CMD_OPERATOR_RESET && sysState.state == SAFE_SHUTDOWN) {
      sysState.state = NORMAL;
      Serial.println("[MQTT] Operator reset ACCEPTED -> NORMAL");
    }
    xSemaphoreGive(stateMutex);

    uint8_t ackPayload[2] = {cmd, 0x01};
    sendBinaryFrame(MSG_ACK, ackPayload, 2);
  }
}

// ==========================================
// 7. FREERTOS TASKS
// ==========================================

// TASK 1: Vibration sampling + FFT
void VibrationFftTask(void* pvParameters) {
  esp_task_wdt_add(NULL);
  bool mpuReady = mpu.begin();
  if (mpuReady) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setFilterBandwidth(MPU6050_BAND_260_HZ);
    Wire.setClock(400000);                         // CHANGED: faster I2C
  }

  for (;;) {
    esp_task_wdt_reset();

    if (!mpuReady) {
      mpuReady = mpu.begin();
      if (mpuReady) Wire.setClock(400000);         // CHANGED
    }

    double sumSq = 0.0;
    double mean = 0.0;
    bool readOk = mpuReady;

    TickType_t lastWake = xTaskGetTickCount();     // CHANGED: timing reference

    for (int i = 0; i < SAMPLES; i++) {
      sensors_event_t a, g, temp;
      if (readOk && mpu.getEvent(&a, &g, &temp)) {
        double mag = sqrt(a.acceleration.x * a.acceleration.x +
                          a.acceleration.y * a.acceleration.y +
                          a.acceleration.z * a.acceleration.z);
        double dynVib = fabs(mag - 9.81);
        vReal[i] = dynVib;
        vImag[i] = 0.0;
        mean += dynVib;
      } else {
        readOk = false;
        vReal[i] = 0.0;
        vImag[i] = 0.0;
      }
      vTaskDelayUntil(&lastWake, 1);               // CHANGED: exactly 1 ms = 1 kHz
    }

    mean /= SAMPLES;
    double m2 = 0.0, m4 = 0.0;
    for (int i = 0; i < SAMPLES; i++) {
      double diff = vReal[i] - mean;
      double d2 = diff * diff;
      sumSq += vReal[i] * vReal[i];
      m2 += d2;
      m4 += d2 * d2;
    }

    float rms = (float)sqrt(sumSq / SAMPLES);
    float kurtosis = (m2 > 1e-6) ? (float)((m4 / SAMPLES) / pow(m2 / SAMPLES, 2)) : 3.0f;

    for (int i = 0; i < SAMPLES; i++) vReal[i] -= mean;   // CHANGED: remove DC before FFT

    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    double peakFreq = FFT.majorPeak();
    if (!readOk || rms < 0.05f) peakFreq = 0.0;

    int loadRaw = analogRead(LOAD_POT_PIN);
    bool loadValid = (loadRaw >= 0 && loadRaw <= 4095);
    bool anomaly = (kurtosis > 6.0f && rms > 1.0f);

    MotorMetrics m = {rms, (float)peakFreq, kurtosis, loadRaw, readOk, loadValid, anomaly};
    xQueueOverwrite(metricsQueue, &m);

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// TASK 2: State machine + LED
void HealthMonitorTask(void* pvParameters) {
  esp_task_wdt_add(NULL);
  MotorMetrics cur = {0};

  for (;;) {
    esp_task_wdt_reset();

    if (xQueuePeek(metricsQueue, &cur, pdMS_TO_TICKS(50)) == pdTRUE) {
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      sysState.latest = cur;
      NodeState prev = sysState.state;
      NodeState next = prev;

      if (prev != SAFE_SHUTDOWN) {
        switch (prev) {
          case BOOT:
            next = NORMAL;
            break;
          case NORMAL:
            if ((cur.mpuValid && cur.rmsVib >= VIB_CRIT_ON) ||
                (cur.loadValid && cur.loadRaw >= LOAD_CRIT_ON)) {
              next = CRITICAL;
            } else if ((cur.mpuValid && cur.rmsVib >= VIB_WARN_ON) ||
                       (cur.loadValid && cur.loadRaw >= LOAD_WARN_ON)) {
              next = WARNING;
            }
            break;
          case WARNING:
            if ((cur.mpuValid && cur.rmsVib >= VIB_CRIT_ON) ||
                (cur.loadValid && cur.loadRaw >= LOAD_CRIT_ON)) {
              next = CRITICAL;
            } else if ((!cur.mpuValid || cur.rmsVib < VIB_WARN_OFF) &&
                       (!cur.loadValid || cur.loadRaw < LOAD_WARN_OFF)) {
              next = NORMAL;
            }
            break;
          case CRITICAL:
            if ((!cur.mpuValid || cur.rmsVib < VIB_CRIT_OFF) &&
                (!cur.loadValid || cur.loadRaw < LOAD_CRIT_OFF)) {
              next = WARNING;
            }
            break;
          default:
            break;
        }
      }

      if (next != prev) {
        sysState.state = next;
        Serial.printf(">> MOTOR STATE %s -> %s\n", stateNames[prev], stateNames[next]);
        if (next == CRITICAL || next == SAFE_SHUTDOWN) {
          sysState.pendingAlertAck = true;
          sysState.alertRetries = 0;
          sysState.lastAlertTxMs = 0;
        }
      }

      NodeState activeState = sysState.state;
      xSemaphoreGive(stateMutex);

      unsigned long now = millis();
      switch (activeState) {
        case BOOT:
        case NORMAL:
          digitalWrite(LED_PIN, LOW);
          break;
        case WARNING:
          digitalWrite(LED_PIN, (now / 500) % 2);
          break;
        case CRITICAL:
          digitalWrite(LED_PIN, (now / 150) % 2);
          break;
        case SAFE_SHUTDOWN:
          digitalWrite(LED_PIN, HIGH);
          break;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(50));                 // CHANGED: MAIN FIX, lets the FFT task run
  }
}

// TASK 3: Comms (MQTT, heartbeat, telemetry)
void CommsTask(void* pvParameters) {
  esp_task_wdt_add(NULL);
  unsigned long lastTelemetryMs = 0;
  unsigned long lastHeartbeatMs = 0;
  unsigned long lastMqttAttemptMs = 0;

  wifiClient.setTimeout(2);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(mqttCallback);

  for (;;) {
    esp_task_wdt_reset();

    if (WiFi.status() == WL_CONNECTED) {
      if (!mqtt.connected() && millis() - lastMqttAttemptMs > 5000) {
        lastMqttAttemptMs = millis();
        String clientId = "NodeA_MotorHealth_" + String(random(0xffff), HEX);
        esp_task_wdt_reset();
        if (mqtt.connect(clientId.c_str())) {
          mqtt.subscribe(TOPIC_DOWNSTREAM);
          Serial.println("[MQTT] Node A connected to broker");
        }
        esp_task_wdt_reset();
      }
      if (mqtt.connected()) {
        mqtt.loop();
      }
    }

    unsigned long now = millis();

    // 1. Heartbeat every 1000 ms
    if (now - lastHeartbeatMs >= 1000) {
      lastHeartbeatMs = now;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      HeartbeatPayload hb = {sysState.state, FW_VERSION, (uint32_t)(now / 1000)};
      MotorMetrics m = sysState.latest;
      NodeState st = sysState.state;
      xSemaphoreGive(stateMutex);

      sendBinaryFrame(MSG_HEARTBEAT, &hb, sizeof(HeartbeatPayload));

      Serial.printf("[%s] RMS=%.2f m/s2 | PeakFreq=%.1f Hz | Kurt=%.2f | Load=%d\n",
                    stateNames[st], m.rmsVib, m.peakFreq, m.kurtosis, m.loadRaw);
    }

    // 2. Telemetry every 500 ms
    if (now - lastTelemetryMs >= 500) {
      lastTelemetryMs = now;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      MotorMetrics m = sysState.latest;
      uint8_t flags = (m.mpuValid ? 0x01 : 0) |
                      (m.loadValid ? 0x02 : 0) |
                      (m.anomalyDetected ? 0x04 : 0);
      NodeATelemetryPayload tel = {
        (uint16_t)(m.rmsVib * 100.0f),
        (uint16_t)(m.peakFreq * 10.0f),
        (uint16_t)(m.kurtosis * 100.0f),
        (uint16_t)m.loadRaw,
        (uint8_t)sysState.state,
        flags
      };
      xSemaphoreGive(stateMutex);

      sendBinaryFrame(MSG_TELEMETRY, &tel, sizeof(NodeATelemetryPayload));
    }

    // 3. Critical alert retry (up to 3 times until ACK)
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    bool needRetry = sysState.pendingAlertAck &&
                     (sysState.alertRetries < 3) &&
                     (now - sysState.lastAlertTxMs >= 500);
    if (needRetry) {
      sysState.alertRetries++;
      sysState.lastAlertTxMs = now;
      uint8_t alertCode = (uint8_t)sysState.state;
      xSemaphoreGive(stateMutex);
      sendBinaryFrame(MSG_ALERT, &alertCode, 1);
    } else {
      xSemaphoreGive(stateMutex);
    }

    // 4. Local serial reset ('R')
    while (Serial.available()) {
      char c = Serial.read();
      if (c == 'R' || c == 'r') {
        xSemaphoreTake(stateMutex, portMAX_DELAY);
        if (sysState.state == SAFE_SHUTDOWN) {
          sysState.state = NORMAL;
          Serial.println("[SERIAL] Operator reset ACCEPTED -> NORMAL");
        }
        xSemaphoreGive(stateMutex);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ==========================================
// 8. SETUP & ENTRY POINT
// ==========================================
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  pinMode(LED_PIN, OUTPUT);

  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = WDT_TIMEOUT_S * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_task_wdt_reconfigure(&wdt_config);

  stateMutex   = xSemaphoreCreateMutex();
  metricsQueue = xQueueCreate(1, sizeof(MotorMetrics));

  xTaskCreatePinnedToCore(HealthMonitorTask, "HealthTask", 4096, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(VibrationFftTask,  "FftTask",    8192, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(CommsTask,         "CommsTask",  6144, NULL, 1, NULL, 0);

  Serial.println("Node A (Motor Vibration + 256-pt FFT) initialized.");
}

void loop() {
  vTaskDelete(NULL);
}