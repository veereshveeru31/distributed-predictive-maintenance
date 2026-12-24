#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>

// ---------- Pins ----------
#define STEP_PIN     2
#define DIR_PIN      3
#define EN_PIN       4      // A4988 enable: LOW = driver on
#define RELAY_PIN    5
#define LED_PIN      6
#define SETPOINT_PIN 26     // ADC0
#define RELAY_ON_LEVEL HIGH // change to LOW if your relay is active-low

// ---------- Network ----------
#define WIFI_SSID   "Wokwi-GUEST"
#define WIFI_PASS   ""
#define MQTT_BROKER "broker.emqx.io"
#define MQTT_PORT   1883
#define NODE_ID     3
#define FW_VERSION  1
#define TOPIC_UPSTREAM   "veeresh-inunity/factory/line1/nodeC/up"
#define TOPIC_DOWNSTREAM "veeresh-inunity/factory/line1/nodeC/down"

// ---------- Control ----------
#define MAX_RATE   1000.0f   // max steps per second
#define PLANT_TAU  0.5f      // simulated conveyor time constant (s)
float Kp = 1.5f, Ki = 3.0f, Kd = 0.02f;

// ---------- Protocol ----------
#define FRAME_START_BYTE 0xA5
enum MsgType : uint8_t { MSG_TELEMETRY = 1, MSG_HEARTBEAT = 2, MSG_ALERT = 3, MSG_COMMAND = 4, MSG_ACK = 5 };
enum CmdCode : uint8_t { CMD_SAFE_SHUTDOWN = 0x10, CMD_OPERATOR_RESET = 0x11 };

#pragma pack(push, 1)
struct BinaryHeader { uint8_t startByte, nodeId, msgType; uint16_t seqNum; uint8_t payloadLen; };
struct NodeCTelemetryPayload { uint16_t setpoint, speed, cmd; uint8_t state, flags; };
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

// ---------- State ----------
enum NodeState : uint8_t { BOOT, NORMAL, WARNING, CRITICAL, SAFE_SHUTDOWN };
const char* stateNames[] = {"BOOT", "NORMAL", "WARNING", "CRITICAL", "SAFE_SHUTDOWN"};
NodeState state = BOOT;
bool relayOn = false;

float setpoint = 0, speed = 0, cmd = 0;
float integral = 0, prevSpeed = 0;
uint16_t txSeq = 0;
bool pendingAlert = false;
uint8_t alertRetries = 0;
unsigned long lastAlertMs = 0;

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

void applyOutputs() {
  digitalWrite(RELAY_PIN, relayOn ? RELAY_ON_LEVEL : !RELAY_ON_LEVEL);
  digitalWrite(EN_PIN, relayOn ? LOW : HIGH);
  digitalWrite(LED_PIN, relayOn ? HIGH : LOW);
}

void setState(uint8_t s) {
  if (s == state) return;
  Serial1.printf(">> STATE %s -> %s\n", stateNames[state], stateNames[s]);
  state = (NodeState)s;
  if (s == SAFE_SHUTDOWN) {
    relayOn = false; integral = 0;
    pendingAlert = true; alertRetries = 0; lastAlertMs = 0;
  } else if (s == NORMAL) {
    relayOn = true;
  }
  applyOutputs();
}

// ---------- Frame builder ----------
void sendBinaryFrame(uint8_t msgType, const void* payload, uint8_t plen) {
  if (!mqtt.connected() || plen > 32) return;
  uint8_t frame[64];
  BinaryHeader h = {FRAME_START_BYTE, NODE_ID, msgType, txSeq++, plen};
  memcpy(frame, &h, sizeof(h));
  if (plen) memcpy(frame + sizeof(h), payload, plen);
  size_t body = sizeof(h) + plen;
  uint16_t crc = calcCRC16(frame, body);
  memcpy(frame + body, &crc, 2);
  mqtt.publish(TOPIC_UPSTREAM, frame, body + 2);
}

void mqttCallback(char* topic, byte* p, unsigned int len) {
  if (len < sizeof(BinaryHeader) + 2 || p[0] != FRAME_START_BYTE) return;
  uint16_t rxCrc; memcpy(&rxCrc, p + len - 2, 2);
  if (rxCrc != calcCRC16(p, len - 2)) return;
  BinaryHeader* h = (BinaryHeader*)p;
  if (h->nodeId != NODE_ID && h->nodeId != 0xFF) return;

  if (h->msgType == MSG_ACK) {
    pendingAlert = false;
  } else if (h->msgType == MSG_COMMAND && h->payloadLen >= 1) {
    uint8_t c = p[sizeof(BinaryHeader)];
    if (c == CMD_SAFE_SHUTDOWN) { Serial1.println("[MQTT] SAFE_SHUTDOWN command"); setState(SAFE_SHUTDOWN); }
    else if (c == CMD_OPERATOR_RESET && state == SAFE_SHUTDOWN) { Serial1.println("[MQTT] Reset command"); setState(NORMAL); }
    uint8_t ack[2] = {c, 1};
    sendBinaryFrame(MSG_ACK, ack, 2);
  }
}

// ---------- Step-response logger ----------
bool logging = false, got10 = false, got90 = false;
unsigned long tStart = 0, tLastOutside = 0;
float spStart = 0, target = 0, maxFrac = 0, t10 = 0, t90 = 0;

void trackStepResponse(unsigned long now) {
  static float lastSp = 0;
  if (fabsf(setpoint - lastSp) > 150 && state == NORMAL) {
    logging = true; tStart = now; spStart = speed; target = setpoint;
    maxFrac = 0; got10 = got90 = false; t10 = t90 = 0; tLastOutside = now;
  }
  lastSp = setpoint;
  if (!logging) return;
  float span = target - spStart;
  if (fabsf(span) < 100) { logging = false; return; }
  float frac = (speed - spStart) / span;
  float t = (now - tStart) / 1000.0f;
  if (frac > maxFrac) maxFrac = frac;
  if (!got10 && frac >= 0.1f) { got10 = true; t10 = t; }
  if (!got90 && frac >= 0.9f) { got90 = true; t90 = t; }
  if (fabsf(frac - 1.0f) > 0.02f) tLastOutside = now;
  if (now - tStart >= 6000) {
    logging = false;
    float os = (maxFrac > 1.0f) ? (maxFrac - 1.0f) * 100.0f : 0.0f;
    Serial1.printf("[STEP RESPONSE] %.0f -> %.0f steps/s | rise(10-90%%)=%.2fs | overshoot=%.1f%% | settling(2%%)=%.2fs\n",
                   spStart, target, got90 ? (t90 - t10) : -1.0f, os, (tLastOutside - tStart) / 1000.0f);
  }
}

// ---------- PID loop, every 20 ms ----------
unsigned long lastCtl = 0;
void controlStep(unsigned long now) {
  if (now - lastCtl < 20) return;
  float dt = (now - lastCtl) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastCtl = now;

  setpoint = analogRead(SETPOINT_PIN) * (MAX_RATE / 4095.0f);

  if (state != NORMAL) {
    cmd = 0;
    speed += (0 - speed) * dt / PLANT_TAU;
    speed = constrain(speed, 0.0f, MAX_RATE);
    prevSpeed = speed;
    return;
  }

  float err = setpoint - speed;
  float p = Kp * err;
  float d = -Kd * (speed - prevSpeed) / dt;
  prevSpeed = speed;

  bool saturatedHigh = (p + integral + d >= MAX_RATE) && err > 0;
  bool saturatedLow  = (p + integral + d <= 0.0f) && err < 0;
  if (!saturatedHigh && !saturatedLow) integral += Ki * err * dt;
  integral = constrain(integral, 0.0f, MAX_RATE);

  cmd = constrain(p + integral + d, 0.0f, MAX_RATE);
  speed += (cmd - speed) * dt / PLANT_TAU;
  speed = constrain(speed, 0.0f, MAX_RATE);
  trackStepResponse(now);
}

// ---------- Stepper pulses ----------
unsigned long nextStepUs = 0;
unsigned long stepCount = 0; 
void stepperRun() {
  if (state != NORMAL || speed < 5.0f) return;
  unsigned long nowUs = micros();
  if ((long)(nowUs - nextStepUs) >= 0) {
    digitalWrite(STEP_PIN, HIGH); delayMicroseconds(3); digitalWrite(STEP_PIN, LOW);
    stepCount++; 
    nextStepUs = nowUs + (unsigned long)(1000000.0f / speed);
  }
}

// ---------- Communications ----------
unsigned long lastTel = 0, lastHb = 0, lastMqtt = 0;
void commsStep(unsigned long now) {
  int wStatus = WiFi.status();
  if (wStatus == WL_CONNECTED) {
    if (!mqtt.connected() && now - lastMqtt > 5000) {
      lastMqtt = now;
      String id = "NodeC_" + String(millis()) + "_" + String(random(0xffff), HEX);
      Serial1.printf("[MQTT] Attempting connect to %s as %s...\n", MQTT_BROKER, id.c_str());
      if (mqtt.connect(id.c_str())) {
        mqtt.subscribe(TOPIC_DOWNSTREAM);
        Serial1.println("[MQTT] Node C connected to broker");
      } else {
        Serial1.printf("[MQTT] Connect failed, rc=%d\n", mqtt.state());
      }
    }
    if (mqtt.connected()) mqtt.loop();
  }

  if (now - lastHb >= 1000) {
    lastHb = now;
    HeartbeatPayload hb = {(uint8_t)state, FW_VERSION, (uint32_t)(now / 1000)};
    sendBinaryFrame(MSG_HEARTBEAT, &hb, sizeof(hb));
    Serial1.printf("[%s] wifi=%d mqtt=%d | sp=%.0f spd=%.0f cmd=%.0f relay=%d\n",
                   stateNames[state], wStatus, mqtt.connected(), setpoint, speed, cmd, relayOn);
  }
  if (now - lastTel >= 500) {
    lastTel = now;
    NodeCTelemetryPayload t = {(uint16_t)setpoint, (uint16_t)speed, (uint16_t)cmd, (uint8_t)state,
                               (uint8_t)((relayOn ? 1 : 0) | (digitalRead(EN_PIN) == LOW ? 2 : 0))};
    sendBinaryFrame(MSG_TELEMETRY, &t, sizeof(t));
  }
  if (pendingAlert && alertRetries < 3 && now - lastAlertMs >= 500) {
    alertRetries++; lastAlertMs = now;
    uint8_t code = (uint8_t)state;
    sendBinaryFrame(MSG_ALERT, &code, 1);
  }
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == 'S' || c == 's') setState(SAFE_SHUTDOWN);
    if ((c == 'R' || c == 'r') && state == SAFE_SHUTDOWN) setState(NORMAL);
  }
}

void setup() {
  Serial1.setTX(0);
  Serial1.setRX(1);
  Serial1.begin(115200);

  pinMode(STEP_PIN, OUTPUT); pinMode(DIR_PIN, OUTPUT); pinMode(EN_PIN, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT); pinMode(LED_PIN, OUTPUT);
  analogReadResolution(12);
  randomSeed(analogRead(SETPOINT_PIN) ^ micros());
  digitalWrite(DIR_PIN, HIGH);
  applyOutputs();

  Serial1.print("[WIFI] Connecting to Wokwi-GUEST");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 12000) {
    delay(250);
    Serial1.print(".");
  }
  Serial1.printf("\n[WIFI] status=%d IP=%s\n", WiFi.status(), WiFi.localIP().toString().c_str());

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);
  mqtt.setCallback(mqttCallback);

  setState(NORMAL);
  lastCtl = millis();
  Serial1.println("Node C started. S = simulate shutdown command, R = reset.");
}

void loop() {
  unsigned long now = millis();
  controlStep(now);
  stepperRun();
  commsStep(now);
}