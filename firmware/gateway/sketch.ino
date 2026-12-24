
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------- Network ----------
#define WIFI_SSID   "Wokwi-GUEST"
#define WIFI_PASS   ""
#define MQTT_BROKER "broker.emqx.io"
#define MQTT_PORT   1883

#define TOPIC_NODES_IN "veeresh-inunity/factory/line1/+/up"
#define TOPIC_FORWARD  "veeresh-inunity/factory/line1/gateway/fwd"
#define TOPIC_NODEC_DOWN "veeresh-inunity/factory/line1/nodeC/down"

// ---------- Protocol ----------
#define FRAME_START_BYTE 0xA5
#define GW_NODE_ID       0

#define MSG_TELEMETRY    1
#define MSG_HEARTBEAT    2
#define MSG_ALERT        3
#define MSG_COMMAND      4
#define MSG_ACK          5
#define MSG_NODE_STATUS  6

#define CMD_SAFE_SHUTDOWN  0x10
#define CMD_OPERATOR_RESET 0x11

#define ST_NORMAL        1
#define ST_WARNING       2
#define ST_CRITICAL      3
#define ST_SAFE_SHUTDOWN 4

#define OFFLINE_AFTER_MS 15000
#define BUF_SIZE         200
#define MAX_FRAME        48

#define SHUTDOWN_RETRY_MS 5000
#define MAX_RETRIES       3

// ---------- Pins ----------
#define LED_GREEN  25
#define LED_YELLOW 26
#define LED_RED    27

Adafruit_SSD1306 display(128, 64, &Wire, -1);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

const char* nodeTopicName[] = {
  "gateway", "nodeA", "nodeB", "nodeC"
};

const char nodeLabel[] = {'G', 'A', 'B', 'C'};

enum NodeStatus : uint8_t {
  UNKNOWN_NODE = 0,
  ONLINE = 1,
  OFFLINE = 2
};

const char* statusText[] = {
  "--     ", "ONLINE ", "OFFLINE"
};

// ---------- Node information ----------
struct NodeInfo {
  NodeStatus status = UNKNOWN_NODE;
  unsigned long lastHb = 0;

  uint16_t lastSeq = 0;
  bool haveSeq = false;

  uint32_t lastUptime = 0;
  bool haveUptime = false;

  uint16_t rx = 0;
  uint16_t lost = 0;
  uint16_t dup = 0;

  uint8_t machineState = 0;
};

NodeInfo nodes[4];

uint16_t crcErrors = 0;
uint16_t badFrames = 0;
uint16_t txSeq = 0;

bool simUplinkOffline = false;

// ---------- Safety variables ----------
bool shutdownLatched = false;
bool shutdownConfirmed = false;
bool shutdownPending = false;
bool shutdownFailed = false;

uint8_t shutdownRetries = 0;

unsigned long shutdownStart = 0;
unsigned long lastShutdownSend = 0;

bool nodeCOutputsOff = false;

// ---------- Ring buffer ----------
struct Frame {
  uint8_t len;
  uint8_t data[MAX_FRAME];
};

Frame buf[BUF_SIZE];

int bufHead = 0;
int bufTail = 0;
int bufCount = 0;

uint32_t dropped = 0;

void bufPush(const uint8_t* d, uint8_t len) {
  if (bufCount == BUF_SIZE) {
    bufTail = (bufTail + 1) % BUF_SIZE;
    bufCount--;
    dropped++;
  }

  buf[bufHead].len = len;
  memcpy(buf[bufHead].data, d, len);

  bufHead = (bufHead + 1) % BUF_SIZE;
  bufCount++;
}

// ---------- CRC ----------
uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;

  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];

    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 1)
        ? (crc >> 1) ^ 0xA001
        : crc >> 1;
    }
  }

  return crc;
}

bool linkUp() {
  return !simUplinkOffline && mqtt.connected();
}

// ---------- Binary frame builder ----------
size_t buildFrame(
  uint8_t* out,
  uint8_t nodeId,
  uint8_t type,
  const uint8_t* payload,
  uint8_t plen
) {
  out[0] = FRAME_START_BYTE;
  out[1] = nodeId;
  out[2] = type;

  out[3] = txSeq & 0xFF;
  out[4] = txSeq >> 8;
  txSeq++;

  out[5] = plen;

  if (plen) {
    memcpy(out + 6, payload, plen);
  }

  uint16_t crc = crc16(out, 6 + plen);

  out[6 + plen] = crc & 0xFF;
  out[7 + plen] = crc >> 8;

  return 8 + plen;
}

// ---------- Alert acknowledgement ----------
void sendAck(uint8_t target) {
  uint8_t frame[16];
  uint8_t payload[2] = {MSG_ALERT, 1};

  size_t len = buildFrame(
    frame, target, MSG_ACK, payload, 2
  );

  char topic[80];

  snprintf(
    topic,
    sizeof(topic),
    "veeresh-inunity/factory/line1/%s/down",
    nodeTopicName[target]
  );

  mqtt.publish(topic, frame, len);
}

// ---------- Send shutdown command ----------
void sendShutdownCommand() {
  if (!mqtt.connected()) return;

  uint8_t frame[16];
  uint8_t payload[1] = {CMD_SAFE_SHUTDOWN};

  size_t len = buildFrame(
    frame,
    3,
    MSG_COMMAND,
    payload,
    1
  );

  shutdownRetries++;
  lastShutdownSend = millis();

  bool sent = mqtt.publish(
    TOPIC_NODEC_DOWN,
    frame,
    len
  );

  Serial.printf(
    "[SAFETY] Shutdown command to Node C, attempt %u of %u\n",
    shutdownRetries,
    MAX_RETRIES
  );

  if (!sent) {
    Serial.println("[SAFETY] MQTT publish failed");
  }
}

// ---------- Trigger shutdown ----------
void triggerShutdown(uint8_t source, uint8_t state) {
  if (shutdownLatched) return;

  shutdownLatched = true;
  shutdownConfirmed = false;
  shutdownPending = true;
  shutdownFailed = false;

  shutdownRetries = 0;
  shutdownStart = millis();

  Serial.printf(
    "[SAFETY] Node %c %s detected\n",
    nodeLabel[source],
    state == ST_CRITICAL
      ? "CRITICAL"
      : "SAFE_SHUTDOWN"
  );

  Serial.println(
    "[SAFETY] Sending SAFE_SHUTDOWN to Node C"
  );

  sendShutdownCommand();
}

// ---------- Confirm shutdown ----------
void confirmShutdown(const char* source) {
  if (!shutdownLatched || shutdownConfirmed) return;

  shutdownConfirmed = true;
  shutdownPending = false;
  shutdownFailed = false;

  Serial.printf(
    "[SAFETY] Shutdown confirmed by %s in %lu ms\n",
    source,
    millis() - shutdownStart
  );
}

// ---------- Monitor shutdown ----------
void monitorShutdown() {
  if (!shutdownPending || shutdownConfirmed) return;
  if (!mqtt.connected()) return;

  if (shutdownRetries == 0) {
    sendShutdownCommand();
    return;
  }

  if (millis() - lastShutdownSend >= SHUTDOWN_RETRY_MS) {
    if (shutdownRetries < MAX_RETRIES) {
      sendShutdownCommand();
    } else {
      shutdownPending = false;
      shutdownFailed = true;

      Serial.println(
        "[SAFETY] WARNING: Shutdown confirmation not received!"
      );
    }
  }
}

// ---------- Check machine state ----------
void processMachineState(uint8_t node, uint8_t state) {
  if (state > ST_SAFE_SHUTDOWN) return;

  uint8_t previousState = nodes[node].machineState;

  nodes[node].machineState = state;

  if (previousState != state) {
    Serial.printf(
      "[STATE] Node %c state=%u\n",
      nodeLabel[node],
      state
    );
  }

  if (node == 1 || node == 2) {
    if (
      state == ST_CRITICAL ||
      state == ST_SAFE_SHUTDOWN
    ) {
      triggerShutdown(node, state);
    }
  }

  // Reassert shutdown if Node C restarts
  // while the Gateway safety latch is active.
  if (
    node == 3 &&
    shutdownLatched &&
    state == ST_NORMAL &&
    !shutdownPending
  ) {
    shutdownConfirmed = false;
    shutdownPending = true;
    shutdownFailed = false;
    shutdownRetries = 0;
    shutdownStart = millis();

    Serial.println(
      "[SAFETY] Node C running while shutdown latched"
    );

    sendShutdownCommand();
  }
}

// ---------- Incoming MQTT packets ----------
void onMessage(
  char* topic,
  byte* p,
  unsigned int len
) {
  if (
    len < 8 ||
    len > MAX_FRAME ||
    p[0] != FRAME_START_BYTE ||
    p[5] != len - 8
  ) {
    badFrames++;
    Serial.println("BAD FRAME dropped");
    return;
  }

  uint16_t rxCrc;
  memcpy(&rxCrc, p + len - 2, 2);

  if (rxCrc != crc16(p, len - 2)) {
    crcErrors++;

    Serial.printf(
      "CRC FAIL dropped (total %u)\n",
      crcErrors
    );

    return;
  }

  uint8_t node = p[1];
  uint8_t type = p[2];
  uint8_t plen = p[5];

  uint16_t seq;
  memcpy(&seq, p + 3, 2);

  if (node < 1 || node > 3) return;

  NodeInfo& n = nodes[node];

  // Detect reboot using heartbeat uptime.
  if (type == MSG_HEARTBEAT && plen == 6) {
    uint32_t uptime;
    memcpy(&uptime, p + 8, 4);

    if (
      n.haveUptime &&
      uptime < n.lastUptime
    ) {
      n.haveSeq = false;

      Serial.printf(
        "[SYNC] Node %c reboot detected\n",
        nodeLabel[node]
      );
    }

    n.lastUptime = uptime;
    n.haveUptime = true;
  }

  // Resynchronize after a node reconnects.
  if (
    n.status == OFFLINE ||
    n.status == UNKNOWN_NODE ||
    seq == 0
  ) {
    n.haveSeq = false;
  }

  // ---------- Sequence validation ----------
  if (n.haveSeq) {
    uint16_t delta = seq - n.lastSeq;

    if (delta == 0) {
      n.dup++;

      Serial.printf(
        "DUPLICATE %c seq=%u\n",
        nodeLabel[node],
        seq
      );

      return;
    }

    if (delta >= 32768) {
      n.dup++;

      Serial.printf(
        "OUT-OF-ORDER %c seq=%u dropped\n",
        nodeLabel[node],
        seq
      );

      return;
    }

    if (delta > 1) {
      n.lost += delta - 1;

      Serial.printf(
        "GAP %c: %u packets lost\n",
        nodeLabel[node],
        delta - 1
      );
    }
  }

  n.lastSeq = seq;
  n.haveSeq = true;
  n.rx++;

  n.lastHb = millis();

  if (n.status != ONLINE) {
    n.status = ONLINE;

    Serial.printf(
      "Node %c ONLINE\n",
      nodeLabel[node]
    );
  }

  // ---------- Telemetry ----------
  if (type == MSG_TELEMETRY) {

    // Node A telemetry: 10 bytes
    if (node == 1 && plen == 10) {
      uint8_t state = p[14];
      processMachineState(node, state);
    }

    // Node B telemetry: 8 bytes
    else if (node == 2 && plen == 8) {
      uint8_t state = p[12];
      processMachineState(node, state);
    }

    // Node C telemetry: 8 bytes
    else if (node == 3 && plen == 8) {
      uint8_t state = p[12];
      uint8_t flags = p[13];

      uint16_t command;
      memcpy(&command, p + 10, 2);

      bool relayOn = flags & 1;
      bool driverEnabled = flags & 2;

      nodeCOutputsOff =
        !relayOn &&
        !driverEnabled &&
        command == 0;

      processMachineState(node, state);

      if (
        shutdownLatched &&
        state == ST_SAFE_SHUTDOWN &&
        nodeCOutputsOff
      ) {
        confirmShutdown("Node C telemetry");
      }
    }
  }

  // ---------- Heartbeat ----------
  else if (
    type == MSG_HEARTBEAT &&
    plen == 6
  ) {
    processMachineState(node, p[6]);
  }

  // ---------- Alert ----------
  else if (type == MSG_ALERT) {
    sendAck(node);

    if (
      plen >= 1 &&
      (node == 1 || node == 2)
    ) {
      uint8_t alertCode = p[6];

      if (
        alertCode == ST_CRITICAL ||
        alertCode == ST_SAFE_SHUTDOWN
      ) {
        triggerShutdown(node, alertCode);
      }
    }
  }

  // ---------- Shutdown ACK ----------
  else if (
    type == MSG_ACK &&
    node == 3 &&
    plen == 2
  ) {
    if (
      p[6] == CMD_SAFE_SHUTDOWN &&
      p[7] == 1 &&
      shutdownLatched
    ) {
      Serial.println(
        "[SAFETY] ACK received from Node C"
      );

      // Wait for telemetry to confirm outputs OFF.
    }
  }

  // Forward validated packet to backend.
  bufPush(p, (uint8_t)len);
}

// ---------- Forward buffered packets ----------
void flushBuffer() {
  int sent = 0;

  while (
    bufCount > 0 &&
    linkUp() &&
    sent < 10
  ) {
    if (!mqtt.publish(
      TOPIC_FORWARD,
      buf[bufTail].data,
      buf[bufTail].len
    )) {
      break;
    }

    bufTail = (bufTail + 1) % BUF_SIZE;
    bufCount--;
    sent++;
  }
}

// ---------- Offline detection ----------
void checkOffline() {
  unsigned long now = millis();

  for (int id = 1; id <= 3; id++) {
    NodeInfo& n = nodes[id];

    if (
      n.status == ONLINE &&
      now - n.lastHb > OFFLINE_AFTER_MS
    ) {
      n.status = OFFLINE;
      n.haveSeq = false;

      Serial.printf(
        "*** Node %c OFFLINE\n",
        nodeLabel[id]
      );
    }
  }
}

// ---------- Send node status ----------
void sendStatus() {
  if (!linkUp()) return;

  for (int id = 1; id <= 3; id++) {
    NodeInfo& n = nodes[id];

    if (n.status == UNKNOWN_NODE) continue;

    uint8_t payload[10];
    uint8_t frame[24];

    payload[0] = id;
    payload[1] = n.status == ONLINE ? 1 : 0;

    memcpy(payload + 2, &n.rx, 2);
    memcpy(payload + 4, &n.lost, 2);
    memcpy(payload + 6, &n.dup, 2);
    memcpy(payload + 8, &crcErrors, 2);

    size_t len = buildFrame(
      frame,
      GW_NODE_ID,
      MSG_NODE_STATUS,
      payload,
      10
    );

    mqtt.publish(TOPIC_FORWARD, frame, len);
  }
}

// ---------- OLED and LEDs ----------
void updateDisplayAndLeds() {
  bool anyOffline = false;
  bool allOnline = true;

  for (int id = 1; id <= 3; id++) {
    if (nodes[id].status == OFFLINE) {
      anyOffline = true;
    }

    if (nodes[id].status != ONLINE) {
      allOnline = false;
    }
  }

  digitalWrite(
    LED_RED,
    anyOffline || shutdownLatched
  );

  digitalWrite(
    LED_YELLOW,
    !linkUp() || bufCount > 0
  );

  digitalWrite(
    LED_GREEN,
    allOnline &&
    linkUp() &&
    !shutdownLatched
  );

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);

  display.printf(
    "GATEWAY %s\n",
    linkUp() ? "UPLINK OK" : "UPLINK DOWN"
  );

  display.printf(
    "Buf:%d Drop:%lu\n",
    bufCount,
    (unsigned long)dropped
  );

  for (int id = 1; id <= 3; id++) {
    NodeInfo& n = nodes[id];

    display.printf(
      "%c %s ST:%u\n",
      nodeLabel[id],
      statusText[n.status],
      n.machineState
    );
  }

  display.printf(
    "CRC:%u Bad:%u\n",
    crcErrors,
    badFrames
  );

  if (shutdownConfirmed) {
    display.println("SAFETY: MOTOR OFF");
  } else if (shutdownFailed) {
    display.println("SAFETY: ACK FAILED");
  } else if (shutdownLatched) {
    display.println("SAFETY: STOPPING");
  } else {
    display.println("SAFETY: NORMAL");
  }

  display.display();
}

// ---------- Operator reset ----------
void operatorReset() {
  if (!shutdownLatched) {
    Serial.println("[RESET] No shutdown latched");
    return;
  }

  if (
    nodes[1].status != ONLINE ||
    nodes[2].status != ONLINE ||
    nodes[3].status != ONLINE ||
    nodes[1].machineState != ST_NORMAL ||
    nodes[2].machineState != ST_NORMAL
  ) {
    Serial.println(
      "[RESET] Denied: Nodes not online and normal"
    );

    return;
  }

  if (!mqtt.connected()) {
    Serial.println("[RESET] MQTT disconnected");
    return;
  }

  uint8_t frame[16];
  uint8_t payload[1] = {CMD_OPERATOR_RESET};

  size_t len = buildFrame(
    frame,
    3,
    MSG_COMMAND,
    payload,
    1
  );

  if (mqtt.publish(
    TOPIC_NODEC_DOWN,
    frame,
    len
  )) {
    shutdownLatched = false;
    shutdownConfirmed = false;
    shutdownPending = false;
    shutdownFailed = false;
    shutdownRetries = 0;

    Serial.println(
      "[RESET] Operator reset command sent to Node C"
    );
  }
}

// ---------- Serial controls ----------
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == 'O' || c == 'o') {
      simUplinkOffline = !simUplinkOffline;

      Serial.printf(
        "[TEST] Simulated uplink %s\n",
        simUplinkOffline
          ? "OFFLINE (buffering)"
          : "RESTORED (syncing)"
      );
    }

    else if (c == 'R' || c == 'r') {
      operatorReset();
    }

    else if (c == 'S' || c == 's') {
      triggerShutdown(0, ST_SAFE_SHUTDOWN);
    }
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);

  randomSeed(esp_random());

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  Wire.begin(21, 22);

  display.begin(
    SSD1306_SWITCHCAPVCC,
    0x3C
  );

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Gateway starting...");
  display.display();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(2);
  mqtt.setCallback(onMessage);

  Serial.println("Gateway started");
  Serial.println("O = Simulate uplink outage");
  Serial.println("S = Manual shutdown test");
  Serial.println("R = Operator reset");
}

unsigned long lastMqttTry = 0;
unsigned long lastStatus = 0;
unsigned long lastDisplay = 0;

// ---------- Main loop ----------
void loop() {
  if (WiFi.status() == WL_CONNECTED) {

    if (
      !mqtt.connected() &&
      millis() - lastMqttTry > 5000
    ) {
      lastMqttTry = millis();

      String id =
        "Gateway_" +
        String(random(0xffff), HEX);

      if (mqtt.connect(id.c_str())) {
        mqtt.subscribe(TOPIC_NODES_IN);

        Serial.println(
          "[MQTT] Gateway connected to broker"
        );

        if (shutdownLatched) {
          shutdownConfirmed = false;
          shutdownPending = true;
          shutdownRetries = 0;
          sendShutdownCommand();
        }
      }
    }

    if (mqtt.connected()) {
      mqtt.loop();
    }
  }

  handleSerial();
  checkOffline();
  monitorShutdown();
  flushBuffer();

  unsigned long now = millis();

  if (now - lastStatus >= 1000) {
    lastStatus = now;
    sendStatus();
  }

  if (now - lastDisplay >= 500) {
    lastDisplay = now;
    updateDisplayAndLeds();
  }
}
