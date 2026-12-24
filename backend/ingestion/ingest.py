import os
import struct
import time

import paho.mqtt.client as mqtt
import requests
from influxdb_client import InfluxDBClient, Point
from influxdb_client.client.write_api import SYNCHRONOUS

def require_env(name: str) -> str:
    value = os.getenv(name)
    if not value:
        raise RuntimeError(f"Missing required environment variable: {name}")
    return value


MQTT_HOST = os.getenv("MQTT_HOST", "broker.emqx.io")
MQTT_PORT = int(os.getenv("MQTT_PORT", "1883"))
INFLUX_URL = os.getenv("INFLUX_URL", "http://influxdb:8086")
INFLUX_TOKEN = require_env("INFLUX_TOKEN")
INFLUX_ORG = require_env("INFLUX_ORG")
INFLUX_BUCKET = require_env("INFLUX_BUCKET")
ML_API_URL = os.getenv("ML_API_URL", "http://ml-service:8000/predict")

TOPICS = [
    ("veeresh-inunity/factory/line1/+/up", 0),
    ("veeresh-inunity/factory/line1/gateway/fwd", 0),
]
CONTROL_TOPIC = "veeresh-inunity/factory/line1/nodeC/down"
NODEA_CONTROL_TOPIC = "veeresh-inunity/factory/line1/nodeA/down"

NODE_NAMES = {1: "A", 2: "B", 3: "C", 0: "gateway"}
HEALTH_CODE = {"Healthy": 0, "Warning": 1, "Critical": 2}

influx = InfluxDBClient(url=INFLUX_URL, token=INFLUX_TOKEN, org=INFLUX_ORG)
writer = influx.write_api(write_options=SYNCHRONOUS)

def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc

last_seq = {}
stats = {}
crc_errors = 0

latest_readings = {
    "vibration_rms": 0.4,
    "motor_load": 35.0,
    "temperature": 38.0,
}
latest_state = {"A": 0, "B": 0, "C": 0}
last_cmd_sent = None
last_ml_call = 0.0

def node_stats(node):
    return stats.setdefault(node, {"received": 0, "lost": 0, "duplicates": 0})

def write(point):
    try:
        writer.write(bucket=INFLUX_BUCKET, record=point)
    except Exception as e:
        print("Influx write failed:", e)

def run_ml_prediction(client):
    global last_ml_call, last_cmd_sent
    now = time.time()
    if now - last_ml_call < 2.0:
        return
    last_ml_call = now

    try:
        resp = requests.post(ML_API_URL, json=latest_readings, timeout=2.0)
        if resp.status_code == 200:
            res = resp.json()
            health_str = res["machine_health"]
            probs = res["health_probabilities"]
            rul = float(res["remaining_useful_life_hours"])

            write(
                Point("ml_prediction")
                .tag("machine", "line1_motor")
                .field("health_status", health_str)
                .field("health_code", HEALTH_CODE.get(health_str, -1))
                .field("rul_hours", rul)
                .field("prob_healthy", float(probs.get("Healthy", 0.0)))
                .field("prob_warning", float(probs.get("Warning", 0.0)))
                .field("prob_critical", float(probs.get("Critical", 0.0)))
                .field("vibration_rms", float(latest_readings["vibration_rms"]))
                .field("motor_load", float(latest_readings["motor_load"]))
                .field("temperature", float(latest_readings["temperature"]))
            )
            print(f"[ML] health={health_str} RUL={rul:.1f}h probs={probs}")

            # Shut off BOTH Node C and Node A on ML Critical, low RUL, Node A Critical (3), or Node B SAFE_SHUTDOWN (4)
            should_stop = (
                health_str == "Critical"
                or rul < 20.0
                or latest_state["A"] == 3
                or latest_state["B"] == 4
            )
            cmd = "OFF" if should_stop else "ON"

            if cmd != last_cmd_sent:
                client.publish(CONTROL_TOPIC, cmd, qos=1)
                client.publish(NODEA_CONTROL_TOPIC, cmd, qos=1)
                last_cmd_sent = cmd
                print(
                    f"[CONTROL] Published {cmd} -> nodeC/down & nodeA/down "
                    f"(health={health_str}, RUL={rul:.1f}h, A_state={latest_state['A']}, B_state={latest_state['B']})"
                )
        else:
            print(f"[ML] API error {resp.status_code}: {resp.text}")
    except Exception as e:
        print("[ML] Request failed:", e)

def on_message(client, userdata, msg):
    global crc_errors
    d = msg.payload
    if len(d) < 8 or d[0] != 0xA5:
        print("BAD FRAME (start byte or length)")
        return
    if struct.unpack("<H", d[-2:])[0] != crc16(d[:-2]):
        crc_errors += 1
        print(f"CRC FAIL - dropped (total {crc_errors})")
        write(Point("link").tag("node", "all").field("crc_errors", crc_errors))
        return

    _, node, mtype, seq, plen = struct.unpack("<BBBHB", d[:6])
    payload = d[6:6 + plen]
    name = NODE_NAMES.get(node, str(node))
    st = node_stats(node)

    if msg.topic.endswith("/up"):
        prev = last_seq.get(node)
        if prev is not None:
            if seq == prev:
                st["duplicates"] += 1
                return
            expected = (prev + 1) & 0xFFFF
            if seq != expected:
                gap = (seq - expected) & 0xFFFF
                st["lost"] += gap
        last_seq[node] = seq
        st["received"] += 1

    if mtype == 1 and node == 1 and plen == 10:
        rms, pf, kurt, load, state, flags = struct.unpack("<HHHHBB", payload)
        rms_val = rms / 100.0
        load_pct = round((load / 4095.0) * 100.0, 2)  # Map 12-bit ADC (0-4095) -> 0-100%
        latest_readings["vibration_rms"] = rms_val
        latest_readings["motor_load"] = load_pct
        latest_state["A"] = int(state)

        write(Point("telemetry").tag("node", name)
              .field("rms", rms_val)
              .field("peak_freq", pf / 10.0)
              .field("kurtosis", kurt / 100.0)
              .field("load", int(load))
              .field("load_pct", load_pct)
              .field("state", int(state))
              .field("anomaly", int((flags >> 2) & 1)))
        print(f"TELEMETRY node={name} seq={seq} rms={rms_val:.2f} load={load} ({load_pct}%) state={state}")
        run_ml_prediction(client)

    elif mtype == 1 and node == 2 and plen == 8:
        temp, hum, gas, state, flags = struct.unpack("<hHHBB", payload)
        latest_state["B"] = int(state)
        p = (Point("telemetry").tag("node", name)
             .field("gas", int(gas))
             .field("state", int(state))
             .field("flame", int((flags >> 1) & 1))
             .field("estop", int((flags >> 2) & 1)))
        if flags & 1:
            temp_val = max(0.0, temp / 100.0)
            latest_readings["temperature"] = temp_val
            p = p.field("temp", temp_val).field("humidity", hum / 100.0)
        write(p)
        print(f"TELEMETRY node={name} seq={seq} temp={temp/100:.1f} gas={gas} state={state}")
        run_ml_prediction(client)

    elif mtype == 1 and node == 3 and plen == 8:
        setpoint, speed, cmd, state, flags = struct.unpack("<HHHBB", payload)
        latest_state["C"] = int(state)
        write(Point("telemetry").tag("node", name)
              .field("setpoint", int(setpoint))
              .field("speed", int(speed))
              .field("cmd", int(cmd))
              .field("state", int(state))
              .field("relay", int(flags & 1)))
        print(f"TELEMETRY node={name} seq={seq} sp={setpoint} spd={speed} state={state}")

    elif mtype == 2 and plen == 6:
        state, fw, uptime = struct.unpack("<BBI", payload)
        write(Point("heartbeat").tag("node", name)
              .field("state", int(state)).field("fw", int(fw)).field("uptime", int(uptime)))

    elif mtype == 3:
        write(Point("alert").tag("node", name).field("code", int(payload[0]) if plen else 0))
        print(f"ALERT node={name} seq={seq}")

    write(Point("link").tag("node", name)
          .field("received", st["received"]).field("lost", st["lost"])
          .field("duplicates", st["duplicates"]))

def on_connect(client, userdata, flags, reason_code, properties=None):
    if reason_code == 0:
        client.subscribe(TOPICS)
        print(f"Ingestion running on {MQTT_HOST}:{MQTT_PORT}, subscribed to {TOPICS}")
    else:
        print(f"MQTT connect failed with reason code: {reason_code}")

def connect_mqtt():
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    client.on_connect = on_connect
    client.on_message = on_message
    while True:
        try:
            client.connect(MQTT_HOST, MQTT_PORT)
            break
        except Exception as e:
            print("MQTT not ready, retrying:", e)
            time.sleep(3)
    client.loop_forever()

if __name__ == "__main__":
    connect_mqtt()