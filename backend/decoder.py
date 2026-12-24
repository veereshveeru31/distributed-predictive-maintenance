import struct
from datetime import datetime
import paho.mqtt.client as mqtt

BROKER_HOST = "localhost"
BROKER_PORT = 1883
TOPIC = "factory/line1/nodeA/up"

FRAME_START = 0xA5
HEADER_FORMAT = "<BBBHB"  # start (B), node_id (B), msg_type (B), seq (H), payload_len (B)
HEADER_SIZE = struct.calcsize(HEADER_FORMAT)
CRC_FORMAT = "<H"
CRC_SIZE = struct.calcsize(CRC_FORMAT)

TELEMETRY_FORMAT = "<HHHHBB"  # rms*100, peakFreq*10, kurtosis*100, load, state, flags
TELEMETRY_SIZE = struct.calcsize(TELEMETRY_FORMAT)

HEARTBEAT_FORMAT = "<BBI"  # state, fw_version, uptime_seconds
HEARTBEAT_SIZE = struct.calcsize(HEARTBEAT_FORMAT)

STATE_NAMES = {
    0: "BOOT",
    1: "NORMAL",
    2: "WARNING",
    3: "CRITICAL",
    4: "SAFE_SHUTDOWN",
}

last_seq_by_node: dict[int, int] = {}


def crc16_modbus(data: bytes) -> int:
    """Compute CRC-16 (poly 0xA001, init 0xFFFF) over the given bytes."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def state_name(state: int) -> str:
    """Return human-readable state name."""
    return STATE_NAMES.get(state, f"UNKNOWN({state})")


def check_sequence(node_id: int, seq: int) -> str | None:
    """Check for duplicate or gap sequence numbers for a node."""
    prev = last_seq_by_node.get(node_id)
    if prev is None:
        last_seq_by_node[node_id] = seq
        return None

    if seq == prev:
        return f"[DUP seq={seq}]"

    expected = (prev + 1) & 0xFFFF
    last_seq_by_node[node_id] = seq
    if seq != expected:
        missed = (seq - expected) & 0xFFFF
        return f"[GAP expected={expected} got={seq} missed={missed}]"

    return None


def decode_frame(raw: bytes) -> None:
    """Validate and decode a single binary frame."""
    if len(raw) < HEADER_SIZE + CRC_SIZE:
        print(f"DROP: frame too short ({len(raw)} bytes)")
        return

    start, node_id, msg_type, seq, payload_len = struct.unpack_from(HEADER_FORMAT, raw, 0)
    if start != FRAME_START:
        print(f"DROP: invalid start byte 0x{start:02X}")
        return

    expected_len = HEADER_SIZE + payload_len + CRC_SIZE
    if len(raw) != expected_len:
        print(f"DROP: length mismatch (got {len(raw)}, expected {expected_len})")
        return

    body_end = HEADER_SIZE + payload_len
    (rx_crc,) = struct.unpack_from(CRC_FORMAT, raw, body_end)
    calc_crc = crc16_modbus(raw[:body_end])
    if rx_crc != calc_crc:
        print(f"DROP: bad CRC (rx=0x{rx_crc:04X}, calc=0x{calc_crc:04X}, node={node_id}, seq={seq})")
        return

    payload = raw[HEADER_SIZE:body_end]
    seq_note = check_sequence(node_id, seq)
    seq_prefix = f"{seq_note} " if seq_note else ""
    ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]

    if msg_type == 1:
        if len(payload) != TELEMETRY_SIZE:
            print(f"{ts} node={node_id} seq={seq} {seq_prefix}DROP: invalid telemetry payload len={len(payload)}")
            return
        rms_raw, peak_raw, kurt_raw, load, state, flags = struct.unpack(TELEMETRY_FORMAT, payload)
        rms = rms_raw / 100.0
        peak_freq = peak_raw / 10.0
        kurtosis = kurt_raw / 100.0
        print(
            f"{ts} [TELEMETRY] node={node_id} seq={seq} {seq_prefix}"
            f"state={state_name(state)} rms={rms:.2f} peakFreq={peak_freq:.1f}Hz "
            f"kurtosis={kurtosis:.2f} load={load} flags=0x{flags:02X}"
        )
    elif msg_type == 2:
        if len(payload) != HEARTBEAT_SIZE:
            print(f"{ts} node={node_id} seq={seq} {seq_prefix}DROP: invalid heartbeat payload len={len(payload)}")
            return
        state, fw_version, uptime_s = struct.unpack(HEARTBEAT_FORMAT, payload)
        print(
            f"{ts} [HEARTBEAT] node={node_id} seq={seq} {seq_prefix}"
            f"state={state_name(state)} fw={fw_version} uptime={uptime_s}s"
        )
    else:
        print(
            f"{ts} [UNKNOWN type={msg_type}] node={node_id} seq={seq} {seq_prefix}"
            f"payload={payload.hex()}"
        )


def on_connect(client, userdata, flags, reason_code, properties=None):
    if reason_code == 0:
        print(f"Connected to {BROKER_HOST}:{BROKER_PORT}, subscribing to {TOPIC}")
        client.subscribe(TOPIC, qos=1)
    else:
        print(f"Connection failed with code: {reason_code}")


def on_message(client, userdata, msg):
    decode_frame(msg.payload)


def main() -> None:
    if hasattr(mqtt, "CallbackAPIVersion"):
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    else:
        client = mqtt.Client()

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(BROKER_HOST, BROKER_PORT, keepalive=60)

    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print("\nStopping decoder...")
        client.disconnect()


if __name__ == "__main__":
    main()
