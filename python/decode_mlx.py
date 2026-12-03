"""Decode a BLE notification: python3 python/decode_mlx.py HEX_BYTES."""
import json
import sys


def decode_notification(payload):
    if len(payload) % 12:
        raise ValueError("Notification length must be a multiple of 12 bytes")
    samples = []
    for offset in range(0, len(payload), 12):
        bits = int.from_bytes(payload[offset:offset + 12], "little")
        samples.append({
            "green": bits & 0x7ffff,
            "red": (bits >> 19) & 0x7ffff,
            "ir": (bits >> 38) & 0x7ffff,
            "object_temperature_raw": (bits >> 57) & 0xfff,
            "ambient_temperature_raw": (bits >> 69) & 0xfff,
            "battery_mv": 3000 + 100 * ((bits >> 81) & 0xf),
            "counter": (bits >> 85) & 0x7ff,
        })
    return samples


if __name__ == "__main__":
    print(json.dumps(decode_notification(bytes.fromhex(" ".join(sys.argv[1:]))), indent=2))
