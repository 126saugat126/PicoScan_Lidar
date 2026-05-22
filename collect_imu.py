import argparse
import csv
import socket
import struct
from datetime import datetime
from pathlib import Path

# IMU packet constants (from SICK data format description)
STX = b'\x02\x02\x02\x02'
COMMAND_ID_IMU = 2
IMU_TELEGRAM_VERSION = 1

# IMU packet layout (all little-endian, word size = 32 bits)
# startOfFrame:        4 bytes  uint32
# commandId:           4 bytes  uint32
# telegramVersion:     4 bytes  uint32
# accelerationX:       4 bytes  float32  (m/s², includes gravity)
# accelerationY:       4 bytes  float32
# accelerationZ:       4 bytes  float32
# angularVelocityX:    4 bytes  float32  (rad/s)
# angularVelocityY:    4 bytes  float32
# angularVelocityZ:    4 bytes  float32
# quaternionW:         4 bytes  float32
# quaternionX:         4 bytes  float32
# quaternionY:         4 bytes  float32
# quaternionZ:         4 bytes  float32
# imuTimestamp:        8 bytes  uint64   (µs UTC)
# checksum:            4 bytes  uint32   CRC32 of all words except checksum
#
# Total: 13 × 4 + 8 + 4 = 64 bytes

IMU_STRUCT_FORMAT = "<III10fQI"  # 3×uint32, 10×float32, 1×uint64, 1×uint32 = 64 bytes
IMU_PACKET_SIZE = struct.calcsize(IMU_STRUCT_FORMAT)  # should be 64 bytes

IMU_FIELDS = [
    "start_of_frame",
    "command_id",
    "telegram_version",
    "accel_x",
    "accel_y",
    "accel_z",
    "angular_vel_x",
    "angular_vel_y",
    "angular_vel_z",
    "quat_w",
    "quat_x",
    "quat_y",
    "quat_z",
    "imu_timestamp_us",
    "checksum",
]


def compute_crc32(data: bytes) -> int:
    """CRC32 over all words except the last 4 bytes (checksum field)."""
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF


def parse_imu_packet(raw: bytes) -> dict | None:
    """
    Parse a raw IMU UDP packet.
    Returns a dict of fields, or None if the packet is invalid.
    """
    if len(raw) < IMU_PACKET_SIZE:
        print(f"[WARN] Packet too short: {len(raw)} bytes (expected {IMU_PACKET_SIZE})")
        return None

    values = struct.unpack_from(IMU_STRUCT_FORMAT, raw, 0)
    parsed = dict(zip(IMU_FIELDS, values))

    # Validate start of frame
    if parsed["start_of_frame"] != 0x02020202:
        print(f"[WARN] Invalid start of frame: {parsed['start_of_frame']:#010x}")
        return None

    # Validate command ID
    if parsed["command_id"] != COMMAND_ID_IMU: 
        return None

    # Validate telegram version
    if parsed["telegram_version"] != IMU_TELEGRAM_VERSION:
        print(f"[WARN] Unexpected telegram version: {parsed['telegram_version']}")
        return None

    # Validate CRC32 (covers everything except the final 4-byte checksum)
    payload_for_crc = raw[: IMU_PACKET_SIZE - 4]
    computed = compute_crc32(payload_for_crc)
    if computed != parsed["checksum"]:
        print(f"[WARN] CRC mismatch: computed {computed:#010x}, got {parsed['checksum']:#010x}")
        return None

    return parsed


def iter_imu_packets(sock: socket.socket, count: int):
    """
    Receive up to `count` valid IMU packets from the socket.
    Skips non-IMU packets (e.g. scan data) silently.
    Yields enriched dicts ready for CSV output.
    """
    received = 0
    while received < count:
        try:
            raw, addr = sock.recvfrom(65535)
        except socket.timeout:
            print("[WARN] Socket timeout, no data received.")
            continue

        parsed = parse_imu_packet(raw)
        if parsed is None:
            continue  # not a valid IMU packet, skip

        received_at = datetime.now().isoformat(timespec="milliseconds")

        yield {
            "received_at": received_at,
            "imu_timestamp_us": parsed["imu_timestamp_us"],
            "imu_timestamp_s": parsed["imu_timestamp_us"] / 1_000_000,
            "accel_x_ms2": parsed["accel_x"],
            "accel_y_ms2": parsed["accel_y"],
            "accel_z_ms2": parsed["accel_z"],
            "angular_vel_x_rads": parsed["angular_vel_x"],
            "angular_vel_y_rads": parsed["angular_vel_y"],
            "angular_vel_z_rads": parsed["angular_vel_z"],
            "quat_w": parsed["quat_w"],
            "quat_x": parsed["quat_x"],
            "quat_y": parsed["quat_y"],
            "quat_z": parsed["quat_z"],
            "crc_ok": True,
        }
        received += 1


def main():
    parser = argparse.ArgumentParser(
        description="Receive IMU data from a SICK picoScan100 and store it in CSV."
    )
    parser.add_argument(
        "--ip",
        default="0.0.0.0",
        help="Local IP to bind to. Use 0.0.0.0 to listen on all interfaces.",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=7503,
        help=(
            "UDP port to listen on. "
            "The IMU data is typically sent on a separate port from scan data. "
            "Check SOPASair to confirm the configured IMU output port."
        ),
    )
    parser.add_argument(
        "--packets",
        type=int,
        default=1000,
        help="Number of valid IMU packets to collect before stopping (Ctrl+C also works).",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="Socket receive timeout in seconds.",
    )
    parser.add_argument(
        "--output",
        default="imu_data.csv",
        help="Output CSV file path.",
    )
    args = parser.parse_args()

    output_path = Path(args.output)

    fieldnames = [
        "received_at",
        "imu_timestamp_us",
        "imu_timestamp_s",
        "accel_x_ms2",
        "accel_y_ms2",
        "accel_z_ms2",
        "angular_vel_x_rads",
        "angular_vel_y_rads",
        "angular_vel_z_rads",
        "quat_w",
        "quat_x",
        "quat_y",
        "quat_z",
        "crc_ok",
    ]

    write_header = not output_path.exists() or output_path.stat().st_size == 0
    total_count = 0

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.ip, args.port))
    sock.settimeout(args.timeout)
    print(f"Listening for IMU packets on {args.ip}:{args.port} ...")
    print(f"Collecting {args.packets} packets → {output_path}")
    print("Press Ctrl+C to stop early.\n")

    try:
        with output_path.open("a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            if write_header:
                writer.writeheader()

            for row in iter_imu_packets(sock, args.packets):
                writer.writerow(row)
                total_count += 1

                # Print a live summary every 100 packets
                if total_count % 100 == 0:
                    print(
                        f"[{row['received_at']}] "
                        f"Packets: {total_count} | "
                        f"Accel (m/s²): x={row['accel_x_ms2']:.3f} "
                        f"y={row['accel_y_ms2']:.3f} "
                        f"z={row['accel_z_ms2']:.3f} | "
                        f"Gyro (rad/s): x={row['angular_vel_x_rads']:.4f} "
                        f"y={row['angular_vel_y_rads']:.4f} "
                        f"z={row['angular_vel_z_rads']:.4f}"
                    )

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        sock.close()
        print(f"\nDone. {total_count} IMU packets written to {output_path}")


if __name__ == "__main__":
    main()