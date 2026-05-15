import socket
import struct
import csv
import time
from datetime import datetime

# --- CONFIGURATION ---
UDP_IP = "0.0.0.0"      # Listen on all interfaces
UDP_PORT = 2115         # Must match 'Port' in your SOPAS/Web UI
CSV_FILENAME = "lidar_data_log.csv"

# SICK Compact constant: Distance is usually at a specific offset
# For picoScan, the payload starts after the 8-byte header (STX + Length)
HEADER_SIZE = 8 
DISTANCE_OFFSET = 120
DISTANCE_STRIDE = 12
# Sensor parameters (provided)
SCAN_FREQUENCY_HZ = 25.0
ANGULAR_RESOLUTION_DEG = 0.25

def parse_compact_packet(data):
    """
    Parses SICK Compact binary format.
    Note: Precise offsets can shift based on SOPAS 'Data Content' settings.
    This logic assumes standard distance + intensity blocks.
    """
    # 1. Verify STX (Start of Text)
    if data[:4] != b'\x02\x02\x02\x02':
        return None

    # 2. Extract distances
    # In your hex dump, measurements appear to start around byte 120.
    # Each beam block in your data looks to be 12 bytes long.
    distances = []
    
    # We start searching for distance data blocks
    # Format '<H' is Little-Endian Unsigned Short (2 bytes)
    try:
        if len(data) < DISTANCE_OFFSET + 2:
            return None

        for offset in range(DISTANCE_OFFSET, len(data) - 1, DISTANCE_STRIDE):
            raw_dist = struct.unpack('<H', data[offset:offset + 2])[0]

            # Skip invalid readings and convert mm to meters.
            if raw_dist == 0x0000 or raw_dist == 0xFFFF:
                continue

            dist_m = raw_dist / 1000.0
            distances.append(round(dist_m, 3))
    except struct.error:
        pass

    return distances

def main():
    # Setup Socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    
    print(f"Listening on {UDP_IP}:{UDP_PORT}...")
    print(f"Logging data to {CSV_FILENAME}. Press Ctrl+C to stop.")

    # Initialize CSV file
    with open(CSV_FILENAME, mode='w', newline='') as file:
        writer = csv.writer(file)
        # Header: include scan metadata and beam angle for easy analysis.
        writer.writerow(["Scan_ID", "Timestamp", "Source_IP", "Beam_Index", "Angle_Deg", "Distance_Meters"])

        try:
            while True:
                data, addr = sock.recvfrom(65535)
                
                # Parse the binary packet
                scan_points = parse_compact_packet(data)
                
                if scan_points:
                    timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

                    # Assign a monotonically increasing scan identifier per UDP packet.
                    try:
                        scan_id
                    except NameError:
                        scan_id = 0

                    # Log one beam per row including computed beam angle (relative).
                    for beam_index, distance_m in enumerate(scan_points):
                        angle_deg = round(beam_index * ANGULAR_RESOLUTION_DEG, 3)
                        writer.writerow([scan_id, timestamp, addr[0], beam_index, angle_deg, distance_m])

                    # Optional: Print status to console
                    print(f"[Scan {scan_id}] [{timestamp}] Saved {len(scan_points)} points from {addr[0]}")

                    scan_id += 1

        except KeyboardInterrupt:
            print("\nRecording stopped by user.")
        finally:
            sock.close()

if __name__ == "__main__":
    main()