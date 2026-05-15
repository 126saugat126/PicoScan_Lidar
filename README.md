# LiDAR UDP Parser (SICK picoScan100)

A concise guide for the UDP-based LiDAR parser in this repository.

**Purpose**
- Listen for SICK Compact-format UDP telegrams, parse distance measurements,
- Convert raw distances (mm) to meters, and log per-beam rows to CSV with timestamps and angles.

**Files**
- `read_lidar_data.py`: UDP server that decodes compact telegrams and writes CSV.

Requirements
- Python 3.8+ (uses stdlib modules: `socket`, `struct`, `csv`, `datetime`).

Quick start
1. Open a terminal in the repository root.

```bash
python read_lidar_data.py
```

2. Stop with Ctrl+C. Output CSV (default): `lidar_data_log.csv`.

CSV format
- Columns written by `read_lidar_data.py`:
  - `Scan_ID` : monotonically increasing integer per incoming UDP packet.
  - `Timestamp`: local timestamp (ms precision) when packet was recorded.
  - `Source_IP`: IP address of the UDP sender.
  - `Beam_Index`: zero-based index of the valid decoded beam inside the packet.
  - `Angle_Deg`: computed as `Beam_Index * ANGULAR_RESOLUTION_DEG` (default 0.25°).
  - `Distance_Meters`: distance in meters (raw mm value divided by 1000.0).

Notes on parsing and offsets
- The parser assumes measurements begin at `DISTANCE_OFFSET = 120` bytes into the packet,
  and each measurement block is `DISTANCE_STRIDE = 12` bytes long. These constants live at the top of `read_lidar_data.py` and can be adjusted if your device sends a different layout.
- The code reads a 16-bit little-endian unsigned integer (`<H`) for each distance and converts mm → m by dividing by 1000.0.
- Values `0x0000` and `0xFFFF` are treated as invalid and skipped.

Sensor parameters (defaults in the script)
- `SCAN_FREQUENCY_HZ = 25.0`
- `ANGULAR_RESOLUTION_DEG = 0.25`
- `DISTANCE_OFFSET = 120`
- `DISTANCE_STRIDE = 12`

How `Beam_Index` maps to angle
- `Angle_Deg = Beam_Index * ANGULAR_RESOLUTION_DEG` (currently relative, starting at 0°).
- If you need angles centered around 0° or a specific start angle, modify the angle computation in `read_lidar_data.py` (for example: `angle_deg = (beam_index - N/2) * ANGULAR_RESOLUTION_DEG` where `N` is the expected beams per scan).

Tips and troubleshooting
- If CSV contains fewer beams than expected, verify `DISTANCE_OFFSET` and `DISTANCE_STRIDE` against a raw hex dump of a packet.
- To compute a physical angle mapping you need either: the number of beams per scan, or the sensor's configured start angle.
- For robust operation, consider validating the packet length using the SICK header fields before parsing measurements.

Want improvements?
- Add CLI flags to change output filename, offsets, and angle origin.
- Parse packet header to compute expected number of beams and sanity-check packet length.
- Optionally write one CSV per scan instead of appending rows continuously.

License: Same as repository.
