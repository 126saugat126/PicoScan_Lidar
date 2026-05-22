import argparse
import csv
import math
from datetime import datetime, timezone
from pathlib import Path

import scansegmentapi.compact as CompactApi
from scansegmentapi.udp_handler import UDPHandler


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
RAD_TO_DEG = 180.0 / math.pi

# From spec Section 5.3.2 — azimuth angle conversion for Compact format
# a_rad = (a_uint16 - 16384) / 5215
_THETA_OFFSET = 16384
_THETA_SCALE  = 5215.0

# Reflector flag is bit 0 of the Properties byte (spec Section 8.5)
_REFLECTOR_BIT = 0x01


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _us_to_iso(timestamp_us: int | None) -> str | None:
    """Convert a microsecond UTC timestamp to an ISO-8601 string."""
    if timestamp_us is None:
        return None
    return datetime.fromtimestamp(timestamp_us / 1_000_000, tz=timezone.utc).isoformat(
        timespec="microseconds"
    )


def _safe(value, default=None):
    """Return value if it is not None, otherwise default."""
    return value if value is not None else default


def _layer_value(value, layer_idx: int, default=None):
    """Return a per-layer scalar from arrays/lists emitted by the Compact parser."""
    if value is None:
        return default

    if hasattr(value, "__len__") and not isinstance(value, (str, bytes)):
        try:
            return value[layer_idx]
        except Exception:
            try:
                return value.item()
            except Exception:
                return default

    return value


def _as_int_scalar(value, default: int = 0) -> int:
    """Convert numpy/python scalar values to a plain int for bitwise ops."""
    if value is None:
        return default
    if hasattr(value, "item"):
        try:
            return int(value.item())
        except (ValueError, TypeError):
            pass
    return int(value)


def _decode_theta_uint(raw_uint: int) -> float:
    """
    Convert a raw uint16 theta value from the Compact beam tuple to radians.
    Spec Section 5.3.2:  a_rad = (a_uint - 16384) / 5215
    """
    return (raw_uint - _THETA_OFFSET) / _THETA_SCALE


def _reflector_detected(properties_byte: int | None) -> bool:
    """Bit 0 of the Properties byte = reflector detected (spec Section 8.5)."""
    if properties_byte is None:
        return False
    return bool(_as_int_scalar(properties_byte) & _REFLECTOR_BIT)


# ---------------------------------------------------------------------------
# Core measurement iterator
# ---------------------------------------------------------------------------

def iter_measurements(segments: list, segment_index_offset: int = 0):
    """
    Yield one dict per valid beam across all segments and modules.

    Field descriptions
    ------------------
    segment_index       : running counter across all received segments
    received_at         : wall-clock ISO timestamp at receive time (millisecond precision)
    timestamp_transmit  : sensor UTC transmit time as ISO string (microsecond precision)
    frame_number        : full-revolution counter since power-on
    segment_counter     : index of this segment within its frame (resets each revolution)
    sender_id           : sensor serial number (useful when multiple sensors share a port)
    module_index        : module index within the segment (picoScan always 0)
    layer_index         : layer within the module (picoScan always 0 — it is a 2D sensor)
    beam_index          : index of the beam within the scan
    num_beams           : total beams in this scan (so you know the scan density)
    num_echoes          : how many echoes were configured on the sensor
    echo_index          : which echo this distance/RSSI reading belongs to
    phi_deg             : elevation angle in degrees (always 0.0 for picoScan)
    theta_start_deg     : azimuth of first beam in this scan (degrees)
    theta_stop_deg      : azimuth of last beam in this scan (degrees)
    angle_deg           : per-beam azimuth angle in degrees
    distance_m          : distance in metres (already scaled; 0.0 means no return)
    distance_raw_mm     : distance in mm before conversion (useful for debugging)
    rssi                : received signal strength (uint16, higher = stronger)
    reflector           : True if reflector detected on this beam
    timestamp_start_us  : acquisition time of first beam in this scan (µs UTC)
    timestamp_stop_us   : acquisition time of last beam in this scan (µs UTC)
    distance_scaling_factor : the DistanceScalingFactor applied (for auditing)
    """

    received_at = datetime.now().isoformat(timespec="milliseconds")

    for seg_idx, segment in enumerate(segments, start=segment_index_offset):

        # TimestampTransmit — sensor UTC send time
        ts_transmit_us = segment.get("TimestampTransmit")
        ts_transmit_iso = _us_to_iso(ts_transmit_us)

        for mod_idx, module in enumerate(segment.get("Modules", [])):

            # ── Metadata from the module ──────────────────────────────────
            frame_number    = _safe(module.get("FrameNumber"),    -1)
            seg_counter     = _safe(module.get("SegmentCounter"), -1)
            sender_id       = _safe(module.get("SenderId"),        0)
            num_beams       = _safe(module.get("NumberOfBeamsPerScan"), 0)
            num_echoes      = _safe(module.get("NumberOfEchosPerBeam"), 1)
            dist_scale      = _safe(module.get("DistanceScalingFactor"), 1.0)

            # DataContentEchos bitmask (bit 0 = distance, bit 1 = RSSI)
            content_echos   = _as_int_scalar(_safe(module.get("DataContentEchos"),  0b00000001))
            has_distance    = bool(content_echos & 0x01)
            has_rssi        = bool(content_echos & 0x02)

            # DataContentBeams bitmask (bit 0 = properties, bit 1 = per-beam theta)
            content_beams   = _as_int_scalar(_safe(module.get("DataContentBeams"), 0b00000000))
            has_properties  = bool(content_beams & 0x01)
            has_beam_theta  = bool(content_beams & 0x02)

            segment_data = module.get("SegmentData", [])

            for layer_idx, layer in enumerate(segment_data):

                # ── Per-layer metadata ────────────────────────────────────
                phi_rad       = _safe(layer.get("Phi"), 0.0)
                theta_start   = _safe(_layer_value(module.get("ThetaStart"), layer_idx, 0.0), 0.0)   # radians
                theta_stop    = _safe(_layer_value(module.get("ThetaStop"),  layer_idx, 0.0), 0.0)   # radians
                ts_start_us   = _layer_value(module.get("TimestampStart"), layer_idx, None)
                ts_stop_us    = _layer_value(module.get("TimestampStop"),  layer_idx, None)

                phi_deg         = phi_rad   * RAD_TO_DEG
                theta_start_deg = theta_start * RAD_TO_DEG
                theta_stop_deg  = theta_stop  * RAD_TO_DEG

                # ── Per-beam data arrays ──────────────────────────────────
                # Distance:   list of echoes, each echo is a list of beams
                #             distances[echo_idx][beam_idx] → float (metres) or None
                # RSSI:       same shape as Distance but uint16
                # Properties: list of beams → uint8 (bit 0 = reflector)
                # ChannelTheta: per-beam azimuth angles (radians), length = num_beams
                #               Only present if DataContentBeams bit 1 is set.

                distances  = layer.get("Distance",     [])   # [[echo0_b0, ...], [echo1_b0,...]]
                rssi_data  = layer.get("Rssi",         [])   # same shape
                properties = layer.get("Properties",   [])   # [beam0_props, ...]
                angles     = layer.get("ChannelTheta", [])   # [beam0_theta_rad, ...]

                # Guard: must have distance data to do anything useful
                if not has_distance or not distances:
                    continue

                # Number of beams from the actual data (ground truth over metadata)
                actual_num_beams = len(distances[0]) if distances else 0
                if actual_num_beams == 0:
                    continue

                # If per-beam angles weren't transmitted, interpolate linearly
                # between ThetaStart and ThetaStop (spec Section 5.3.1 explains
                # that ThetaStart/ThetaStop are the first/last beam azimuths)
                if has_beam_theta and len(angles) == actual_num_beams:
                    beam_angles_rad = angles
                else:
                    if actual_num_beams > 1:
                        step = (theta_stop - theta_start) / (actual_num_beams - 1)
                        beam_angles_rad = [
                            theta_start + i * step for i in range(actual_num_beams)
                        ]
                    else:
                        beam_angles_rad = [theta_start]

                for beam_idx in range(actual_num_beams):
                    angle_rad = beam_angles_rad[beam_idx]
                    angle_deg = angle_rad * RAD_TO_DEG

                    # Properties byte for this beam
                    prop_byte  = properties[beam_idx] if has_properties and beam_idx < len(properties) else None
                    reflector  = _reflector_detected(prop_byte)

                    for echo_idx, echo_distances in enumerate(distances):
                        if beam_idx >= len(echo_distances):
                            continue

                        raw_dist = echo_distances[beam_idx]

                        # 0 or None → no valid return for this echo
                        if raw_dist is None or raw_dist == 0:
                            distance_m      = 0.0
                            distance_raw_mm = 0
                        else:
                            # The ScanSegmentAPI compact parser applies DistanceScalingFactor
                            # and returns the value in MILLIMETRES
                            distance_raw_mm = round(raw_dist)
                            distance_m      = raw_dist / 1000.0

                        # RSSI for this echo
                        rssi = None
                        if has_rssi and echo_idx < len(rssi_data):
                            echo_rssi = rssi_data[echo_idx]
                            if beam_idx < len(echo_rssi):
                                rssi = echo_rssi[beam_idx]

                        yield {
                            "segment_index":          seg_idx,
                            "received_at":            received_at,
                            "timestamp_transmit":     ts_transmit_iso,
                            "frame_number":           frame_number,
                            "segment_counter":        seg_counter,
                            "sender_id":              sender_id,
                            "module_index":           mod_idx,
                            "layer_index":            layer_idx,
                            "beam_index":             beam_idx,
                            "num_beams":              actual_num_beams,
                            "num_echoes":             num_echoes,
                            "echo_index":             echo_idx,
                            "phi_deg":                round(phi_deg, 6),
                            "theta_start_deg":        round(theta_start_deg, 4),
                            "theta_stop_deg":         round(theta_stop_deg, 4),
                            "angle_deg":              round(angle_deg, 4),
                            "distance_m":             round(distance_m, 4),
                            "distance_raw_mm":        distance_raw_mm,
                            "rssi":                   rssi,
                            "reflector":              reflector,
                            "timestamp_start_us":     ts_start_us,
                            "timestamp_stop_us":      ts_stop_us,
                            "distance_scaling_factor": dist_scale,
                        }


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

FIELDNAMES = [
    "segment_index",
    "received_at",
    "timestamp_transmit",
    "frame_number",
    "segment_counter",
    "sender_id",
    "module_index",
    "layer_index",
    "beam_index",
    "num_beams",
    "num_echoes",
    "echo_index",
    "phi_deg",
    "theta_start_deg",
    "theta_stop_deg",
    "angle_deg",
    "distance_m",
    "distance_raw_mm",
    "rssi",
    "reflector",
    "timestamp_start_us",
    "timestamp_stop_us",
    "distance_scaling_factor",
]


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Receive Compact LiDAR segments from a SICK picoScan100, "
            "parse them fully according to the Compact format spec, "
            "and store all beam data in CSV."
        )
    )
    parser.add_argument("--ip",       default="192.168.0.126", help="Receiver IP address.")
    parser.add_argument("--port",     type=int, default=2115,  help="UDP port to listen on.")
    parser.add_argument(
        "--segments", type=int, default=200,
        help="Segments to receive per batch before flushing.",
    )
    parser.add_argument(
        "--max-segments", type=int, default=None,
        help="Stop after this many total segments (omit to run until Ctrl+C).",
    )
    parser.add_argument(
        "--echo", type=int, default=None,
        help=(
            "If set, only write this echo index (0 = first/closest, "
            "-1 = last). Omit to write all echoes."
        ),
    )
    parser.add_argument(
        "--skip-zero-distance", action="store_true",
        help="Do not write rows where distance_m == 0 (no return).",
    )
    parser.add_argument("--output", default="lidar_data.csv", help="Output CSV file path.")
    args = parser.parse_args()

    output_path = Path(args.output)
    write_header = not output_path.exists() or output_path.stat().st_size == 0

    transport_layer = UDPHandler(args.ip, args.port, 65535)
    receiver = CompactApi.Receiver(transport_layer)

    segment_index_offset = 0
    total_rows            = 0
    total_segments        = 0

    print(f"Listening on {args.ip}:{args.port}  →  {output_path}")
    print(f"Batch size: {args.segments} segments | "
          f"Echo filter: {'all' if args.echo is None else args.echo} | "
          f"Skip zero distance: {args.skip_zero_distance}")
    print("Press Ctrl+C to stop.\n")

    try:
        with output_path.open("a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=FIELDNAMES, extrasaction="ignore")
            if write_header:
                writer.writeheader()

            while True:
                if args.max_segments is not None and total_segments >= args.max_segments:
                    print(f"Reached --max-segments limit ({args.max_segments}), stopping.")
                    break

                segments, _, _ = receiver.receive_segments(args.segments)
                batch_rows = 0

                for row in iter_measurements(segments, segment_index_offset):

                    # Optional echo filter
                    if args.echo is not None:
                        num_echoes = row["num_echoes"]
                        wanted = args.echo % num_echoes  # handles -1 → last echo
                        if row["echo_index"] != wanted:
                            continue

                    # Optional zero-distance filter
                    if args.skip_zero_distance and row["distance_m"] == 0.0:
                        continue

                    writer.writerow(row)
                    batch_rows += 1

                total_rows     += batch_rows
                total_segments += len(segments)
                segment_index_offset += len(segments)
                csv_file.flush()

                print(
                    f"Segments: {total_segments:6d} | "
                    f"Batch rows: {batch_rows:6d} | "
                    f"Total rows: {total_rows:8d}  →  {output_path}"
                )

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        receiver.close_connection()
        print(f"\nDone. {total_rows} rows across {total_segments} segments written to {output_path}")


if __name__ == "__main__":
    main()