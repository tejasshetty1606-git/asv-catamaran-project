import argparse
import math
import time
from typing import Any, Dict, Optional

import requests

DEFAULT_SENSORS_URL = "http://10.86.17.187:8080/sensors.json"
DEFAULT_BACKEND_URL = "http://127.0.0.1:5000/api/phone"


def parse_ip_webcam_gps(data: Any) -> Optional[Dict[str, Any]]:
    """Safely extract the latest GPS fix from IP Webcam /sensors.json."""
    if not isinstance(data, dict):
        return None
    gps_block = data.get("gps")
    if not isinstance(gps_block, dict):
        return None
    samples = gps_block.get("data")
    if not isinstance(samples, list) or not samples:
        return None

    latest_entry = samples[-1]
    if not isinstance(latest_entry, (list, tuple)) or len(latest_entry) < 2:
        return None

    values = latest_entry[1]
    if not isinstance(values, (list, tuple)) or len(values) < 2:
        return None

    try:
        lat = float(values[0])
        lon = float(values[1])
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return None

        heading_deg = 0.0
        if len(values) > 4 and values[4] is not None:
            h = float(values[4])
            if math.isfinite(h):
                heading_deg = h

        speed_mps = 0.0
        if len(values) > 5 and values[5] is not None:
            s = float(values[5])
            if math.isfinite(s) and s >= 0.0:
                speed_mps = s
    except (TypeError, ValueError):
        return None

    return {
        "lat": round(lat, 6),
        "lon": round(lon, 6),
        "heading_deg": round(heading_deg % 360.0, 1),
        "speed_mps": round(speed_mps, 2),
        "fsm_state": "STATE 1: WAYPOINT PATROL",
    }


def run_bridge(sensors_url: str, backend_url: str, interval: float) -> None:
    print(f"[GPS BRIDGE] Polling {sensors_url} -> POST {backend_url} every {interval:.1f}s")
    print("[GPS BRIDGE] Press Ctrl+C to stop.")

    session = requests.Session()
    while True:
        loop_start = time.monotonic()
        try:
            resp = session.get(sensors_url, timeout=2.0)
            resp.raise_for_status()
            payload = parse_ip_webcam_gps(resp.json())

            if payload is None:
                print("[GPS BRIDGE] Waiting for valid GPS fix in sensors.json...")
            else:
                post_resp = session.post(backend_url, json=payload, timeout=2.0)
                post_resp.raise_for_status()
                print(
                    f"[GPS BRIDGE] Lat: {payload['lat']:.6f} | Lon: {payload['lon']:.6f} | "
                    f"Hdg: {payload['heading_deg']:.1f}° | Spd: {payload['speed_mps']:.2f} m/s"
                )
        except requests.RequestException as exc:
            print(f"[GPS BRIDGE] Network error: {exc}")
        except ValueError as exc:
            print(f"[GPS BRIDGE] JSON decode error: {exc}")

        elapsed = time.monotonic() - loop_start
        time.sleep(max(0.0, interval - elapsed))


def main() -> None:
    parser = argparse.ArgumentParser(description="IP Webcam GPS Bridge for ASV Backend")
    parser.add_argument("--sensors-url", default=DEFAULT_SENSORS_URL, help="IP Webcam sensors.json URL")
    parser.add_argument("--backend-url", default=DEFAULT_BACKEND_URL, help="Backend /api/phone endpoint")
    parser.add_argument("--interval", type=float, default=1.0, help="Polling interval in seconds")
    args = parser.parse_args()

    try:
        run_bridge(args.sensors_url, args.backend_url, args.interval)
    except KeyboardInterrupt:
        print("\n[GPS BRIDGE] Stopped.")


if __name__ == "__main__":
    main()
