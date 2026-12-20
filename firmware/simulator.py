import argparse
import math
import random
import time
import requests

WASTE_CLASSES = ("bottle", "wrapper", "foam", "bag", "can", "cup")


def run_simulator(base_url: str, interval_sec: float) -> None:
    print(f"[SIMULATOR] Connecting to {base_url} (Ctrl+C to stop)")
    lat, lon = 12.9716, 77.5946
    heading = 45.0
    voltage = 12.45
    waste_counts = {cls: 0 for cls in WASTE_CLASSES}

    while True:
        try:
            cmd_resp = requests.get(f"{base_url}/api/commands", timeout=3.0)
            cmd_resp.raise_for_status()
            cmd = cmd_resp.json()

            waypoints = cmd.get("waypoints") or []
            active_idx = cmd.get("active_waypoint_index")
            rth_triggered = bool(cmd.get("rth_triggered"))
            home_wp = cmd.get("home_waypoint") or [12.9716, 77.5946]
            target_wp = home_wp if rth_triggered else cmd.get("target_waypoint")

            if target_wp is None and waypoints and not rth_triggered:
                active_idx = 0
                target_wp = waypoints[0]

            next_idx = active_idx
            mission_status = cmd.get("mission_status", "IDLE")

            if target_wp is not None:
                dlat = target_wp[0] - lat
                dlon = target_wp[1] - lon
                dist_m = math.hypot(dlat * 111320.0, dlon * 111320.0 * math.cos(math.radians(lat)))
                if dist_m < 2.0 and not rth_triggered and waypoints and active_idx is not None:
                    if active_idx + 1 < len(waypoints):
                        next_idx = active_idx + 1
                    else:
                        next_idx = len(waypoints)
                        mission_status = "COMPLETED"
                heading = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
                speed = 0.75
            else:
                heading = (heading + random.uniform(-10.0, 10.0)) % 360.0
                speed = 0.55

            step_m = speed * interval_sec
            rad = math.radians(heading)
            lat += (step_m * math.cos(rad)) / 111320.0
            lon += (step_m * math.sin(rad)) / (111320.0 * max(0.2, math.cos(math.radians(lat))))

            voltage = max(10.6, voltage - 0.003)
            current = 1.8 + speed * 2.2 + random.uniform(-0.15, 0.2)

            detections = []
            if random.random() < 0.22:
                cls_name = random.choice(WASTE_CLASSES)
                waste_counts[cls_name] += 1
                detections = [{"class": cls_name, "conf": round(random.uniform(0.78, 0.96), 2)}]

            payload = {
                "source": "simulator",
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "heading_deg": round(heading, 2),
                "speed_mps": round(speed, 2),
                "voltage": round(voltage, 2),
                "current": round(current, 2),
                "dist_left_cm": round(random.uniform(95.0, 220.0), 1),
                "dist_right_cm": round(random.uniform(95.0, 220.0), 1),
                "scoop_status": "SCOOPING" if cmd.get("scoop_trigger") else "IDLE",
                "ai_fps": round(random.uniform(15.0, 22.0), 1),
                "detections": detections,
                "waste_counts": waste_counts,
                "waste_total": sum(waste_counts.values()),
                "active_waypoint_index": next_idx,
                "mission_status": mission_status,
            }

            post_resp = requests.post(f"{base_url}/api/telemetry", json=payload, timeout=3.0)
            post_resp.raise_for_status()
            print(
                f"[SIM] wp={next_idx}/{len(waypoints)} rth={rth_triggered} "
                f"lat={lat:.6f} lon={lon:.6f} waste={sum(waste_counts.values())}"
            )
        except Exception as exc:
            print(f"[SIM] Error: {exc}")

        time.sleep(interval_sec)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ASV Catamaran Simulator")
    parser.add_argument("--url", default="http://127.0.0.1:8000", help="Ground station base URL")
    parser.add_argument("--interval", type=float, default=1.0, help="Update interval in seconds")
    args = parser.parse_args()
    run_simulator(args.url.rstrip("/"), args.interval)
