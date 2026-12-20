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
            state_resp = requests.get(f"{base_url}/api/state", timeout=3.0)
            state_resp.raise_for_status()
            state = state_resp.json()

            control_mode = state.get("control_mode", "AUTO")
            manual_cmd = state.get("manual_cmd", "STOP")
            rth_triggered = state.get("rth_triggered", False)
            target_wp = state.get("home") if rth_triggered else state.get("target_waypoint")

            if control_mode == "MANUAL":
                if manual_cmd == "FORWARD":
                    speed = 0.85
                elif manual_cmd == "BACKWARD":
                    speed = 0.45
                    heading = (heading + 180.0) % 360.0
                elif manual_cmd == "LEFT":
                    heading = (heading - 18.0) % 360.0
                    speed = 0.35
                elif manual_cmd == "RIGHT":
                    heading = (heading + 18.0) % 360.0
                    speed = 0.35
                else:
                    speed = 0.0
            elif target_wp:
                dlat = target_wp[0] - lat
                dlon = target_wp[1] - lon
                heading = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
                speed = 0.78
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
            if random.random() < 0.2:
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
                "scoop_status": "SCOOPING" if state.get("scoop_trigger") else "IDLE",
                "ai_fps": round(random.uniform(15.0, 22.0), 1),
                "detections": detections,
                "waste_counts": waste_counts,
                "waste_total": sum(waste_counts.values()),
            }

            post_resp = requests.post(f"{base_url}/api/telemetry", json=payload, timeout=3.0)
            post_resp.raise_for_status()
            print(
                f"[SIM] mode={control_mode} cmd={manual_cmd} lat={lat:.6f} lon={lon:.6f} "
                f"V={voltage:.2f} waste={sum(waste_counts.values())}"
            )
        except Exception as exc:
            print(f"[SIM] Error: {exc}")

        time.sleep(interval_sec)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ASV Roboat Simulator v3")
    parser.add_argument("--url", default="http://127.0.0.1:8000", help="Ground station base URL")
    parser.add_argument("--interval", type=float, default=1.0, help="Update interval in seconds")
    args = parser.parse_args()
    run_simulator(args.url.rstrip("/"), args.interval)
