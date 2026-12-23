import asyncio
import csv
import math
import random
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, StreamingResponse
from pydantic import BaseModel, Field

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_HTML = BASE_DIR / "frontend" / "index.html"
LOG_FILE = BASE_DIR / "asv_telemetry_log.csv"

USABLE_BATTERY_WH = 48.0
BATTERY_V_MIN = 10.5
BATTERY_V_MAX = 12.6
LOW_VOLTAGE_RTH_THRESHOLD = 11.0
MOTOR_JAM_CURRENT_THRESHOLD = 5.0
ONLINE_TIMEOUT_SEC = 5.0

DEFAULT_HOME = [12.9716, 77.5946]
DEFAULT_GEOFENCE = [
    [12.97135, 77.59430],
    [12.97185, 77.59430],
    [12.97185, 77.59490],
    [12.97135, 77.59490],
]
WASTE_CLASSES = ("bottle", "wrapper", "foam", "bag", "can", "cup")

CSV_HEADER = [
    "timestamp", "source", "mode", "fsm_state", "lat", "lon", "heading_deg",
    "speed_mps", "voltage_v", "current_a", "power_w", "est_runtime_min",
    "dist_left_cm", "dist_right_cm", "scoop_status", "ai_fps", "waste_total",
    "motor_jam_alert", "rth_triggered", "estop",
]


def _default_waste_counts() -> Dict[str, int]:
    return {c: 0 for c in WASTE_CLASSES}


def _create_initial_state() -> Dict[str, Any]:
    return {
        "mode": "MANUAL",
        "estop": False,
        "direction": "STOP",
        "left_pwm": 0,
        "right_pwm": 0,
        "conveyor_cmd": "STOP",
        "scoop_trigger": False,
        "rth_triggered": False,
        "manual_rth": False,
        "demo_running": False,
        "fsm_state": "STATE 1: WAYPOINT PATROL",
        "voltage": 12.40,
        "current": 2.40,
        "power_w": 29.76,
        "est_runtime_min": 87.6,
        "dist_left_cm": 180.0,
        "dist_right_cm": 185.0,
        "scoop_status": "IDLE",
        "motor_jam_alert": False,
        "lat": DEFAULT_HOME[0],
        "lon": DEFAULT_HOME[1],
        "heading_deg": 0.0,
        "speed_mps": 0.0,
        "home_waypoint": list(DEFAULT_HOME),
        "target_waypoint": None,
        "trail": [list(DEFAULT_HOME)],
        "geofence": [list(p) for p in DEFAULT_GEOFENCE],
        "waypoints": [],
        "active_waypoint_index": None,
        "mission_status": "IDLE",
        "mission_metrics": None,
        "geofence_breach": False,
        "steer_back_target": None,
        "waste_counts": _default_waste_counts(),
        "waste_total": 0,
        "esp_ack": {
            "direction": "STOP",
            "left_pwm": 0,
            "right_pwm": 0,
            "conveyor_state": "STOP",
            "status_msg": "Idle",
        },
        "yolo": {
            "waste_detected": False,
            "latest_class": "None",
            "confidence": 0.0,
            "ai_fps": 0.0,
            "detections": [],
            "last_seen": None,
        },
        "last_esp32_ts": 0.0,
        "last_yolo_ts": 0.0,
        "event_log": [],
        "last_updated": datetime.now().strftime("%H:%M:%S"),
    }


asv_state: Dict[str, Any] = _create_initial_state()
_sim_step = 0
_sim_task: Optional[asyncio.Task] = None


class SimulatePayload(BaseModel):
    action: Optional[str] = None
    toggle: Optional[bool] = None


class CommandPayload(BaseModel):
    mode: Optional[str] = None
    command: Optional[str] = None
    direction: Optional[str] = None
    left_pwm: Optional[int] = None
    right_pwm: Optional[int] = None
    conveyor_cmd: Optional[str] = None
    estop: Optional[bool] = None
    toggle_estop: Optional[bool] = None
    rth: Optional[bool] = None
    toggle_rth: Optional[bool] = None
    scoop_test: Optional[bool] = None
    waypoint: Optional[List[float]] = None
    lat: Optional[float] = None
    lon: Optional[float] = None
    reset: Optional[bool] = None


class Esp32Payload(BaseModel):
    voltage: Optional[float] = Field(None, ge=0.0, le=30.0)
    current: Optional[float] = Field(None, ge=0.0, le=50.0)
    dist_left_cm: Optional[float] = Field(None, ge=0.0, le=1000.0)
    dist_right_cm: Optional[float] = Field(None, ge=0.0, le=1000.0)
    scoop_status: Optional[str] = None
    actual_left_pwm: Optional[int] = None
    actual_right_pwm: Optional[int] = None
    conveyor_state: Optional[str] = None
    status_msg: Optional[str] = None


class PhonePayload(BaseModel):
    lat: Optional[float] = Field(None, ge=-90.0, le=90.0)
    lon: Optional[float] = Field(None, ge=-180.0, le=180.0)
    heading_deg: Optional[float] = None
    speed_mps: Optional[float] = None
    fsm_state: Optional[str] = None
    ai_fps: Optional[float] = None
    waste_detected: Optional[bool] = None
    latest_class: Optional[str] = None
    confidence: Optional[float] = None
    detections: List[Dict[str, Any]] = Field(default_factory=list)
    waste_counts: Optional[Dict[str, int]] = None


class MissionPlanPayload(BaseModel):
    boundary: List[List[float]] = Field(..., min_length=3)
    spacing_m: float = Field(1.5, ge=0.5, le=5.0)


class ConnectionManager:
    def __init__(self) -> None:
        self.active: List[WebSocket] = []

    async def connect(self, ws: WebSocket) -> None:
        await ws.accept()
        self.active.append(ws)

    def disconnect(self, ws: WebSocket) -> None:
        if ws in self.active:
            self.active.remove(ws)

    async def broadcast(self, payload: Dict[str, Any]) -> None:
        stale: List[WebSocket] = []
        for ws in list(self.active):
            try:
                await ws.send_json(payload)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self.disconnect(ws)


manager = ConnectionManager()
app = FastAPI(title="ASV Roboat v4 Unified Ground Station", version="4.0.0")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


def _log_event(msg: str) -> None:
    ts = datetime.now().strftime("%H:%M:%S")
    asv_state["event_log"].insert(0, f"[{ts}] {msg}")
    asv_state["event_log"] = asv_state["event_log"][:40]


def _ensure_csv() -> None:
    if not LOG_FILE.exists() or LOG_FILE.stat().st_size == 0:
        with LOG_FILE.open("w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow(CSV_HEADER)


def _append_csv(source: str) -> None:
    _ensure_csv()
    with LOG_FILE.open("a", newline="", encoding="utf-8") as f:
        csv.writer(f).writerow([
            datetime.now().isoformat(timespec="seconds"), source, asv_state["mode"],
            asv_state["fsm_state"], asv_state["lat"], asv_state["lon"],
            asv_state["heading_deg"], asv_state["speed_mps"], asv_state["voltage"],
            asv_state["current"], asv_state["power_w"], asv_state["est_runtime_min"],
            asv_state["dist_left_cm"], asv_state["dist_right_cm"], asv_state["scoop_status"],
            asv_state["yolo"]["ai_fps"], asv_state["waste_total"],
            asv_state["motor_jam_alert"], asv_state["rth_triggered"], asv_state["estop"],
        ])


def _point_in_polygon(lat: float, lon: float, poly: List[List[float]]) -> bool:
    if len(poly) < 3:
        return True
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        yi, xi = poly[i][0], poly[i][1]
        yj, xj = poly[j][0], poly[j][1]
        if ((yi > lat) != (yj > lat)) and (lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def _plan_boustrophedon(boundary: List[List[float]], spacing_m: float) -> Dict[str, Any]:
    lat0 = sum(p[0] for p in boundary) / len(boundary)
    lon0 = sum(p[1] for p in boundary) / len(boundary)
    m_lat = 111320.0
    m_lon = 111320.0 * max(0.1, math.cos(math.radians(lat0)))
    pts = [((p[1] - lon0) * m_lon, (p[0] - lat0) * m_lat) for p in boundary]
    n = len(pts)
    area_m2 = round(abs(sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))) * 0.5, 1)

    best_len, theta = -1.0, 0.0
    for i in range(n):
        dx, dy = pts[(i + 1) % n][0] - pts[i][0], pts[(i + 1) % n][1] - pts[i][1]
        if dx * dx + dy * dy > best_len:
            best_len = dx * dx + dy * dy
            theta = math.atan2(dy, dx)

    ct, st = math.cos(-theta), math.sin(-theta)
    rot = [(x * ct - y * st, x * st + y * ct) for x, y in pts]
    y, max_y = min(p[1] for p in rot) + spacing_m * 0.5, max(p[1] for p in rot)
    w_rot: List[tuple] = []
    row = 0
    while y <= max_y:
        xs = []
        for i in range(n):
            x1, y1 = rot[i]
            x2, y2 = rot[(i + 1) % n]
            if (y1 <= y < y2) or (y2 <= y < y1):
                xs.append(x1 + ((y - y1) / (y2 - y1)) * (x2 - x1))
        xs.sort()
        rpts = [(xs[k], y) for k in range(len(xs) - 1)]
        if row % 2 == 1:
            rpts.reverse()
        w_rot.extend(rpts)
        y += spacing_m
        row += 1

    cb, sb = math.cos(theta), math.sin(theta)
    waypoints, dist_m, prev = [], 0.0, None
    for rx, ry in w_rot:
        mx, my = rx * cb - ry * sb, rx * sb + ry * cb
        if prev is not None:
            dist_m += math.hypot(mx - prev[0], my - prev[1])
        prev = (mx, my)
        waypoints.append([round(lat0 + my / m_lat, 6), round(lon0 + mx / m_lon, 6)])

    dist_m = round(dist_m, 1)
    dur_min = round((dist_m / 0.3) / 60.0, 1) if dist_m > 0 else 0.0
    batt_pct = round((((dur_min / 60.0) * 30.0) / 60.0) * 100.0, 1)
    return {
        "waypoints": waypoints,
        "metrics": {
            "area_m2": area_m2,
            "total_distance_m": dist_m,
            "est_duration_min": dur_min,
            "est_battery_pct": batt_pct,
            "battery_warning": batt_pct > 80.0,
        },
    }


def _recompute_metrics(req_fsm: Optional[str] = None) -> None:
    v, i = float(asv_state["voltage"]), float(asv_state["current"])
    p = round(v * i, 2)
    asv_state["power_w"] = p
    usable = max(0.0, min(1.0, (v - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN)))
    asv_state["est_runtime_min"] = round(((USABLE_BATTERY_WH * usable) / p) * 60.0, 1) if p > 0.5 else 0.0
    low_batt = 2.0 <= v < LOW_VOLTAGE_RTH_THRESHOLD
    asv_state["rth_triggered"] = bool(low_batt or asv_state["manual_rth"])
    asv_state["motor_jam_alert"] = bool(i > MOTOR_JAM_CURRENT_THRESHOLD)

    if low_batt:
        asv_state["fsm_state"] = "STATE 4: RETURN-TO-HOME (LOW BATT)"
    elif asv_state["manual_rth"]:
        asv_state["fsm_state"] = "STATE 4: RETURN-TO-HOME (MANUAL)"
    elif asv_state["motor_jam_alert"]:
        asv_state["fsm_state"] = "FAULT: MOTOR JAM"
    elif float(asv_state["dist_left_cm"]) < 40.0 or float(asv_state["dist_right_cm"]) < 40.0:
        asv_state["fsm_state"] = "STATE 3: OBSTACLE AVOIDANCE"
    elif req_fsm:
        asv_state["fsm_state"] = req_fsm
    elif asv_state["fsm_state"].startswith(("STATE 4:", "FAULT:", "STATE 3:")):
        asv_state["fsm_state"] = "STATE 1: WAYPOINT PATROL"

    asv_state["waste_total"] = sum(int(x) for x in asv_state["waste_counts"].values())
    asv_state["last_updated"] = datetime.now().strftime("%H:%M:%S")


def _public_state() -> Dict[str, Any]:
    now = time.time()
    out = dict(asv_state)
    out["esp32_online"] = (now - asv_state["last_esp32_ts"]) <= ONLINE_TIMEOUT_SEC
    out["yolo_online"] = (now - asv_state["last_yolo_ts"]) <= ONLINE_TIMEOUT_SEC
    out["phone_online"] = out["yolo_online"]
    return out


@app.get("/", response_class=HTMLResponse)
async def serve_index() -> HTMLResponse:
    if not FRONTEND_HTML.exists():
        raise HTTPException(status_code=404, detail="frontend/index.html not found")
    return HTMLResponse(content=FRONTEND_HTML.read_text(encoding="utf-8"))


@app.get("/api/commands")
async def get_commands() -> Dict[str, Any]:
    estop = bool(asv_state["estop"])
    return {
        "status": "ok",
        "mode": asv_state["mode"],
        "estop": estop,
        "direction": asv_state["direction"],
        "left_pwm": 0 if estop else int(asv_state["left_pwm"]),
        "right_pwm": 0 if estop else int(asv_state["right_pwm"]),
        "conveyor_cmd": "STOP" if estop else asv_state["conveyor_cmd"],
        "scoop_trigger": bool(asv_state["scoop_trigger"]),
        "rth_command": bool(asv_state["rth_triggered"]),
        "waste_alert": bool(asv_state["yolo"]["waste_detected"]),
        "detected_class": asv_state["yolo"]["latest_class"],
        "target_waypoint": asv_state["target_waypoint"],
    }


@app.post("/api/commands")
async def post_commands(payload: CommandPayload) -> Dict[str, Any]:
    if payload.reset:
        asv_state["estop"] = False
        asv_state["rth_triggered"] = False
        asv_state["manual_rth"] = False
        asv_state["demo_running"] = False
        asv_state["scoop_trigger"] = False
        asv_state["scoop_status"] = "IDLE"
        asv_state["motor_jam_alert"] = False
        asv_state["geofence_breach"] = False
        asv_state["left_pwm"] = 0
        asv_state["right_pwm"] = 0
        asv_state["direction"] = "STOP"
        asv_state["conveyor_cmd"] = "STOP"
        asv_state["waste_counts"] = _default_waste_counts()
        asv_state["waste_total"] = 0
        asv_state["trail"] = [[asv_state["lat"], asv_state["lon"]]]
        asv_state["fsm_state"] = "STATE 1: WAYPOINT PATROL" if asv_state["mode"] == "AUTO" else "MANUAL OVERRIDE"
        _log_event("CMD -> System Reset Complete")
    elif payload.toggle_estop or payload.estop is not None:
        asv_state["estop"] = (not asv_state["estop"]) if payload.toggle_estop else bool(payload.estop)
        if asv_state["estop"]:
            asv_state["left_pwm"] = 0
            asv_state["right_pwm"] = 0
            asv_state["conveyor_cmd"] = "STOP"
            asv_state["direction"] = "ESTOP"
            _log_event("CMD -> ESTOP ENGAGED")
        else:
            asv_state["direction"] = "STOP"
            _log_event("CMD -> ESTOP RELEASED")
    else:
        if payload.mode and payload.mode.upper() in ("AUTO", "MANUAL"):
            m = payload.mode.upper()
            asv_state["mode"] = m
            if m == "AUTO":
                asv_state["left_pwm"] = 0
                asv_state["right_pwm"] = 0
                asv_state["direction"] = "STOP"
                _recompute_metrics("STATE 1: WAYPOINT PATROL")
            _log_event(f"CMD -> Mode: {m}")
        if not asv_state["estop"]:
            if payload.direction is not None:
                d = payload.direction.strip().upper()
                asv_state["direction"] = d
                if d == "FRONT":
                    asv_state["left_pwm"], asv_state["right_pwm"] = 180, 180
                elif d == "BACK":
                    asv_state["left_pwm"], asv_state["right_pwm"] = -180, -180
                elif d == "LEFT":
                    asv_state["left_pwm"], asv_state["right_pwm"] = -160, 160
                elif d == "RIGHT":
                    asv_state["left_pwm"], asv_state["right_pwm"] = 160, -160
                else:
                    asv_state["left_pwm"], asv_state["right_pwm"] = 0, 0
                _log_event(f"CMD -> {d} (L:{asv_state['left_pwm']} R:{asv_state['right_pwm']})")
            if payload.left_pwm is not None:
                asv_state["left_pwm"] = max(-255, min(255, int(payload.left_pwm)))
            if payload.right_pwm is not None:
                asv_state["right_pwm"] = max(-255, min(255, int(payload.right_pwm)))
            if payload.conveyor_cmd is not None:
                c = payload.conveyor_cmd.strip().upper()
                if c in ("COLLECT", "STOP", "REVERSE"):
                    asv_state["conveyor_cmd"] = c
                    _log_event(f"CMD -> Conveyor: {c}")
        if payload.toggle_rth or payload.rth is not None or payload.command == "rth":
            if payload.toggle_rth:
                asv_state["manual_rth"] = not asv_state["rth_triggered"]
            elif payload.rth is not None:
                asv_state["manual_rth"] = bool(payload.rth)
            else:
                asv_state["manual_rth"] = not asv_state["rth_triggered"]
            asv_state["rth_triggered"] = asv_state["manual_rth"]
            if asv_state["rth_triggered"]:
                asv_state["fsm_state"] = "STATE 4: RETURN-TO-HOME (RTH)"
                _log_event("CMD -> Force RTH ACTIVATED")
            else:
                asv_state["fsm_state"] = "STATE 1: WAYPOINT PATROL" if asv_state["mode"] == "AUTO" else "MANUAL OVERRIDE"
                _log_event("CMD -> Force RTH CANCELLED")
        if payload.scoop_test or payload.command == "scoop_test":
            asv_state["conveyor_cmd"] = "COLLECT"
            _log_event("CMD -> Conveyor triggered (COLLECT)")
        if payload.waypoint is not None and len(payload.waypoint) == 2:
            asv_state["target_waypoint"] = [round(float(payload.waypoint[0]), 6), round(float(payload.waypoint[1]), 6)]
        elif payload.lat is not None and payload.lon is not None:
            asv_state["target_waypoint"] = [round(float(payload.lat), 6), round(float(payload.lon), 6)]

    snap = _public_state()
    await manager.broadcast(snap)
    return {"status": "ok", "state": snap}


@app.post("/api/esp32")
@app.post("/api/telemetry")
async def ingest_esp32(payload: Esp32Payload) -> Dict[str, Any]:
    asv_state["last_esp32_ts"] = time.time()
    if payload.voltage is not None:
        asv_state["voltage"] = round(payload.voltage, 2)
    if payload.current is not None:
        asv_state["current"] = round(payload.current, 2)
    if payload.dist_left_cm is not None:
        asv_state["dist_left_cm"] = round(payload.dist_left_cm, 1)
    if payload.dist_right_cm is not None:
        asv_state["dist_right_cm"] = round(payload.dist_right_cm, 1)
    if payload.scoop_status is not None:
        asv_state["scoop_status"] = payload.scoop_status

    if any(x is not None for x in (payload.actual_left_pwm, payload.actual_right_pwm, payload.conveyor_state, payload.status_msg)):
        new_ack = {
            "direction": asv_state["direction"],
            "left_pwm": int(payload.actual_left_pwm if payload.actual_left_pwm is not None else asv_state["left_pwm"]),
            "right_pwm": int(payload.actual_right_pwm if payload.actual_right_pwm is not None else asv_state["right_pwm"]),
            "conveyor_state": str(payload.conveyor_state or asv_state["conveyor_cmd"]),
            "status_msg": str(payload.status_msg or "OK"),
        }
        if new_ack != asv_state["esp_ack"] or "Waste alert" in new_ack["status_msg"]:
            _log_event(f"ESP32 -> L:{new_ack['left_pwm']} R:{new_ack['right_pwm']} Conv:{new_ack['conveyor_state']} ({new_ack['status_msg']})")
        asv_state["esp_ack"] = new_ack

    _recompute_metrics()
    _append_csv("esp32")

    scoop_cmd = bool(asv_state["scoop_trigger"])
    if scoop_cmd:
        asv_state["scoop_trigger"] = False

    snap = _public_state()
    await manager.broadcast(snap)
    estop = bool(asv_state["estop"])
    return {
        "status": "ok",
        "mode": asv_state["mode"],
        "estop": estop,
        "direction": asv_state["direction"],
        "left_pwm": 0 if estop else int(asv_state["left_pwm"]),
        "right_pwm": 0 if estop else int(asv_state["right_pwm"]),
        "conveyor_cmd": "STOP" if estop else asv_state["conveyor_cmd"],
        "scoop_trigger": False if estop else (asv_state["conveyor_cmd"] == "COLLECT"),
        "rth_command": bool(asv_state["rth_triggered"]),
        "waste_alert": bool(asv_state["yolo"]["waste_detected"]),
        "detected_class": asv_state["yolo"]["latest_class"],
        "target_waypoint": asv_state["target_waypoint"],
    }


@app.post("/api/phone")
@app.post("/api/yolo")
async def ingest_phone(payload: PhonePayload) -> Dict[str, Any]:
    asv_state["last_yolo_ts"] = time.time()
    if payload.lat is not None and payload.lon is not None:
        lat_r, lon_r = round(payload.lat, 6), round(payload.lon, 6)
        asv_state["lat"], asv_state["lon"] = lat_r, lon_r
        if not asv_state["trail"] or asv_state["trail"][-1] != [lat_r, lon_r]:
            asv_state["trail"].append([lat_r, lon_r])
            asv_state["trail"] = asv_state["trail"][-150:]
        asv_state["geofence_breach"] = not _point_in_polygon(lat_r, lon_r, asv_state["geofence"])
    if payload.heading_deg is not None:
        asv_state["heading_deg"] = round(payload.heading_deg % 360.0, 1)
    if payload.speed_mps is not None:
        asv_state["speed_mps"] = round(max(0.0, payload.speed_mps), 2)
    if payload.waste_counts:
        merged = _default_waste_counts()
        merged.update({k.lower(): int(v) for k, v in payload.waste_counts.items()})
        asv_state["waste_counts"] = merged

    det_flag = bool(payload.waste_detected) if payload.waste_detected is not None else (len(payload.detections) > 0)
    cls_name = payload.latest_class or (payload.detections[0].get("class", "Waste") if payload.detections else "None")
    conf = payload.confidence if payload.confidence is not None else (payload.detections[0].get("confidence", 0.0) if payload.detections else 0.0)
    fps = payload.ai_fps if payload.ai_fps is not None else asv_state["yolo"]["ai_fps"]
    asv_state["yolo"] = {
        "waste_detected": det_flag,
        "latest_class": str(cls_name),
        "confidence": round(float(conf), 3),
        "ai_fps": round(float(fps), 1),
        "detections": payload.detections,
        "last_seen": datetime.now().strftime("%H:%M:%S"),
    }
    if det_flag:
        _log_event(f"YOLO -> {cls_name} ({round(float(conf) * 100)}%)")

    _recompute_metrics(payload.fsm_state)
    _append_csv("phone")
    snap = _public_state()
    await manager.broadcast(snap)
    return {"status": "ok"}


@app.get("/api/mission")
async def get_mission() -> Dict[str, Any]:
    return {
        "geofence": asv_state["geofence"],
        "waypoints": asv_state["waypoints"],
        "active_waypoint_index": asv_state["active_waypoint_index"],
        "mission_status": asv_state["mission_status"],
        "mission_metrics": asv_state["mission_metrics"],
    }


@app.post("/api/mission/plan")
async def plan_mission(payload: MissionPlanPayload) -> Dict[str, Any]:
    geofence = [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in payload.boundary]
    plan = _plan_boustrophedon(geofence, payload.spacing_m)
    asv_state["geofence"] = geofence
    asv_state["waypoints"] = plan["waypoints"]
    asv_state["mission_metrics"] = plan["metrics"]
    asv_state["active_waypoint_index"] = 0 if plan["waypoints"] else None
    asv_state["target_waypoint"] = plan["waypoints"][0] if plan["waypoints"] else None
    asv_state["mission_status"] = "ACTIVE" if plan["waypoints"] else "PLANNED"
    snap = _public_state()
    await manager.broadcast(snap)
    return {"status": "ok", "geofence": geofence, "waypoints": plan["waypoints"], "mission_metrics": plan["metrics"]}


async def _run_sim_tick() -> Dict[str, Any]:
    global _sim_step
    _sim_step += 1
    angle = _sim_step * 0.14
    asv_state["lat"] = round(DEFAULT_HOME[0] + 0.00014 * math.sin(angle), 6)
    asv_state["lon"] = round(DEFAULT_HOME[1] + 0.00018 * math.cos(angle), 6)
    asv_state["heading_deg"] = round((math.degrees(angle) + 360.0) % 360.0, 1)
    asv_state["speed_mps"] = 0.72
    asv_state["trail"].append([asv_state["lat"], asv_state["lon"]])
    asv_state["trail"] = asv_state["trail"][-150:]
    asv_state["last_esp32_ts"] = time.time()
    asv_state["last_yolo_ts"] = time.time()
    if _sim_step % 6 == 0:
        picked = random.choice(WASTE_CLASSES)
        asv_state["waste_counts"][picked] += 1
    _recompute_metrics("STATE 1: WAYPOINT PATROL")
    snap = _public_state()
    await manager.broadcast(snap)
    return snap


async def _sim_loop() -> None:
    while asv_state["demo_running"]:
        await _run_sim_tick()
        await asyncio.sleep(1.0)


@app.post("/api/simulate")
async def simulate_step(payload: Optional[SimulatePayload] = None) -> Dict[str, Any]:
    global _sim_task
    if payload and (payload.toggle or payload.action in ("start", "stop")):
        if payload.toggle:
            asv_state["demo_running"] = not asv_state["demo_running"]
        elif payload.action == "start":
            asv_state["demo_running"] = True
        elif payload.action == "stop":
            asv_state["demo_running"] = False

        if asv_state["demo_running"]:
            _log_event("SIM -> Demo Simulation Started")
            if _sim_task is None or _sim_task.done():
                _sim_task = asyncio.create_task(_sim_loop())
        else:
            _log_event("SIM -> Demo Simulation Stopped")
        snap = _public_state()
        await manager.broadcast(snap)
        return snap

    return await _run_sim_tick()


@app.get("/api/download-log")
async def download_log() -> FileResponse:
    _ensure_csv()
    return FileResponse(path=LOG_FILE, media_type="text/csv", filename="asv_telemetry_log.csv")


@app.get("/api/video_proxy")
async def video_proxy(url: str = Query(...)) -> StreamingResponse:
    import requests
    r = requests.get(url, stream=True, timeout=5)
    return StreamingResponse(r.iter_content(chunk_size=4096), media_type=r.headers.get("content-type", "multipart/x-mixed-replace; boundary=frame"))


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    await manager.connect(websocket)
    try:
        await websocket.send_json(_public_state())
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        manager.disconnect(websocket)
    except Exception:
        manager.disconnect(websocket)


if __name__ == "__main__":
    import uvicorn

    uvicorn.run(app, host="0.0.0.0", port=8000)
