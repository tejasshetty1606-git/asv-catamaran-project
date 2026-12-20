import asyncio
import csv
import math
import random
import time
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse
from pydantic import BaseModel, Field

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_HTML = BASE_DIR / "frontend" / "03_dashboard_ui.html"
LOG_DIR = Path(__file__).resolve().parent / "logs"
LOG_FILE = LOG_DIR / "02_telemetry_log.csv"

# 12V 5000mAh Li-ion pack (48 Wh usable energy at 80% DoD)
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
    "timestamp",
    "source",
    "fsm_state",
    "control_mode",
    "manual_cmd",
    "lat",
    "lon",
    "heading_deg",
    "speed_mps",
    "voltage_v",
    "current_a",
    "power_w",
    "est_runtime_min",
    "dist_left_cm",
    "dist_right_cm",
    "scoop_status",
    "ai_fps",
    "waste_total",
    "motor_jam_alert",
    "rth_triggered",
]


def _build_geofence(center_lat: float, center_lon: float) -> List[List[float]]:
    return [
        [round(center_lat - 0.00025, 6), round(center_lon - 0.00030, 6)],
        [round(center_lat + 0.00025, 6), round(center_lon - 0.00030, 6)],
        [round(center_lat + 0.00025, 6), round(center_lon + 0.00030, 6)],
        [round(center_lat - 0.00025, 6), round(center_lon + 0.00030, 6)],
    ]


def _default_waste_counts() -> Dict[str, int]:
    return {cls: 0 for cls in WASTE_CLASSES}


def _create_initial_state() -> Dict[str, Any]:
    return {
        "fsm_state": "STATE 1: WAYPOINT PATROL",
        "control_mode": "AUTO",
        "manual_cmd": "STOP",
        "lat": DEFAULT_HOME[0],
        "lon": DEFAULT_HOME[1],
        "heading_deg": 0.0,
        "speed_mps": 0.0,
        "voltage": 12.40,
        "current": 2.40,
        "power_w": 29.76,
        "est_runtime_min": 87.6,
        "dist_left_cm": 180.0,
        "dist_right_cm": 185.0,
        "scoop_status": "IDLE",
        "ai_fps": 0.0,
        "waste_counts": _default_waste_counts(),
        "waste_total": 0,
        "motor_jam_alert": False,
        "rth_triggered": False,
        "manual_rth": False,
        "scoop_trigger": False,
        "target_waypoint": None,
        "waypoints": [],
        "active_waypoint_index": None,
        "mission_status": "IDLE",
        "mission_metrics": None,
        "geofence_breach": False,
        "steer_back_target": None,
        "detections": [],
        "waste_hotspots": [],
        "home": list(DEFAULT_HOME),
        "geofence": [list(pt) for pt in DEFAULT_GEOFENCE],
        "trail": [[DEFAULT_HOME[0], DEFAULT_HOME[1]]],
        "esp32_online": False,
        "phone_online": False,
        "last_esp32_ts": 0.0,
        "last_phone_ts": 0.0,
        "last_update": datetime.now().isoformat(timespec="seconds"),
    }


state: Dict[str, Any] = _create_initial_state()


class Esp32Payload(BaseModel):
    voltage: float = Field(12.4, ge=0.0, le=25.0)
    current: float = Field(0.0, ge=0.0, le=30.0)
    dist_left_cm: float = Field(180.0, ge=0.0, le=500.0)
    dist_right_cm: float = Field(180.0, ge=0.0, le=500.0)
    scoop_status: str = "IDLE"


class PhonePayload(BaseModel):
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    heading_deg: float = Field(0.0, ge=0.0, le=360.0)
    speed_mps: float = Field(0.0, ge=0.0, le=20.0)
    ai_fps: float = Field(0.0, ge=0.0, le=120.0)
    detections: List[Dict[str, Any]] = Field(default_factory=list)
    waste_counts: Optional[Dict[str, int]] = None
    waste_total: Optional[int] = None
    fsm_state: Optional[str] = None


class MissionPlanPayload(BaseModel):
    boundary: List[List[float]] = Field(..., min_length=3)
    spacing_m: float = Field(5.0, ge=1.5, le=30.0)


class TelemetryPayload(BaseModel):
    source: str = "simulator"
    fsm_state: Optional[str] = None
    lat: Optional[float] = Field(None, ge=-90.0, le=90.0)
    lon: Optional[float] = Field(None, ge=-180.0, le=180.0)
    heading_deg: Optional[float] = Field(None, ge=0.0, le=360.0)
    speed_mps: Optional[float] = Field(None, ge=0.0, le=20.0)
    voltage: Optional[float] = Field(None, ge=0.0, le=25.0)
    current: Optional[float] = Field(None, ge=0.0, le=30.0)
    dist_left_cm: Optional[float] = Field(None, ge=0.0, le=500.0)
    dist_right_cm: Optional[float] = Field(None, ge=0.0, le=500.0)
    scoop_status: Optional[str] = None
    ai_fps: Optional[float] = Field(None, ge=0.0, le=120.0)
    detections: Optional[List[Dict[str, Any]]] = None
    waste_counts: Optional[Dict[str, int]] = None
    waste_total: Optional[int] = None
    active_waypoint_index: Optional[int] = None
    mission_status: Optional[str] = None


class CommandPayload(BaseModel):
    action: str
    lat: Optional[float] = None
    lon: Optional[float] = None
    mode: Optional[str] = None
    direction: Optional[str] = None
    value: Optional[bool] = None


class ConnectionManager:
    def __init__(self) -> None:
        self.active_connections: List[WebSocket] = []

    async def connect(self, websocket: WebSocket) -> None:
        await websocket.accept()
        self.active_connections.append(websocket)

    def disconnect(self, websocket: WebSocket) -> None:
        if websocket in self.active_connections:
            self.active_connections.remove(websocket)

    async def broadcast(self, payload: Dict[str, Any]) -> None:
        dead: List[WebSocket] = []
        for connection in self.active_connections:
            try:
                await connection.send_json(payload)
            except Exception:
                dead.append(connection)
        for connection in dead:
            self.disconnect(connection)


manager = ConnectionManager()


def _ensure_csv_header() -> None:
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    if not LOG_FILE.exists() or LOG_FILE.stat().st_size == 0:
        with LOG_FILE.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(CSV_HEADER)


def _append_csv_log(source: str) -> None:
    _ensure_csv_header()
    row = [
        datetime.now().isoformat(timespec="seconds"),
        source,
        state["fsm_state"],
        state["control_mode"],
        state["manual_cmd"],
        round(float(state["lat"]), 6),
        round(float(state["lon"]), 6),
        round(float(state["heading_deg"]), 2),
        round(float(state["speed_mps"]), 2),
        round(float(state["voltage"]), 2),
        round(float(state["current"]), 2),
        round(float(state["power_w"]), 2),
        round(float(state["est_runtime_min"]), 1),
        round(float(state["dist_left_cm"]), 1),
        round(float(state["dist_right_cm"]), 1),
        state["scoop_status"],
        round(float(state["ai_fps"]), 1),
        int(state["waste_total"]),
        bool(state["motor_jam_alert"]),
        bool(state["rth_triggered"]),
    ]
    with LOG_FILE.open("a", newline="", encoding="utf-8") as fh:
        csv.writer(fh).writerow(row)


def _refresh_online_flags() -> bool:
    now = time.time()
    prev_esp32 = state["esp32_online"]
    prev_phone = state["phone_online"]
    state["esp32_online"] = (now - state["last_esp32_ts"]) <= ONLINE_TIMEOUT_SEC
    state["phone_online"] = (now - state["last_phone_ts"]) <= ONLINE_TIMEOUT_SEC
    return prev_esp32 != state["esp32_online"] or prev_phone != state["phone_online"]


def _recompute_derived_metrics(requested_fsm_state: Optional[str] = None) -> None:
    voltage = float(state["voltage"])
    current = float(state["current"])
    power_w = round(voltage * current, 2)
    state["power_w"] = power_w

    soc = max(0.0, min(1.0, (voltage - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN)))
    remaining_wh = USABLE_BATTERY_WH * soc
    if power_w > 0.5:
        state["est_runtime_min"] = round((remaining_wh / power_w) * 60.0, 1)
    else:
        state["est_runtime_min"] = 999.0

    state["motor_jam_alert"] = current > MOTOR_JAM_CURRENT_THRESHOLD
    low_voltage = voltage < LOW_VOLTAGE_RTH_THRESHOLD
    state["rth_triggered"] = bool(low_voltage or state["manual_rth"])

    if state["control_mode"] == "MANUAL":
        state["fsm_state"] = f"MANUAL CONTROL ({state['manual_cmd']})"
    elif state["rth_triggered"]:
        state["fsm_state"] = "STATE 5: RETURN TO HOME"
    elif state["geofence_breach"]:
        state["fsm_state"] = "STATE 4: GEOFENCE STEER-BACK"
    elif state["dist_left_cm"] < 60.0 or state["dist_right_cm"] < 60.0:
        state["fsm_state"] = "STATE 4: OBSTACLE AVOIDANCE"
    elif state["scoop_status"] != "IDLE" or state["scoop_trigger"]:
        state["fsm_state"] = "STATE 3: SCOOPING WASTE"
    elif state["detections"]:
        state["fsm_state"] = "STATE 2: INTERCEPTING WASTE"
    elif requested_fsm_state:
        state["fsm_state"] = requested_fsm_state
    else:
        state["fsm_state"] = "STATE 1: WAYPOINT PATROL"

    state["last_update"] = datetime.now().isoformat(timespec="seconds")


def _append_trail_point(lat: float, lon: float) -> None:
    trail = state["trail"]
    if not trail or abs(trail[-1][0] - lat) > 1e-6 or abs(trail[-1][1] - lon) > 1e-6:
        trail.append([round(lat, 6), round(lon, 6)])
        if len(trail) > 250:
            del trail[: len(trail) - 250]


def _check_geofence(lat: float, lon: float) -> None:
    polygon = state["geofence"]
    inside = _point_in_polygon(lat, lon, polygon)
    state["geofence_breach"] = not inside
    if not inside:
        state["steer_back_target"] = _polygon_centroid(polygon)
    else:
        state["steer_back_target"] = None


def _record_waste_hotspot(lat: float, lon: float, waste_type: str, intensity: float = 0.85) -> None:
    hotspots = state["waste_hotspots"]
    hotspots.append(
        {
            "lat": round(lat, 6),
            "lon": round(lon, 6),
            "type": waste_type,
            "intensity": round(intensity, 2),
            "ts": datetime.now().isoformat(timespec="seconds"),
        }
    )
    if len(hotspots) > 120:
        del hotspots[: len(hotspots) - 120]


def _point_in_polygon(lat: float, lon: float, polygon: List[List[float]]) -> bool:
    if len(polygon) < 3:
        return True
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = polygon[i][0], polygon[i][1]
        xj, yj = polygon[j][0], polygon[j][1]
        intersects = ((yi > lon) != (yj > lon)) and (
            lat < (xj - xi) * (lon - yi) / ((yj - yi) or 1e-12) + xi
        )
        if intersects:
            inside = not inside
        j = i
    return inside


def _polygon_centroid(polygon: List[List[float]]) -> List[float]:
    if not polygon:
        return list(DEFAULT_HOME)
    lat_avg = sum(pt[0] for pt in polygon) / len(polygon)
    lon_avg = sum(pt[1] for pt in polygon) / len(polygon)
    return [round(lat_avg, 6), round(lon_avg, 6)]


def _plan_boustrophedon(boundary: List[List[float]], spacing_m: float) -> Dict[str, Any]:
    centroid = _polygon_centroid(boundary)
    lat0, lon0 = centroid[0], centroid[1]
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * max(0.2, math.cos(math.radians(lat0)))

    poly_xy = [
        ((pt[1] - lon0) * meters_per_deg_lon, (pt[0] - lat0) * meters_per_deg_lat)
        for pt in boundary
    ]

    min_x = min(p[0] for p in poly_xy)
    max_x = max(p[0] for p in poly_xy)
    min_y = min(p[1] for p in poly_xy)
    max_y = max(p[1] for p in poly_xy)

    waypoints: List[List[float]] = []
    y = min_y + spacing_m * 0.5
    row_idx = 0

    while y <= max_y - spacing_m * 0.25:
        intersections: List[float] = []
        n = len(poly_xy)
        for i in range(n):
            x1, y1 = poly_xy[i]
            x2, y2 = poly_xy[(i + 1) % n]
            if (y1 <= y < y2) or (y2 <= y < y1):
                t = (y - y1) / ((y2 - y1) or 1e-9)
                intersections.append(x1 + t * (x2 - x1))

        intersections.sort()
        for k in range(0, len(intersections) - 1, 2):
            xa = intersections[k]
            xb = intersections[k + 1]
            if xb - xa < 1.0:
                continue
            pts_x = [xa, xb] if row_idx % 2 == 0 else [xb, xa]
            for px in pts_x:
                w_lat = round(lat0 + (y / meters_per_deg_lat), 6)
                w_lon = round(lon0 + (px / meters_per_deg_lon), 6)
                waypoints.append([w_lat, w_lon])
        y += spacing_m
        row_idx += 1

    if not waypoints:
        waypoints = [[round(pt[0], 6), round(pt[1], 6)] for pt in boundary]

    total_dist_m = 0.0
    for i in range(1, len(waypoints)):
        dlat = (waypoints[i][0] - waypoints[i - 1][0]) * meters_per_deg_lat
        dlon = (waypoints[i][1] - waypoints[i - 1][1]) * meters_per_deg_lon
        total_dist_m += math.hypot(dlat, dlon)

    width_m = max_x - min_x
    height_m = max_y - min_y
    area_m2 = round(width_m * height_m * 0.75, 1)
    est_time_min = round((total_dist_m / 0.8) / 60.0, 1)

    return {
        "waypoints": waypoints,
        "metrics": {
            "waypoint_count": len(waypoints),
            "path_length_m": round(total_dist_m, 1),
            "approx_area_m2": area_m2,
            "est_time_min": est_time_min,
            "spacing_m": spacing_m,
        },
    }


def _public_state() -> Dict[str, Any]:
    _refresh_online_flags()
    return dict(state)


async def _online_watchdog() -> None:
    while True:
        await asyncio.sleep(2.0)
        if _refresh_online_flags():
            await manager.broadcast(_public_state())


@asynccontextmanager
async def lifespan(_: FastAPI):
    _ensure_csv_header()
    _recompute_derived_metrics()
    watchdog_task = asyncio.create_task(_online_watchdog())
    try:
        yield
    finally:
        watchdog_task.cancel()
        try:
            await watchdog_task
        except asyncio.CancelledError:
            pass


app = FastAPI(title="ASV Roboat Ground Station v3", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/", response_class=HTMLResponse)
async def serve_index() -> HTMLResponse:
    if not FRONTEND_HTML.exists():
        raise HTTPException(status_code=404, detail="Dashboard UI file not found.")
    return HTMLResponse(FRONTEND_HTML.read_text(encoding="utf-8"))


@app.get("/api/state")
async def get_state() -> Dict[str, Any]:
    return _public_state()


@app.post("/api/esp32")
async def ingest_esp32(payload: Esp32Payload) -> Dict[str, Any]:
    state["voltage"] = round(payload.voltage, 2)
    state["current"] = round(payload.current, 2)
    state["dist_left_cm"] = round(payload.dist_left_cm, 1)
    state["dist_right_cm"] = round(payload.dist_right_cm, 1)
    state["scoop_status"] = payload.scoop_status.upper()
    if state["scoop_status"] != "IDLE":
        state["scoop_trigger"] = False
    state["last_esp32_ts"] = time.time()
    state["esp32_online"] = True

    _recompute_derived_metrics()
    _append_csv_log("esp32")
    public = _public_state()
    await manager.broadcast(public)
    return {
        "ok": True,
        "control_mode": state["control_mode"],
        "manual_cmd": state["manual_cmd"],
        "rth_triggered": state["rth_triggered"],
        "scoop_trigger": state["scoop_trigger"],
        "target_waypoint": state["target_waypoint"],
        "steer_back_target": state["steer_back_target"],
        "state": public,
    }


@app.post("/api/phone")
async def ingest_phone(payload: PhonePayload) -> Dict[str, Any]:
    state["lat"] = round(payload.lat, 6)
    state["lon"] = round(payload.lon, 6)
    state["heading_deg"] = round(payload.heading_deg % 360.0, 2)
    state["speed_mps"] = round(payload.speed_mps, 2)
    state["ai_fps"] = round(payload.ai_fps, 1)
    state["detections"] = payload.detections
    state["last_phone_ts"] = time.time()
    state["phone_online"] = True

    if payload.waste_counts is not None:
        merged = _default_waste_counts()
        for k, v in payload.waste_counts.items():
            if k in merged:
                merged[k] = max(0, int(v))
        state["waste_counts"] = merged
        state["waste_total"] = sum(merged.values())
    elif payload.waste_total is not None:
        state["waste_total"] = max(0, int(payload.waste_total))

    for det in payload.detections:
        cls_name = str(det.get("class", "waste")).lower()
        conf = float(det.get("conf", 0.85))
        _record_waste_hotspot(state["lat"], state["lon"], cls_name, conf)

    _append_trail_point(state["lat"], state["lon"])
    _check_geofence(state["lat"], state["lon"])
    _recompute_derived_metrics(payload.fsm_state)
    _append_csv_log("phone")

    public = _public_state()
    await manager.broadcast(public)
    return {"ok": True, "state": public}


@app.get("/api/telemetry")
async def get_telemetry() -> Dict[str, Any]:
    return _public_state()


@app.post("/api/telemetry")
async def ingest_telemetry(payload: TelemetryPayload) -> Dict[str, Any]:
    now = time.time()
    if payload.source in ("esp32", "simulator", "sim"):
        state["last_esp32_ts"] = now
        state["esp32_online"] = True
    if payload.source in ("phone", "simulator", "sim"):
        state["last_phone_ts"] = now
        state["phone_online"] = True

    if payload.lat is not None and payload.lon is not None:
        state["lat"] = round(payload.lat, 6)
        state["lon"] = round(payload.lon, 6)
        _append_trail_point(state["lat"], state["lon"])
        _check_geofence(state["lat"], state["lon"])
    if payload.heading_deg is not None:
        state["heading_deg"] = round(payload.heading_deg % 360.0, 2)
    if payload.speed_mps is not None:
        state["speed_mps"] = round(payload.speed_mps, 2)
    if payload.voltage is not None:
        state["voltage"] = round(payload.voltage, 2)
    if payload.current is not None:
        state["current"] = round(payload.current, 2)
    if payload.dist_left_cm is not None:
        state["dist_left_cm"] = round(payload.dist_left_cm, 1)
    if payload.dist_right_cm is not None:
        state["dist_right_cm"] = round(payload.dist_right_cm, 1)
    if payload.scoop_status is not None:
        state["scoop_status"] = payload.scoop_status.upper()
        if state["scoop_status"] != "IDLE":
            state["scoop_trigger"] = False
    if payload.ai_fps is not None:
        state["ai_fps"] = round(payload.ai_fps, 1)
    if payload.detections is not None:
        state["detections"] = payload.detections
        for det in payload.detections:
            cls_name = str(det.get("class", "waste")).lower()
            conf = float(det.get("conf", 0.85))
            _record_waste_hotspot(state["lat"], state["lon"], cls_name, conf)
    if payload.waste_counts is not None:
        merged = _default_waste_counts()
        for k, v in payload.waste_counts.items():
            if k in merged:
                merged[k] = max(0, int(v))
        state["waste_counts"] = merged
        state["waste_total"] = sum(merged.values())
    elif payload.waste_total is not None:
        state["waste_total"] = max(0, int(payload.waste_total))

    if payload.active_waypoint_index is not None:
        state["active_waypoint_index"] = payload.active_waypoint_index
        if 0 <= payload.active_waypoint_index < len(state["waypoints"]):
            state["target_waypoint"] = state["waypoints"][payload.active_waypoint_index]
    if payload.mission_status is not None:
        state["mission_status"] = payload.mission_status.upper()

    _recompute_derived_metrics(payload.fsm_state)
    _append_csv_log(payload.source)
    public = _public_state()
    await manager.broadcast(public)
    return {"ok": True, "state": public}


@app.post("/api/mission/plan")
async def plan_mission(payload: MissionPlanPayload) -> Dict[str, Any]:
    plan = _plan_boustrophedon(payload.boundary, payload.spacing_m)
    state["geofence"] = [[round(pt[0], 6), round(pt[1], 6)] for pt in payload.boundary]
    state["waypoints"] = plan["waypoints"]
    state["active_waypoint_index"] = 0 if plan["waypoints"] else None
    state["target_waypoint"] = plan["waypoints"][0] if plan["waypoints"] else None
    state["mission_status"] = "ACTIVE" if plan["waypoints"] else "IDLE"
    state["mission_metrics"] = plan["metrics"]
    state["control_mode"] = "AUTO"
    state["manual_cmd"] = "STOP"

    _recompute_derived_metrics()
    public = _public_state()
    await manager.broadcast(public)
    return {"ok": True, "plan": plan, "state": public}


@app.post("/api/commands")
async def handle_command(payload: CommandPayload) -> Dict[str, Any]:
    action = payload.action.lower().strip()

    if action == "mode":
        mode = (payload.mode or "AUTO").upper().strip()
        if mode not in ("AUTO", "MANUAL"):
            raise HTTPException(status_code=400, detail="Mode must be AUTO or MANUAL.")
        state["control_mode"] = mode
        if mode == "AUTO":
            state["manual_cmd"] = "STOP"
    elif action == "manual_cmd":
        direction = (payload.direction or "STOP").upper().strip()
        if direction not in ("FORWARD", "BACKWARD", "LEFT", "RIGHT", "STOP"):
            raise HTTPException(status_code=400, detail="Invalid manual direction.")
        state["control_mode"] = "MANUAL"
        state["manual_cmd"] = direction
    elif action == "rth":
        state["manual_rth"] = bool(payload.value) if payload.value is not None else not state["manual_rth"]
        if state["manual_rth"]:
            state["control_mode"] = "AUTO"
            state["manual_cmd"] = "STOP"
    elif action == "scoop":
        state["scoop_trigger"] = True
        state["scoop_status"] = "EXTENDING"
    elif action == "set_waypoint":
        if payload.lat is None or payload.lon is None:
            raise HTTPException(status_code=400, detail="lat and lon are required.")
        wp = [round(payload.lat, 6), round(payload.lon, 6)]
        state["waypoints"] = [wp]
        state["active_waypoint_index"] = 0
        state["target_waypoint"] = wp
        state["mission_status"] = "ACTIVE"
        state["control_mode"] = "AUTO"
        state["manual_cmd"] = "STOP"
    elif action == "set_home":
        lat = round(payload.lat if payload.lat is not None else state["lat"], 6)
        lon = round(payload.lon if payload.lon is not None else state["lon"], 6)
        state["home"] = [lat, lon]
        state["geofence"] = _build_geofence(lat, lon)
        _check_geofence(state["lat"], state["lon"])
    elif action == "clear_trail":
        state["trail"] = [[round(state["lat"], 6), round(state["lon"], 6)]]
        state["waste_hotspots"] = []
    elif action == "reset_mission":
        state["waypoints"] = []
        state["active_waypoint_index"] = None
        state["target_waypoint"] = None
        state["mission_status"] = "IDLE"
        state["mission_metrics"] = None
        state["manual_rth"] = False
    else:
        raise HTTPException(status_code=400, detail=f"Unknown action: {action}")

    _recompute_derived_metrics()
    _append_csv_log("command")
    public = _public_state()
    await manager.broadcast(public)
    return {"ok": True, "state": public}


@app.post("/api/simulate")
async def simulate_step() -> Dict[str, Any]:
    now = time.time()
    state["last_esp32_ts"] = now
    state["last_phone_ts"] = now
    state["esp32_online"] = True
    state["phone_online"] = True

    lat = float(state["lat"])
    lon = float(state["lon"])
    heading = float(state["heading_deg"])

    if state["control_mode"] == "MANUAL":
        cmd = state["manual_cmd"]
        if cmd == "FORWARD":
            speed = 0.85
        elif cmd == "BACKWARD":
            speed = 0.45
            heading = (heading + 180.0) % 360.0
        elif cmd == "LEFT":
            heading = (heading - 18.0) % 360.0
            speed = 0.35
        elif cmd == "RIGHT":
            heading = (heading + 18.0) % 360.0
            speed = 0.35
        else:
            speed = 0.0
    else:
        target = state["home"] if state["rth_triggered"] else state["target_waypoint"]
        if target is None and state["waypoints"]:
            idx = state["active_waypoint_index"] or 0
            if idx < len(state["waypoints"]):
                target = state["waypoints"][idx]
                state["target_waypoint"] = target

        if target is not None:
            dlat = target[0] - lat
            dlon = target[1] - lon
            dist_m = math.hypot(dlat * 111320.0, dlon * 111320.0 * math.cos(math.radians(lat)))
            if dist_m < 2.0 and not state["rth_triggered"] and state["waypoints"]:
                next_idx = (state["active_waypoint_index"] or 0) + 1
                if next_idx < len(state["waypoints"]):
                    state["active_waypoint_index"] = next_idx
                    state["target_waypoint"] = state["waypoints"][next_idx]
                else:
                    state["mission_status"] = "COMPLETED"
                    state["target_waypoint"] = None
            bearing = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
            heading = bearing
            speed = 0.78
        else:
            heading = (heading + random.uniform(-12.0, 12.0)) % 360.0
            speed = 0.55

    step_m = speed * 0.8
    rad = math.radians(heading)
    new_lat = lat + (step_m * math.cos(rad)) / 111320.0
    new_lon = lon + (step_m * math.sin(rad)) / (111320.0 * max(0.2, math.cos(math.radians(lat))))

    state["lat"] = round(new_lat, 6)
    state["lon"] = round(new_lon, 6)
    state["heading_deg"] = round(heading, 2)
    state["speed_mps"] = round(speed, 2)
    state["voltage"] = round(max(10.6, float(state["voltage"]) - 0.004), 2)
    state["current"] = round(1.8 + speed * 2.2 + random.uniform(-0.15, 0.2), 2)
    state["dist_left_cm"] = round(random.uniform(90.0, 220.0), 1)
    state["dist_right_cm"] = round(random.uniform(90.0, 220.0), 1)
    state["ai_fps"] = round(random.uniform(14.0, 21.0), 1)

    if random.random() < 0.22:
        cls_name = random.choice(WASTE_CLASSES)
        state["detections"] = [{"class": cls_name, "conf": round(random.uniform(0.76, 0.96), 2)}]
        state["waste_counts"][cls_name] += 1
        state["waste_total"] = sum(state["waste_counts"].values())
        _record_waste_hotspot(new_lat, new_lon, cls_name, 0.88)
    else:
        state["detections"] = []

    if state["scoop_trigger"]:
        state["scoop_status"] = "SCOOPING"
        state["scoop_trigger"] = False
    else:
        state["scoop_status"] = "IDLE"

    _append_trail_point(state["lat"], state["lon"])
    _check_geofence(state["lat"], state["lon"])
    _recompute_derived_metrics()
    _append_csv_log("simulate")

    public = _public_state()
    await manager.broadcast(public)
    return {"ok": True, "state": public}


@app.get("/api/download-log")
async def download_log() -> FileResponse:
    _ensure_csv_header()
    return FileResponse(
        path=LOG_FILE,
        filename="02_telemetry_log.csv",
        media_type="text/csv",
    )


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
