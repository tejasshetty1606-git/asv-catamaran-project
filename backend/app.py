import asyncio
import csv
import math
import random
import time
import urllib.error
import urllib.request
from contextlib import asynccontextmanager
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, StreamingResponse
from pydantic import BaseModel, Field

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_HTML = BASE_DIR / "frontend" / "index.html"
LOG_FILE = BASE_DIR / "asv_telemetry_log.csv"

# 12V 5000mAh Li-ion pack (48 Wh usable energy at 80% DoD)
USABLE_BATTERY_WH = 48.0
BATTERY_V_MIN = 10.5
BATTERY_V_MAX = 12.6
LOW_VOLTAGE_RTH_THRESHOLD = 11.0
MOTOR_JAM_CURRENT_THRESHOLD = 5.0
ONLINE_TIMEOUT_SEC = 5.0
EMA_ALPHA = 0.3
OBSTACLE_THRESHOLD_CM = 40.0
OBSTACLE_REQUIRED_CONSECUTIVE = 2
DEMO_SIM_TIMEOUT_SEC = 3.0
WS_BROADCAST_INTERVAL_SEC = 1.0

DEFAULT_HOME = [12.9716, 77.5946]
WASTE_CLASSES = ("bottle", "wrapper", "foam", "bag", "can", "cup")

CSV_HEADER = [
    "timestamp",
    "source",
    "fsm_state",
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
        "mode": "AUTO",
        "left_pwm": 0,
        "right_pwm": 0,
        "home_waypoint": list(DEFAULT_HOME),
        "geofence": _build_geofence(DEFAULT_HOME[0], DEFAULT_HOME[1]),
        "trail": [[DEFAULT_HOME[0], DEFAULT_HOME[1]]],
        "detections": [],
        "phone_gps_centered": False,
        "obstacle_consec_count": 0,
        "demo_sim_active": False,
        "demo_sim_last_ts": 0.0,
        "esp32_online": False,
        "phone_online": False,
        "last_esp32_ts": 0.0,
        "last_phone_ts": 0.0,
        "last_update": datetime.now().isoformat(timespec="seconds"),
    }


asv_state: Dict[str, Any] = _create_initial_state()
_sim_step_counter = 0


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
    spacing_m: float = Field(1.5, ge=0.5, le=5.0)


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
    command: Optional[str] = None
    action: Optional[str] = None
    mode: Optional[str] = None
    left_pwm: Optional[int] = None
    right_pwm: Optional[int] = None
    rth: Optional[bool] = None
    scoop_test: Optional[bool] = None
    waypoint: Optional[List[float]] = None
    lat: Optional[float] = None
    lon: Optional[float] = None
    reset: Optional[bool] = None
    value: Optional[bool] = None
    demo_sim: Optional[bool] = None


class ConnectionManager:
    def __init__(self) -> None:
        self.active_connections: List[WebSocket] = []
        self._last_broadcast_ts: float = 0.0
        self._dirty: bool = False
        self._lock: Optional[asyncio.Lock] = None

    def _get_lock(self) -> asyncio.Lock:
        if self._lock is None:
            self._lock = asyncio.Lock()
        return self._lock

    async def connect(self, websocket: WebSocket) -> None:
        await websocket.accept()
        self.active_connections.append(websocket)

    def disconnect(self, websocket: WebSocket) -> None:
        if websocket in self.active_connections:
            self.active_connections.remove(websocket)

    async def _send_all(self, payload: Dict[str, Any]) -> None:
        dead: List[WebSocket] = []
        for connection in list(self.active_connections):
            try:
                await connection.send_json(payload)
            except Exception:
                dead.append(connection)
        for connection in dead:
            self.disconnect(connection)

    async def broadcast(self, payload: Dict[str, Any]) -> None:
        async with self._get_lock():
            now = time.monotonic()
            if (now - self._last_broadcast_ts) >= WS_BROADCAST_INTERVAL_SEC:
                self._last_broadcast_ts = now
                self._dirty = False
                await self._send_all(payload)
            else:
                self._dirty = True

    async def flush_if_due(self) -> None:
        async with self._get_lock():
            if not self._dirty:
                return
            now = time.monotonic()
            if (now - self._last_broadcast_ts) >= WS_BROADCAST_INTERVAL_SEC:
                self._last_broadcast_ts = now
                self._dirty = False
                await self._send_all(_public_state())


manager = ConnectionManager()


def _ensure_csv_header() -> None:
    if not LOG_FILE.exists() or LOG_FILE.stat().st_size == 0:
        with LOG_FILE.open("w", newline="", encoding="utf-8") as fh:
            csv.writer(fh).writerow(CSV_HEADER)


def _append_csv_log(source: str) -> None:
    _ensure_csv_header()
    row = [
        datetime.now().isoformat(timespec="seconds"),
        source,
        asv_state["fsm_state"],
        round(float(asv_state["lat"]), 6),
        round(float(asv_state["lon"]), 6),
        round(float(asv_state["heading_deg"]), 2),
        round(float(asv_state["speed_mps"]), 2),
        round(float(asv_state["voltage"]), 2),
        round(float(asv_state["current"]), 2),
        round(float(asv_state["power_w"]), 2),
        round(float(asv_state["est_runtime_min"]), 1),
        round(float(asv_state["dist_left_cm"]), 1),
        round(float(asv_state["dist_right_cm"]), 1),
        asv_state["scoop_status"],
        round(float(asv_state["ai_fps"]), 1),
        int(asv_state["waste_total"]),
        bool(asv_state["motor_jam_alert"]),
        bool(asv_state["rth_triggered"]),
    ]
    with LOG_FILE.open("a", newline="", encoding="utf-8") as fh:
        csv.writer(fh).writerow(row)


def _refresh_online_flags() -> bool:
    now = time.time()
    prev_esp32 = asv_state["esp32_online"]
    prev_phone = asv_state["phone_online"]
    asv_state["esp32_online"] = (now - asv_state["last_esp32_ts"]) <= ONLINE_TIMEOUT_SEC
    asv_state["phone_online"] = (now - asv_state["last_phone_ts"]) <= ONLINE_TIMEOUT_SEC
    return prev_esp32 != asv_state["esp32_online"] or prev_phone != asv_state["phone_online"]


def _apply_ema(prev_val: float, incoming_val: float, alpha: float = EMA_ALPHA) -> float:
    return round(alpha * float(incoming_val) + (1.0 - alpha) * float(prev_val), 2)


def _update_obstacle_debounce() -> None:
    if float(asv_state["dist_left_cm"]) < OBSTACLE_THRESHOLD_CM or float(asv_state["dist_right_cm"]) < OBSTACLE_THRESHOLD_CM:
        asv_state["obstacle_consec_count"] = int(asv_state.get("obstacle_consec_count", 0)) + 1
    else:
        asv_state["obstacle_consec_count"] = 0


def _is_demo_sim_active() -> bool:
    if not asv_state.get("demo_sim_active"):
        return False
    if (time.time() - float(asv_state.get("demo_sim_last_ts", 0.0))) > DEMO_SIM_TIMEOUT_SEC:
        asv_state["demo_sim_active"] = False
        return False
    return True


def _recompute_derived_metrics(requested_fsm_state: Optional[str] = None) -> None:
    voltage = float(asv_state["voltage"])
    current = float(asv_state["current"])
    power_w = round(voltage * current, 2)
    asv_state["power_w"] = power_w

    soc = max(0.0, min(1.0, (voltage - BATTERY_V_MIN) / (BATTERY_V_MAX - BATTERY_V_MIN)))
    remaining_wh = USABLE_BATTERY_WH * soc
    if power_w > 0.5:
        asv_state["est_runtime_min"] = round((remaining_wh / power_w) * 60.0, 1)
    else:
        asv_state["est_runtime_min"] = 999.0

    asv_state["motor_jam_alert"] = current > MOTOR_JAM_CURRENT_THRESHOLD
    low_voltage = voltage < LOW_VOLTAGE_RTH_THRESHOLD
    asv_state["rth_triggered"] = bool(low_voltage or asv_state["manual_rth"])

    if asv_state["rth_triggered"]:
        asv_state["fsm_state"] = "STATE 4: RETURN-TO-HOME (RTH)"
    elif asv_state["geofence_breach"]:
        asv_state["fsm_state"] = "STATE 4: GEOFENCE STEER-BACK"
    elif int(asv_state.get("obstacle_consec_count", 0)) >= OBSTACLE_REQUIRED_CONSECUTIVE:
        asv_state["fsm_state"] = "STATE 3: OBSTACLE AVOIDANCE"
    elif asv_state["scoop_status"] != "IDLE" or asv_state["scoop_trigger"]:
        asv_state["fsm_state"] = "STATE 3: SCOOPING WASTE"
    elif asv_state["detections"]:
        asv_state["fsm_state"] = "STATE 2: INTERCEPTING WASTE"
    elif requested_fsm_state:
        asv_state["fsm_state"] = requested_fsm_state
    else:
        asv_state["fsm_state"] = "STATE 1: WAYPOINT PATROL"

    asv_state["last_update"] = datetime.now().isoformat(timespec="seconds")


def _append_trail_point(lat: float, lon: float) -> None:
    trail = asv_state["trail"]
    if not trail or abs(trail[-1][0] - lat) > 1e-6 or abs(trail[-1][1] - lon) > 1e-6:
        trail.append([round(lat, 6), round(lon, 6)])
        if len(trail) > 250:
            del trail[: len(trail) - 250]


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


def _check_geofence(lat: float, lon: float) -> None:
    polygon = asv_state.get("geofence", [])
    inside = _point_in_polygon(lat, lon, polygon)
    asv_state["geofence_breach"] = not inside
    asv_state["steer_back_target"] = None if inside else _polygon_centroid(polygon)


def _plan_boustrophedon(boundary: List[List[float]], spacing_m: float) -> Dict[str, Any]:
    centroid = _polygon_centroid(boundary)
    lat0, lon0 = centroid[0], centroid[1]
    m_per_lat = 111320.0
    m_per_lon = 111320.0 * max(0.2, math.cos(math.radians(lat0)))

    pts_xy = [((p[1] - lon0) * m_per_lon, (p[0] - lat0) * m_per_lat) for p in boundary]

    # Align sweep direction with the polygon's longest edge to minimize turns
    best_angle = 0.0
    best_len = -1.0
    n = len(pts_xy)
    for i in range(n):
        x1, y1 = pts_xy[i]
        x2, y2 = pts_xy[(i + 1) % n]
        edge_len = math.hypot(x2 - x1, y2 - y1)
        if edge_len > best_len:
            best_len = edge_len
            best_angle = math.atan2(y2 - y1, x2 - x1)

    cos_a = math.cos(-best_angle)
    sin_a = math.sin(-best_angle)
    rot_xy = [(x * cos_a - y * sin_a, x * sin_a + y * cos_a) for x, y in pts_xy]

    min_y = min(p[1] for p in rot_xy)
    max_y = max(p[1] for p in rot_xy)

    waypoints: List[List[float]] = []
    y = min_y + spacing_m * 0.5
    row_idx = 0
    inv_cos = math.cos(best_angle)
    inv_sin = math.sin(best_angle)

    while y <= max_y - spacing_m * 0.2:
        intersections: List[float] = []
        for i in range(n):
            x1, y1 = rot_xy[i]
            x2, y2 = rot_xy[(i + 1) % n]
            if (y1 <= y < y2) or (y2 <= y < y1):
                t = (y - y1) / ((y2 - y1) or 1e-9)
                intersections.append(x1 + t * (x2 - x1))
        intersections.sort()
        for k in range(0, len(intersections) - 1, 2):
            xa, xb = intersections[k], intersections[k + 1]
            if xb - xa < 0.4:
                continue
            xs = [xa, xb] if row_idx % 2 == 0 else [xb, xa]
            for rx in xs:
                wx = rx * inv_cos - y * inv_sin
                wy = rx * inv_sin + y * inv_cos
                w_lat = round(lat0 + (wy / m_per_lat), 6)
                w_lon = round(lon0 + (wx / m_per_lon), 6)
                waypoints.append([w_lat, w_lon])
        y += spacing_m
        row_idx += 1

    if not waypoints:
        waypoints = [[round(p[0], 6), round(p[1], 6)] for p in boundary]

    total_dist_m = 0.0
    for i in range(1, len(waypoints)):
        dlat = (waypoints[i][0] - waypoints[i - 1][0]) * m_per_lat
        dlon = (waypoints[i][1] - waypoints[i - 1][1]) * m_per_lon
        total_dist_m += math.hypot(dlat, dlon)

    # Shoelace area in m^2
    area_m2 = 0.0
    for i in range(n):
        x1, y1 = pts_xy[i]
        x2, y2 = pts_xy[(i + 1) % n]
        area_m2 += x1 * y2 - x2 * y1
    area_m2 = round(abs(area_m2) * 0.5, 1)

    est_time_min = round((total_dist_m / 0.3) / 60.0, 1)
    # 12V 5000mAh = 60 Wh pack, ~30 W cruise draw
    est_wh = (est_time_min / 60.0) * 30.0
    est_battery_pct = round(min(100.0, (est_wh / 60.0) * 100.0), 1)

    return {
        "waypoints": waypoints,
        "metrics": {
            "waypoint_count": len(waypoints),
            "path_length_m": round(total_dist_m, 1),
            "area_m2": area_m2,
            "est_time_min": est_time_min,
            "est_battery_pct": est_battery_pct,
            "spacing_m": spacing_m,
        },
    }


def _public_state() -> Dict[str, Any]:
    _refresh_online_flags()
    _is_demo_sim_active()
    return dict(asv_state)


async def _online_watchdog() -> None:
    while True:
        await asyncio.sleep(0.25)
        if _refresh_online_flags():
            await manager.broadcast(_public_state())
        await manager.flush_if_due()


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


app = FastAPI(title="ASV Catamaran Ground Control Station", lifespan=lifespan)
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
        raise HTTPException(status_code=404, detail="frontend/index.html not found.")
    return HTMLResponse(FRONTEND_HTML.read_text(encoding="utf-8"))


@app.get("/api/telemetry")
async def get_telemetry() -> Dict[str, Any]:
    return _public_state()


@app.post("/api/esp32")
async def ingest_esp32(payload: Esp32Payload) -> Dict[str, Any]:
    if _is_demo_sim_active():
        snapshot = _public_state()
        return {
            "status": "paused",
            "reason": "demo_sim_active",
            "demo_sim_active": True,
            "rth_triggered": asv_state["rth_triggered"],
            "scoop_trigger": False,
            "target_waypoint": asv_state["target_waypoint"],
            "home_waypoint": asv_state["home_waypoint"],
            "state": snapshot,
        }

    asv_state["voltage"] = _apply_ema(asv_state["voltage"], payload.voltage)
    asv_state["current"] = _apply_ema(asv_state["current"], payload.current)
    asv_state["dist_left_cm"] = round(payload.dist_left_cm, 1)
    asv_state["dist_right_cm"] = round(payload.dist_right_cm, 1)
    _update_obstacle_debounce()
    asv_state["scoop_status"] = payload.scoop_status.upper()
    if asv_state["scoop_status"] != "IDLE":
        asv_state["scoop_trigger"] = False
    asv_state["last_esp32_ts"] = time.time()
    asv_state["esp32_online"] = True

    _recompute_derived_metrics()
    _append_csv_log("esp32")
    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {
        "status": "ok",
        "mode": asv_state["mode"],
        "left_pwm": asv_state["left_pwm"],
        "right_pwm": asv_state["right_pwm"],
        "scoop_trigger": asv_state["scoop_trigger"],
        "rth_command": bool(asv_state["rth_triggered"]),
        "rth_triggered": asv_state["rth_triggered"],
        "target_waypoint": asv_state.get("target_waypoint"),
        "home_waypoint": asv_state["home_waypoint"],
        "state": snapshot,
    }


@app.post("/api/phone")
async def ingest_phone(payload: PhonePayload) -> Dict[str, Any]:
    if _is_demo_sim_active():
        snapshot = _public_state()
        return {
            "status": "paused",
            "reason": "demo_sim_active",
            "demo_sim_active": True,
            "waypoints": asv_state["waypoints"],
            "active_waypoint_index": asv_state["active_waypoint_index"],
            "target_waypoint": asv_state["target_waypoint"],
            "mission_status": asv_state["mission_status"],
            "steer_back_target": asv_state["steer_back_target"],
            "state": snapshot,
        }

    lat = round(payload.lat, 6)
    lon = round(payload.lon, 6)

    if not asv_state["phone_gps_centered"]:
        asv_state["home_waypoint"] = [lat, lon]
        asv_state["geofence"] = _build_geofence(lat, lon)
        asv_state["trail"] = [[lat, lon]]
        asv_state["phone_gps_centered"] = True

    asv_state["lat"] = lat
    asv_state["lon"] = lon
    asv_state["heading_deg"] = round(payload.heading_deg % 360.0, 2)
    asv_state["speed_mps"] = round(payload.speed_mps, 2)
    asv_state["ai_fps"] = round(payload.ai_fps, 1)
    asv_state["detections"] = payload.detections
    asv_state["last_phone_ts"] = time.time()
    asv_state["phone_online"] = True

    if payload.waste_counts is not None:
        merged = _default_waste_counts()
        for k, v in payload.waste_counts.items():
            if k in merged:
                merged[k] = max(0, int(v))
        asv_state["waste_counts"] = merged
        asv_state["waste_total"] = sum(merged.values())
    elif payload.waste_total is not None:
        asv_state["waste_total"] = max(0, int(payload.waste_total))

    _append_trail_point(lat, lon)
    _check_geofence(lat, lon)
    _recompute_derived_metrics(payload.fsm_state)
    _append_csv_log("phone")

    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {
        "status": "ok",
        "waypoints": asv_state["waypoints"],
        "active_waypoint_index": asv_state["active_waypoint_index"],
        "target_waypoint": asv_state["target_waypoint"],
        "mission_status": asv_state["mission_status"],
        "steer_back_target": asv_state["steer_back_target"],
        "state": snapshot,
    }


@app.post("/api/telemetry")
async def ingest_telemetry(payload: TelemetryPayload) -> Dict[str, Any]:
    if _is_demo_sim_active():
        snapshot = _public_state()
        return {
            "status": "paused",
            "reason": "demo_sim_active",
            "demo_sim_active": True,
            "waypoints": asv_state["waypoints"],
            "active_waypoint_index": asv_state["active_waypoin  t_index"],
            "target_waypoint": asv_state["target_waypoint"],
            "mission_status": asv_state["mission_status"],
            "steer_back_target": asv_state["steer_back_target"],
            "state": snapshot,
        }

    now = time.time()
    if payload.source in ("esp32", "simulator", "sim"):
        asv_state["last_esp32_ts"] = now
        asv_state["esp32_online"] = True
    if payload.source in ("phone", "simulator", "sim"):
        asv_state["last_phone_ts"] = now
        asv_state["phone_online"] = True

    if payload.lat is not None and payload.lon is not None:
        asv_state["lat"] = round(payload.lat, 6)
        asv_state["lon"] = round(payload.lon, 6)
        _append_trail_point(asv_state["lat"], asv_state["lon"])
        _check_geofence(asv_state["lat"], asv_state["lon"])
    if payload.heading_deg is not None:
        asv_state["heading_deg"] = round(payload.heading_deg % 360.0, 2)
    if payload.speed_mps is not None:
        asv_state["speed_mps"] = round(payload.speed_mps, 2)
    if payload.voltage is not None:
        asv_state["voltage"] = _apply_ema(asv_state["voltage"], payload.voltage)
    if payload.current is not None:
        asv_state["current"] = _apply_ema(asv_state["current"], payload.current)
    if payload.dist_left_cm is not None:
        asv_state["dist_left_cm"] = round(payload.dist_left_cm, 1)
    if payload.dist_right_cm is not None:
        asv_state["dist_right_cm"] = round(payload.dist_right_cm, 1)
    if payload.dist_left_cm is not None or payload.dist_right_cm is not None:
        _update_obstacle_debounce()
    if payload.scoop_status is not None:
        asv_state["scoop_status"] = payload.scoop_status.upper()
    if payload.ai_fps is not None:
        asv_state["ai_fps"] = round(payload.ai_fps, 1)
    if payload.detections is not None:
        asv_state["detections"] = payload.detections
    if payload.waste_counts is not None:
        merged = _default_waste_counts()
        for k, v in payload.waste_counts.items():
            if k in merged:
                merged[k] = max(0, int(v))
        asv_state["waste_counts"] = merged
        asv_state["waste_total"] = sum(merged.values())
    elif payload.waste_total is not None:
        asv_state["waste_total"] = max(0, int(payload.waste_total))

    if payload.active_waypoint_index is not None:
        wps = asv_state.get("waypoints", [])
        if 0 <= payload.active_waypoint_index < len(wps):
            asv_state["active_waypoint_index"] = payload.active_waypoint_index
            asv_state["target_waypoint"] = wps[payload.active_waypoint_index]
        else:
            asv_state["active_waypoint_index"] = None
            asv_state["target_waypoint"] = None
            if wps:
                asv_state["mission_status"] = "COMPLETED"
                asv_state["manual_rth"] = True
    if payload.mission_status is not None:
        asv_state["mission_status"] = payload.mission_status.upper()
        if asv_state["mission_status"] == "COMPLETED":
            asv_state["manual_rth"] = True

    _recompute_derived_metrics(payload.fsm_state)
    _append_csv_log(payload.source)
    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {
        "status": "ok",
        "waypoints": asv_state["waypoints"],
        "active_waypoint_index": asv_state["active_waypoint_index"],
        "target_waypoint": asv_state["target_waypoint"],
        "mission_status": asv_state["mission_status"],
        "steer_back_target": asv_state["steer_back_target"],
        "state": snapshot,
    }


@app.post("/api/mission/plan")
async def plan_mission(payload: MissionPlanPayload) -> Dict[str, Any]:
    if len(payload.boundary) < 3:
        raise HTTPException(status_code=400, detail="Boundary must have at least 3 coordinate pairs.")
    geofence = [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in payload.boundary]
    plan = _plan_boustrophedon(geofence, payload.spacing_m)
    waypoints = plan["waypoints"]

    asv_state["geofence"] = geofence
    asv_state["waypoints"] = waypoints
    asv_state["active_waypoint_index"] = 0 if waypoints else None
    asv_state["target_waypoint"] = waypoints[0] if waypoints else None
    asv_state["mission_status"] = "ACTIVE" if waypoints else "IDLE"
    asv_state["mission_metrics"] = plan["metrics"]
    asv_state["manual_rth"] = False
    _check_geofence(asv_state["lat"], asv_state["lon"])
    _recompute_derived_metrics("STATE 1: WAYPOINT PATROL")
    _append_csv_log("mission_plan")

    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {
        "status": "ok",
        "geofence": geofence,
        "waypoints": waypoints,
        "active_waypoint_index": asv_state["active_waypoint_index"],
        "target_waypoint": asv_state["target_waypoint"],
        "mission_status": asv_state["mission_status"],
        "mission_metrics": plan["metrics"],
        "state": snapshot,
    }


@app.get("/api/mission")
async def get_mission() -> Dict[str, Any]:
    return {
        "status": "ok",
        "geofence": asv_state.get("geofence", []),
        "waypoints": asv_state.get("waypoints", []),
        "active_waypoint_index": asv_state.get("active_waypoint_index"),
        "target_waypoint": asv_state.get("target_waypoint"),
        "mission_status": asv_state.get("mission_status", "IDLE"),
        "mission_metrics": asv_state.get("mission_metrics"),
    }


@app.get("/api/commands")
async def get_commands() -> Dict[str, Any]:
    return {
        "status": "ok",
        "demo_sim_active": _is_demo_sim_active(),
        "rth_triggered": asv_state.get("rth_triggered", False),
        "scoop_trigger": asv_state.get("scoop_trigger", False),
        "waypoints": asv_state.get("waypoints", []),
        "active_waypoint_index": asv_state.get("active_waypoint_index"),
        "target_waypoint": asv_state.get("target_waypoint"),
        "mission_status": asv_state.get("mission_status", "IDLE"),
        "geofence_breach": asv_state.get("geofence_breach", False),
        "steer_back_target": asv_state.get("steer_back_target"),
        "home_waypoint": asv_state.get("home_waypoint"),
    }


@app.post("/api/commands")
async def handle_command(payload: CommandPayload) -> Dict[str, Any]:
    cmd = (payload.command or payload.action or "").strip().lower()
    if not cmd:
        if payload.mode:
            cmd = payload.mode.strip().lower()
        elif payload.demo_sim is not None:
            cmd = "demo_sim"
        elif payload.rth is not None:
            cmd = "rth"
        elif payload.scoop_test:
            cmd = "scoop_test"
        elif payload.waypoint is not None or (payload.lat is not None and payload.lon is not None):
            cmd = "waypoint"
        elif payload.reset:
            cmd = "reset"

    if cmd == "manual" or (payload.mode and payload.mode.upper() == "MANUAL"):
        l_pwm = max(-255, min(255, int(payload.left_pwm or 0)))
        r_pwm = max(-255, min(255, int(payload.right_pwm or 0)))
        asv_state["mode"] = "MANUAL"
        asv_state["left_pwm"] = l_pwm
        asv_state["right_pwm"] = r_pwm
        _recompute_derived_metrics(requested_fsm_state="MANUAL OVERRIDE")
        asv_state["fsm_state"] = "MANUAL OVERRIDE"
    elif cmd == "auto" or (payload.mode and payload.mode.upper() == "AUTO"):
        asv_state["mode"] = "AUTO"
        asv_state["left_pwm"] = 0
        asv_state["right_pwm"] = 0
        _recompute_derived_metrics(requested_fsm_state="STATE 1: WAYPOINT PATROL")
    elif cmd == "demo_sim":
        active = bool(payload.demo_sim) if payload.demo_sim is not None else bool(payload.value)
        asv_state["demo_sim_active"] = active
        asv_state["demo_sim_last_ts"] = time.time() if active else 0.0
    elif cmd == "rth":
        if payload.rth is not None:
            asv_state["manual_rth"] = bool(payload.rth)
        elif isinstance(payload.value, bool):
            asv_state["manual_rth"] = payload.value
        else:
            asv_state["manual_rth"] = True
        asv_state["mode"] = "AUTO"
        asv_state["left_pwm"] = 0
        asv_state["right_pwm"] = 0
        _recompute_derived_metrics(
            requested_fsm_state="STATE 1: WAYPOINT PATROL" if not asv_state["manual_rth"] else None
        )
        if asv_state["manual_rth"]:
            asv_state["rth_triggered"] = True
            asv_state["fsm_state"] = "STATE 4: RETURN-TO-HOME (RTH)"
    elif cmd == "scoop_test":
        asv_state["scoop_trigger"] = True
        asv_state["scoop_status"] = "SCOOPING (TEST)"
        _recompute_derived_metrics()
    elif cmd == "waypoint":
        if payload.waypoint is not None and len(payload.waypoint) == 2:
            asv_state["target_waypoint"] = [round(float(payload.waypoint[0]), 6), round(float(payload.waypoint[1]), 6)]
        elif payload.lat is not None and payload.lon is not None:
            asv_state["target_waypoint"] = [round(float(payload.lat), 6), round(float(payload.lon), 6)]
        else:
            asv_state["target_waypoint"] = None
        _recompute_derived_metrics()
    elif cmd == "reset":
        global _sim_step_counter
        _sim_step_counter = 0
        fresh = _create_initial_state()
        asv_state.clear()
        asv_state.update(fresh)
    else:
        raise HTTPException(
            status_code=400,
            detail="Unsupported command. Expected one of: rth, scoop_test, waypoint, reset.",
        )

    _append_csv_log(f"cmd:{cmd}")
    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {"status": "ok", "command": cmd, "state": snapshot}


@app.post("/api/simulate")
async def simulate_step() -> Dict[str, Any]:
    global _sim_step_counter
    _sim_step_counter += 1

    now = time.time()
    asv_state["demo_sim_active"] = True
    asv_state["demo_sim_last_ts"] = now
    asv_state["last_esp32_ts"] = now
    asv_state["last_phone_ts"] = now
    asv_state["esp32_online"] = True
    asv_state["phone_online"] = True

    lat = float(asv_state["lat"])
    lon = float(asv_state["lon"])
    heading = float(asv_state["heading_deg"])

    target = asv_state["home_waypoint"] if asv_state["rth_triggered"] else asv_state["target_waypoint"]
    if target is None and asv_state["waypoints"] and not asv_state["rth_triggered"]:
        idx = asv_state["active_waypoint_index"] or 0
        if idx < len(asv_state["waypoints"]):
            target = asv_state["waypoints"][idx]
            asv_state["target_waypoint"] = target

    if target is not None:
        dlat = target[0] - lat
        dlon = target[1] - lon
        dist_m = math.hypot(dlat * 111320.0, dlon * 111320.0 * math.cos(math.radians(lat)))
        if dist_m < 2.0 and not asv_state["rth_triggered"] and asv_state["waypoints"]:
            next_idx = (asv_state["active_waypoint_index"] or 0) + 1
            if next_idx < len(asv_state["waypoints"]):
                asv_state["active_waypoint_index"] = next_idx
                asv_state["target_waypoint"] = asv_state["waypoints"][next_idx]
            else:
                asv_state["active_waypoint_index"] = None
                asv_state["target_waypoint"] = None
                asv_state["mission_status"] = "COMPLETED"
                asv_state["manual_rth"] = True
        heading = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
        speed = 0.75
    else:
        heading = (heading + random.uniform(-12.0, 12.0)) % 360.0
        speed = 0.55

    step_m = speed * 0.8
    rad = math.radians(heading)
    new_lat = lat + (step_m * math.cos(rad)) / 111320.0
    new_lon = lon + (step_m * math.sin(rad)) / (111320.0 * max(0.2, math.cos(math.radians(lat))))

    asv_state["lat"] = round(new_lat, 6)
    asv_state["lon"] = round(new_lon, 6)
    asv_state["heading_deg"] = round(heading, 2)
    asv_state["speed_mps"] = round(speed, 2)
    asv_state["voltage"] = round(max(10.6, float(asv_state["voltage"]) - 0.004), 2)
    asv_state["current"] = round(1.8 + speed * 2.2 + random.uniform(-0.15, 0.2), 2)
    asv_state["dist_left_cm"] = round(random.uniform(90.0, 220.0), 1)
    asv_state["dist_right_cm"] = round(random.uniform(90.0, 220.0), 1)
    _update_obstacle_debounce()
    asv_state["ai_fps"] = round(random.uniform(14.0, 21.0), 1)

    if random.random() < 0.22:
        cls_name = random.choice(WASTE_CLASSES)
        asv_state["detections"] = [{"class": cls_name, "conf": round(random.uniform(0.76, 0.96), 2)}]
        asv_state["waste_counts"][cls_name] += 1
        asv_state["waste_total"] = sum(asv_state["waste_counts"].values())
    else:
        asv_state["detections"] = []

    if asv_state["scoop_trigger"]:
        asv_state["scoop_status"] = "SCOOPING"
        asv_state["scoop_trigger"] = False
    else:
        asv_state["scoop_status"] = "IDLE"

    _append_trail_point(asv_state["lat"], asv_state["lon"])
    _check_geofence(asv_state["lat"], asv_state["lon"])
    _recompute_derived_metrics()
    _append_csv_log("simulate")

    snapshot = _public_state()
    await manager.broadcast(snapshot)
    return {"status": "ok", "state": snapshot}


@app.get("/api/download-log")
async def download_log() -> FileResponse:
    _ensure_csv_header()
    return FileResponse(
        path=LOG_FILE,
        filename="asv_telemetry_log.csv",
        media_type="text/csv",
    )


@app.get("/api/video_proxy")
async def video_proxy(url: str = "http://10.86.17.187:8080/video"):
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "ASV-GroundStation/1.0"})
        upstream = urllib.request.urlopen(req, timeout=3.0)
    except Exception as exc:
        return JSONResponse(
            status_code=502,
            content={"status": "error", "detail": f"Upstream MJPEG stream unreachable: {exc}"},
        )

    content_type = upstream.headers.get("Content-Type", "multipart/x-mixed-replace; boundary=frame")

    def _stream_chunks():
        try:
            while True:
                chunk = upstream.read(8192)
                if not chunk:
                    break
                yield chunk
        finally:
            try:
                upstream.close()
            except Exception:
                pass

    return StreamingResponse(_stream_chunks(), media_type=content_type)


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
    uvicorn.run(app, host="0.0.0.0", port=8000)
