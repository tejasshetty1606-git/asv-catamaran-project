import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse
from pydantic import BaseModel, Field

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_HTML = BASE_DIR / "frontend" / "index.html"
ONLINE_TIMEOUT_SEC = 5.0

state: Dict[str, Any] = {
    "estop": False,
    "direction": "STOP",
    "left_pwm": 0,
    "right_pwm": 0,
    "conveyor_cmd": "STOP",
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
}


class CommandPayload(BaseModel):
    direction: Optional[str] = None
    left_pwm: Optional[int] = None
    right_pwm: Optional[int] = None
    conveyor_cmd: Optional[str] = None
    estop: Optional[bool] = None
    toggle_estop: Optional[bool] = None


class YoloPayload(BaseModel):
    waste_detected: bool = False
    latest_class: str = "None"
    confidence: float = 0.0
    ai_fps: float = 0.0
    detections: List[Dict[str, Any]] = Field(default_factory=list)
    waste_counts: Optional[Dict[str, int]] = None


class Esp32Payload(BaseModel):
    actual_left_pwm: int = 0
    actual_right_pwm: int = 0
    conveyor_state: str = "STOP"
    status_msg: str = "OK"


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
app = FastAPI(title="ASV Manual Control v3", version="3.0.0")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


def _log_event(msg: str) -> None:
    ts = datetime.now().strftime("%H:%M:%S")
    state["event_log"].insert(0, f"[{ts}] {msg}")
    state["event_log"] = state["event_log"][:30]


def _public_state() -> Dict[str, Any]:
    now = time.time()
    out = dict(state)
    out["esp32_online"] = (now - state["last_esp32_ts"]) <= ONLINE_TIMEOUT_SEC
    out["yolo_online"] = (now - state["last_yolo_ts"]) <= ONLINE_TIMEOUT_SEC
    return out


@app.get("/", response_class=HTMLResponse)
async def serve_index() -> HTMLResponse:
    if not FRONTEND_HTML.exists():
        raise HTTPException(status_code=404, detail="frontend/index.html not found")
    return HTMLResponse(content=FRONTEND_HTML.read_text(encoding="utf-8"))


@app.get("/api/commands")
async def get_commands() -> Dict[str, Any]:
    estop = bool(state["estop"])
    return {
        "status": "ok",
        "estop": estop,
        "direction": state["direction"],
        "left_pwm": 0 if estop else int(state["left_pwm"]),
        "right_pwm": 0 if estop else int(state["right_pwm"]),
        "conveyor_cmd": "STOP" if estop else state["conveyor_cmd"],
        "waste_alert": bool(state["yolo"]["waste_detected"]),
        "detected_class": state["yolo"]["latest_class"],
    }


@app.post("/api/commands")
async def post_commands(payload: CommandPayload) -> Dict[str, Any]:
    if payload.toggle_estop:
        state["estop"] = not state["estop"]
    elif payload.estop is not None:
        state["estop"] = bool(payload.estop)

    if state["estop"]:
        state["left_pwm"] = 0
        state["right_pwm"] = 0
        state["conveyor_cmd"] = "STOP"
        state["direction"] = "ESTOP"
        _log_event("CMD -> ESTOP ENGAGED (0, 0, STOP)")
    else:
        if payload.toggle_estop or payload.estop is False:
            state["direction"] = "STOP"
            _log_event("CMD -> ESTOP RELEASED")
        if payload.direction is not None:
            d = payload.direction.strip().upper()
            state["direction"] = d
            if d == "FRONT":
                state["left_pwm"], state["right_pwm"] = 180, 180
            elif d == "BACK":
                state["left_pwm"], state["right_pwm"] = -180, -180
            elif d == "LEFT":
                state["left_pwm"], state["right_pwm"] = -160, 160
            elif d == "RIGHT":
                state["left_pwm"], state["right_pwm"] = 160, -160
            else:
                state["left_pwm"], state["right_pwm"] = 0, 0
            _log_event(f"CMD -> {d} (L:{state['left_pwm']}, R:{state['right_pwm']})")
        if payload.left_pwm is not None:
            state["left_pwm"] = max(-255, min(255, int(payload.left_pwm)))
        if payload.right_pwm is not None:
            state["right_pwm"] = max(-255, min(255, int(payload.right_pwm)))
        if payload.conveyor_cmd is not None:
            c = payload.conveyor_cmd.strip().upper()
            if c in ("COLLECT", "STOP", "REVERSE"):
                state["conveyor_cmd"] = c
                _log_event(f"CMD -> Conveyor: {c}")

    snap = _public_state()
    await manager.broadcast(snap)
    return {"status": "ok", "state": snap}


@app.post("/api/phone")
@app.post("/api/yolo")
async def ingest_yolo(payload: YoloPayload) -> Dict[str, Any]:
    now = time.time()
    state["last_yolo_ts"] = now
    state["yolo"] = {
        "waste_detected": bool(payload.waste_detected),
        "latest_class": payload.latest_class,
        "confidence": round(float(payload.confidence), 3),
        "ai_fps": round(float(payload.ai_fps), 1),
        "detections": payload.detections,
        "last_seen": datetime.now().strftime("%H:%M:%S"),
    }
    if payload.waste_detected:
        _log_event(f"YOLO -> {payload.latest_class} ({round(payload.confidence * 100)}%)")

    snap = _public_state()
    await manager.broadcast(snap)
    return {"status": "ok"}


@app.post("/api/esp32")
async def ingest_esp32(payload: Esp32Payload) -> Dict[str, Any]:
    state["last_esp32_ts"] = time.time()
    prev_ack = state["esp_ack"]
    new_ack = {
        "direction": state["direction"],
        "left_pwm": int(payload.actual_left_pwm),
        "right_pwm": int(payload.actual_right_pwm),
        "conveyor_state": payload.conveyor_state,
        "status_msg": payload.status_msg,
    }
    state["esp_ack"] = new_ack
    if new_ack != prev_ack or "Waste alert" in payload.status_msg:
        _log_event(
            f"ESP32 -> L:{payload.actual_left_pwm} R:{payload.actual_right_pwm} "
            f"Conv:{payload.conveyor_state} ({payload.status_msg})"
        )

    snap = _public_state()
    await manager.broadcast(snap)
    estop = bool(state["estop"])
    return {
        "status": "ok",
        "estop": estop,
        "direction": state["direction"],
        "left_pwm": 0 if estop else int(state["left_pwm"]),
        "right_pwm": 0 if estop else int(state["right_pwm"]),
        "conveyor_cmd": "STOP" if estop else state["conveyor_cmd"],
        "waste_alert": bool(state["yolo"]["waste_detected"]),
        "detected_class": state["yolo"]["latest_class"],
    }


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
