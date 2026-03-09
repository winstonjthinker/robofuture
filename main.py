"""
ROBOSORT-6 | FastAPI Backend
============================
Handles:
  - WebSocket real-time comms with 3D frontend
  - Grasp primitive database (CRUD)
  - Analytical IK solver
  - Trial logging and statistics
  - Pick-and-place command sequencing

Run:  uvicorn main:app --reload --port 8000
Docs: http://localhost:8000/docs
"""

from __future__ import annotations
import math
import json
import time
import uuid
from typing import Optional
from datetime import datetime
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

# ═══════════════════════════════════════════════
#  APP SETUP
# ═══════════════════════════════════════════════
app = FastAPI(
    title="ROBOSORT-6 Backend",
    description="6-DOF Robotic Arm Simulation API for Mineral Ore Sorting",
    version="2.4.1"
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# ═══════════════════════════════════════════════
#  CONSTANTS
# ═══════════════════════════════════════════════
BASE_H = 0.40
L1     = 1.10   # lower arm
L2     = 0.95   # upper arm
L3     = 0.55   # forearm

JOINT_LIMITS = [
    (-math.pi,    math.pi  ),
    (-math.pi/2,  math.pi/2),
    (-2.5,        0.3      ),
    (-math.pi,    math.pi  ),
    (-math.pi/2,  math.pi/2),
    (-math.pi,    math.pi  ),
]

ORE_TYPES = ["GOLD ORE", "BASE METAL", "WASTE ROCK"]

# ═══════════════════════════════════════════════
#  IN-MEMORY STATE
# ═══════════════════════════════════════════════
class AppState:
    connected_clients: list[WebSocket] = []
    latest_telemetry: dict = {}
    trial_log: list[dict] = []
    total_trials: int = 0
    total_successes: int = 0

state = AppState()

# ═══════════════════════════════════════════════
#  GRASP DATABASE (50 primitives)
# ═══════════════════════════════════════════════

def _gen_grasp_db() -> list[dict]:
    """Generate 50 simulated grasp primitives for different ore geometries."""
    import random
    random.seed(42)
    db = []
    shapes = ["SPHERICAL", "CUBIC", "IRREGULAR", "FLAT", "ELONGATED"]
    sizes  = ["SMALL", "MEDIUM", "LARGE"]
    for i in range(1, 51):
        otype = random.choice(ORE_TYPES)
        shape = random.choice(shapes)
        size  = random.choice(sizes)
        # Simulated optimal joint angles (radians) for this geometry
        j = [round(random.uniform(*JOINT_LIMITS[k]), 4) for k in range(6)]
        # Force vectors at each finger tip (N)
        forces = [round(random.uniform(2.0, 18.0), 2) for _ in range(2)]
        db.append({
            "id": i,
            "ore_type":      otype,
            "shape":         shape,
            "size":          size,
            "joint_angles":  j,
            "force_vectors": forces,
            "success_rate":  round(random.uniform(0.72, 0.99), 3),
            "avg_duration_s": round(random.uniform(3.2, 9.8), 2),
            "notes":         f"Optimal grasp for {size.lower()} {shape.lower()} {otype.lower()}",
        })
    return db

GRASP_DB: list[dict] = _gen_grasp_db()

# ═══════════════════════════════════════════════
#  MODELS
# ═══════════════════════════════════════════════
class IKRequest(BaseModel):
    target_x: float = Field(..., description="World X of target")
    target_y: float = Field(..., description="World Y of target")
    target_z: float = Field(..., description="World Z of target")
    gripper:  float = Field(1.0, ge=0.0, le=1.0, description="0=closed, 1=open")

class JointCommand(BaseModel):
    joints: list[float] = Field(..., min_items=6, max_items=6)
    gripper: float = Field(1.0, ge=0.0, le=1.0)

class PickAndPlaceRequest(BaseModel):
    ore_x: float
    ore_y: float
    ore_z: float
    bin_x: float
    bin_y: float
    bin_z: float
    ore_type: Optional[str] = "UNKNOWN"

class GraspCreate(BaseModel):
    ore_type: str
    shape: str
    size: str
    joint_angles: list[float] = Field(..., min_items=6, max_items=6)
    force_vectors: list[float] = Field(..., min_items=2, max_items=2)
    notes: Optional[str] = ""

# ═══════════════════════════════════════════════
#  IK SOLVER (analytical 3-joint + base)
# ═══════════════════════════════════════════════
def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))

def solve_ik(tx: float, ty: float, tz: float) -> list[float]:
    """
    Analytical IK for 3-joint planar arm + base rotation.
    Returns 6 joint angles [j1..j6] in radians.
    """
    # J1: base swivel
    j1 = math.atan2(tx, tz)

    # Planar components
    r  = math.sqrt(tx*tx + tz*tz)
    hy = ty - BASE_H

    dist  = math.sqrt(r*r + hy*hy)
    max_d = (L1 + L2) * 0.97
    d     = min(dist, max_d)

    cos_j3 = (d*d - L1*L1 - L2*L2) / (2 * L1 * L2)
    j3     = -math.acos(clamp(cos_j3, -1.0, 1.0))   # elbow-down config

    alpha  = math.atan2(hy, r)
    beta   = math.atan2(L2 * math.sin(-j3), L1 + L2 * math.cos(-j3))
    j2     = alpha - beta

    # Keep tool perpendicular to ground
    j5 = clamp(-(j2 + j3) - math.pi/2, *JOINT_LIMITS[4])

    return [
        clamp(j1,  *JOINT_LIMITS[0]),
        clamp(j2,  *JOINT_LIMITS[1]),
        clamp(j3,  *JOINT_LIMITS[2]),
        0.0,           # forearm roll – neutral
        j5,
        0.0,           # tool roll – neutral
    ]

# ═══════════════════════════════════════════════
#  PICK-AND-PLACE SEQUENCE GENERATOR
# ═══════════════════════════════════════════════
def generate_pick_sequence(ore: dict, bin_pos: dict) -> list[dict]:
    """
    Generate a sequence of waypoints for a full pick-and-place operation.
    Each step has: { phase, joints, gripper, description }
    """
    LIFT_Y = 1.6
    ox, oy, oz = ore["x"], ore["y"], ore["z"]
    bx, by, bz = bin_pos["x"], bin_pos["y"] + 0.45, bin_pos["z"]

    seq = []

    # Step 1: Approach above ore
    j = solve_ik(ox, LIFT_Y, oz)
    seq.append({"phase":"APPROACH",  "joints":j, "gripper":1.0, "desc":f"Moving above ore @ ({ox:.2f},{oy:.2f},{oz:.2f})"})

    # Step 2: Descend to grasp position
    j = solve_ik(ox, oy + 0.09, oz)
    seq.append({"phase":"DESCEND",   "joints":j, "gripper":1.0, "desc":"Descending to grasp height"})

    # Step 3: Close gripper
    j = solve_ik(ox, oy + 0.09, oz)
    seq.append({"phase":"GRASP",     "joints":j, "gripper":0.0, "desc":"Closing gripper — grasping ore"})

    # Step 4: Lift
    j = solve_ik(ox, LIFT_Y, oz)
    seq.append({"phase":"LIFT",      "joints":j, "gripper":0.0, "desc":"Lifting ore to safe transit height"})

    # Step 5: Transit to bin
    j = solve_ik(bx, by, bz)
    seq.append({"phase":"TRANSIT",   "joints":j, "gripper":0.0, "desc":f"Transiting to bin @ ({bx:.2f},{by:.2f},{bz:.2f})"})

    # Step 6: Deposit
    j = solve_ik(bx, by, bz)
    seq.append({"phase":"DEPOSIT",   "joints":j, "gripper":1.0, "desc":"Opening gripper — depositing ore"})

    # Step 7: Return home
    seq.append({"phase":"RETURN",    "joints":[0,-0.5,-0.9,0,0.5,0], "gripper":1.0, "desc":"Returning to home position"})

    return seq

# ═══════════════════════════════════════════════
#  ROUTES — SYSTEM
# ═══════════════════════════════════════════════
@app.get("/", tags=["system"])
def root():
    return {
        "system": "ROBOSORT-6",
        "version": "2.4.1",
        "status": "OPERATIONAL",
        "clients_connected": len(state.connected_clients),
        "total_trials": state.total_trials,
        "total_successes": state.total_successes,
        "grasp_db_size": len(GRASP_DB),
    }

@app.get("/health", tags=["system"])
def health():
    return {"status": "ok", "timestamp": datetime.utcnow().isoformat()}

@app.get("/stats", tags=["system"])
def stats():
    sr = (state.total_successes / state.total_trials * 100) if state.total_trials else 0
    return {
        "total_trials":    state.total_trials,
        "total_successes": state.total_successes,
        "success_rate":    round(sr, 2),
        "clients_online":  len(state.connected_clients),
        "latest_telemetry": state.latest_telemetry,
        "recent_trials":   state.trial_log[-10:],
    }

# ═══════════════════════════════════════════════
#  ROUTES — IK
# ═══════════════════════════════════════════════
@app.post("/ik/solve", tags=["kinematics"])
def ik_solve(req: IKRequest):
    """Compute inverse kinematics for a target world position."""
    joints = solve_ik(req.target_x, req.target_y, req.target_z)
    return {
        "joints":  joints,
        "gripper": req.gripper,
        "target":  {"x": req.target_x, "y": req.target_y, "z": req.target_z},
        "joint_degrees": [round(math.degrees(j), 2) for j in joints],
    }

@app.post("/ik/pick-sequence", tags=["kinematics"])
def pick_sequence(req: PickAndPlaceRequest):
    """Generate a full pick-and-place waypoint sequence."""
    ore_pos = {"x": req.ore_x, "y": req.ore_y, "z": req.ore_z}
    bin_pos = {"x": req.bin_x, "y": req.bin_y, "z": req.bin_z}
    seq = generate_pick_sequence(ore_pos, bin_pos)
    state.total_trials += 1
    trial = {
        "id": str(uuid.uuid4())[:8],
        "timestamp": datetime.utcnow().isoformat(),
        "ore_type": req.ore_type,
        "ore_pos": ore_pos,
        "bin_pos": bin_pos,
        "steps": len(seq),
        "status": "PLANNED",
    }
    state.trial_log.append(trial)
    return {"trial_id": trial["id"], "ore_type": req.ore_type, "sequence": seq}

# ═══════════════════════════════════════════════
#  ROUTES — GRASP DATABASE
# ═══════════════════════════════════════════════
@app.get("/grasps", tags=["grasp-db"])
def list_grasps(
    ore_type: Optional[str] = None,
    shape:    Optional[str] = None,
    size:     Optional[str] = None,
    min_success: float = 0.0,
):
    """List all grasp primitives with optional filters."""
    result = GRASP_DB
    if ore_type:     result = [g for g in result if g["ore_type"]  == ore_type.upper()]
    if shape:        result = [g for g in result if g["shape"]     == shape.upper()]
    if size:         result = [g for g in result if g["size"]      == size.upper()]
    if min_success:  result = [g for g in result if g["success_rate"] >= min_success]
    return {"count": len(result), "grasps": result}

@app.get("/grasps/{grasp_id}", tags=["grasp-db"])
def get_grasp(grasp_id: int):
    """Retrieve a single grasp primitive by ID."""
    g = next((x for x in GRASP_DB if x["id"] == grasp_id), None)
    if not g:
        raise HTTPException(404, detail=f"Grasp ID {grasp_id} not found")
    return g

@app.post("/grasps", tags=["grasp-db"])
def create_grasp(body: GraspCreate):
    """Add a new grasp primitive to the database."""
    new_id = max(g["id"] for g in GRASP_DB) + 1
    new_grasp = {
        "id": new_id,
        "ore_type":      body.ore_type.upper(),
        "shape":         body.shape.upper(),
        "size":          body.size.upper(),
        "joint_angles":  body.joint_angles,
        "force_vectors": body.force_vectors,
        "success_rate":  0.0,
        "avg_duration_s": 0.0,
        "notes":         body.notes,
    }
    GRASP_DB.append(new_grasp)
    return {"message": "Grasp created", "grasp": new_grasp}

@app.delete("/grasps/{grasp_id}", tags=["grasp-db"])
def delete_grasp(grasp_id: int):
    """Remove a grasp primitive from the database."""
    global GRASP_DB
    before = len(GRASP_DB)
    GRASP_DB = [g for g in GRASP_DB if g["id"] != grasp_id]
    if len(GRASP_DB) == before:
        raise HTTPException(404, detail=f"Grasp ID {grasp_id} not found")
    return {"message": f"Grasp {grasp_id} deleted"}

@app.get("/grasps/query/best", tags=["grasp-db"])
def best_grasp(ore_type: str, shape: str = "IRREGULAR"):
    """Find the highest-success-rate grasp for a given ore type and shape."""
    candidates = [g for g in GRASP_DB
                  if g["ore_type"] == ore_type.upper() and g["shape"] == shape.upper()]
    if not candidates:
        # Fall back to type-only match
        candidates = [g for g in GRASP_DB if g["ore_type"] == ore_type.upper()]
    if not candidates:
        raise HTTPException(404, detail="No matching grasp primitives found")
    best = max(candidates, key=lambda g: g["success_rate"])
    return {"best_grasp": best, "candidates_evaluated": len(candidates)}

# ═══════════════════════════════════════════════
#  ROUTES — JOINT CONTROL
# ═══════════════════════════════════════════════
@app.post("/control/joint-command", tags=["control"])
async def send_joint_command(cmd: JointCommand):
    """Broadcast a joint angle command to all connected WebSocket clients."""
    payload = json.dumps({"type": "ik_command", "joints": cmd.joints, "gripper": cmd.gripper})
    dead = []
    for ws in state.connected_clients:
        try:
            await ws.send_text(payload)
        except Exception:
            dead.append(ws)
    for ws in dead:
        state.connected_clients.remove(ws)
    return {"broadcasted_to": len(state.connected_clients), "joints": cmd.joints}

@app.post("/control/auto-sort", tags=["control"])
async def trigger_auto_sort():
    """Tell all connected frontends to enter AUTO-SORT mode."""
    payload = json.dumps({"type": "set_mode", "mode": "AUTO"})
    for ws in state.connected_clients:
        try:
            await ws.send_text(payload)
        except Exception:
            pass
    return {"message": "AUTO-SORT mode broadcast sent"}

# ═══════════════════════════════════════════════
#  WEBSOCKET ENDPOINT
# ═══════════════════════════════════════════════
@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws.accept()
    state.connected_clients.append(ws)
    client_id = str(uuid.uuid4())[:8]
    print(f"[WS] Client {client_id} connected  (total: {len(state.connected_clients)})")

    try:
        while True:
            raw = await ws.receive_text()
            try:
                data = json.loads(raw)
            except json.JSONDecodeError:
                continue

            msg_type = data.get("type")

            # ── Telemetry from frontend ──
            if msg_type == "telemetry":
                state.latest_telemetry = {
                    **data,
                    "received_at": datetime.utcnow().isoformat(),
                    "client_id": client_id,
                }
                # Log trial if status changed to DEPOSIT
                if data.get("autoPhase") == "DEPOSIT":
                    state.total_trials   = data.get("trials", state.total_trials)
                    state.total_successes = data.get("successes", state.total_successes)

            # ── IK request via WebSocket ──
            elif msg_type == "ik_request":
                joints = solve_ik(data["x"], data["y"], data["z"])
                await ws.send_text(json.dumps({
                    "type": "ik_command",
                    "joints": joints,
                    "gripper": data.get("gripper", 1.0),
                }))

            # ── Pick sequence request ──
            elif msg_type == "pick_request":
                seq = generate_pick_sequence(
                    {"x": data["ore_x"], "y": data["ore_y"], "z": data["ore_z"]},
                    {"x": data["bin_x"], "y": data["bin_y"], "z": data["bin_z"]},
                )
                await ws.send_text(json.dumps({"type": "pick_sequence", "sequence": seq}))

            # ── Grasp query ──
            elif msg_type == "grasp_query":
                ore_type = data.get("ore_type", "GOLD ORE").upper()
                candidates = [g for g in GRASP_DB if g["ore_type"] == ore_type]
                best = max(candidates, key=lambda g: g["success_rate"]) if candidates else None
                await ws.send_text(json.dumps({
                    "type": "grasp_response",
                    "best": best,
                    "count": len(candidates),
                }))

            # ── Ping ──
            elif msg_type == "ping":
                await ws.send_text(json.dumps({"type": "pong", "ts": time.time()}))

    except WebSocketDisconnect:
        pass
    finally:
        if ws in state.connected_clients:
            state.connected_clients.remove(ws)
        print(f"[WS] Client {client_id} disconnected (total: {len(state.connected_clients)})")

# ═══════════════════════════════════════════════
#  TRIAL ROUTES
# ═══════════════════════════════════════════════
@app.get("/trials", tags=["trials"])
def get_trials(limit: int = 50):
    return {
        "total": len(state.trial_log),
        "success_rate": round(state.total_successes / max(state.total_trials, 1) * 100, 2),
        "trials": state.trial_log[-limit:]
    }

@app.delete("/trials", tags=["trials"])
def clear_trials():
    state.trial_log.clear()
    state.total_trials = 0
    state.total_successes = 0
    return {"message": "Trial log cleared"}

# ═══════════════════════════════════════════════
#  STARTUP
# ═══════════════════════════════════════════════
@app.on_event("startup")
async def startup():
    print("=" * 55)
    print("  ROBOSORT-6 Backend  v2.4.1")
    print("  6-DOF Ore Sorting Simulation API")
    print("=" * 55)
    print(f"  Grasp DB:   {len(GRASP_DB)} primitives loaded")
    print(f"  IK Solver:  Analytical 3-joint + base")
    print(f"  Docs:       http://localhost:8003/docs")
    print(f"  WS:         ws://localhost:8003/ws")
    print("=" * 55)
