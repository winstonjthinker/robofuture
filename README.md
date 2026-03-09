# ROBOSORT-6 | 6-DOF Ore Sorting Simulation System

**DYANDA LEON N R227629B | NYOWANI SHEUNOPA H R227631K | MAMBONGO WINSTON J R216110K**

---

## Architecture Overview

```
┌──────────────────────────────────────────────────────────┐
│                    BROWSER FRONTEND                       │
│  robosort_frontend.html                                   │
│                                                           │
│  ┌─────────────┐  ┌──────────────┐  ┌────────────────┐   │
│  │  Three.js   │  │  HUD Overlay │  │  Game Controls │   │
│  │  3D Viewer  │  │  (HTML/CSS)  │  │  (Keyboard)    │   │
│  │  6-DOF Arm  │  │  Telemetry   │  │  Q/A..Y/H Jnts │   │
│  └──────┬──────┘  └──────┬───────┘  └───────┬────────┘   │
│         └────────────────┼──────────────────┘             │
│                          │ WebSocket (JSON)                │
└──────────────────────────┼───────────────────────────────┘
                           │ ws://localhost:8000/ws
┌──────────────────────────┼───────────────────────────────┐
│                   FASTAPI BACKEND                         │
│  main.py                 │                               │
│                          ▼                               │
│  ┌────────────┐  ┌───────────────┐  ┌─────────────────┐  │
│  │ IK Solver  │  │  Grasp DB     │  │  Trial Logger   │  │
│  │ Analytical │  │  50 Primitives│  │  Statistics     │  │
│  │ 3-Joint    │  │  CRUD API     │  │  REST Endpoints │  │
│  └────────────┘  └───────────────┘  └─────────────────┘  │
│                                                           │
│  REST Endpoints:                                          │
│  GET  /              System status                        │
│  POST /ik/solve      Compute IK for target position       │
│  POST /ik/pick-sequence  Full pick-and-place waypoints    │
│  GET  /grasps        List grasp primitives                │
│  POST /grasps        Create new grasp                     │
│  GET  /grasps/query/best  Best grasp for ore type        │
│  GET  /stats         Mission statistics                   │
│  GET  /trials        Trial history                        │
│  WS   /ws            Real-time WebSocket channel          │
└──────────────────────────────────────────────────────────┘
```

---

## Quick Start

### 1. Backend (Python / FastAPI)
```bash
pip install -r requirements.txt
uvicorn main:app --reload --port 8000
```
→ API docs: http://localhost:8000/docs  
→ WebSocket: ws://localhost:8000/ws

### 2. Frontend
Open `robosort_frontend.html` in any modern browser.  
(Chrome / Firefox / Edge — requires WebGL support)

The frontend works **standalone** (no backend required).  
When the backend is running, the WS indicator in the HUD turns **green**.

---

## Frontend Controls

| Key | Action |
|-----|--------|
| `Q` / `A` | Joint 1 (base swivel) +/- |
| `W` / `S` | Joint 2 (shoulder pitch) +/- |
| `E` / `D` | Joint 3 (elbow) +/- |
| `R` / `F` | Joint 4 (forearm roll) +/- |
| `T` / `G` | Joint 5 (wrist pitch) +/- |
| `Y` / `H` | Joint 6 (tool roll) +/- |
| `O` | Open gripper |
| `C` | Close gripper |
| `TAB` | Cycle target ore |
| `SPACE` | Toggle AUTO-SORT mode |
| `1` / `2` / `3` | Select target bin |
| Mouse drag | Orbit camera |
| Scroll | Zoom |

---

## WebSocket Message Protocol

### Frontend → Backend (telemetry)
```json
{
  "type": "telemetry",
  "joints": [j1, j2, j3, j4, j5, j6],
  "gripper": 0.0,
  "ee": {"x": 1.5, "y": 0.4, "z": 0.3},
  "mode": "AUTO",
  "autoPhase": "GRASP",
  "trials": 5,
  "successes": 4,
  "sortedCount": 4
}
```

### Backend → Frontend (IK command)
```json
{
  "type": "ik_command",
  "joints": [0.52, -0.38, -1.2, 0.0, 0.58, 0.0],
  "gripper": 0.0
}
```

### Frontend → Backend (IK request)
```json
{ "type": "ik_request", "x": 1.6, "y": 0.42, "z": 0.5, "gripper": 1.0 }
```

---

## Grasp Database Schema
Each of the 50 primitives contains:
- `ore_type`: GOLD ORE | BASE METAL | WASTE ROCK
- `shape`: SPHERICAL | CUBIC | IRREGULAR | FLAT | ELONGATED
- `size`: SMALL | MEDIUM | LARGE
- `joint_angles`: [j1..j6] in radians
- `force_vectors`: [F_left, F_right] in Newtons
- `success_rate`: 0.0–1.0
- `avg_duration_s`: seconds for pick operation

---

## Project Stack
- **Frontend**: HTML5 + Three.js r128 + WebGL + CSS3
- **Backend**: Python 3.11+ / FastAPI / Uvicorn
- **Physics** (future): CoppeliaSim via ZeroMQ Remote API
- **IK**: Analytical 3-joint planar + base rotation
- **Protocol**: WebSocket (JSON) + REST API
