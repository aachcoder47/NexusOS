"""
nexus-ops FastAPI Service & C-ABI ctypes Bridge.

Consumes telemetry from nexus-edge (via C-ABI or HTTP), runs read-only
Shadow Mode forensic log analysis, executes 10-30s deadlock prediction +
automatic recovery, and exposes escalation incident reports.
"""

from __future__ import annotations

import ctypes
from pathlib import Path
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field

from src.agent.deadlock_predictor import AgentSnapshot, DeadlockPredictorEngine
from src.agent.shadow_mode import ShadowModeAnalyzer


# ---------------------------------------------------------------------------
# C-ABI ctypes Bindings for nexus_edge.dll / libnexus_edge.so
# ---------------------------------------------------------------------------

class NexusRuntimeMetricsC(ctypes.Structure):
    _fields_ = [
        ("active_entities", ctypes.c_uint32),
        ("active_blackouts", ctypes.c_uint32),
        ("sat_collisions_detected", ctypes.c_uint32),
        ("tiebreaks_resolved", ctypes.c_uint32),
        ("cbs_resolutions", ctypes.c_uint32),
        ("total_ticks", ctypes.c_uint64),
        ("last_tick_us", ctypes.c_double),
        ("max_tick_us", ctypes.c_double),
        ("p99_tick_us", ctypes.c_double),
        ("arena_bytes_used", ctypes.c_uint64),
        ("arena_bytes_capacity", ctypes.c_uint64),
    ]


class NexusRobotPoseC(ctypes.Structure):
    _fields_ = [
        ("robot_id", ctypes.c_uint32),
        ("robot_name", ctypes.c_char * 16),
        ("pos", ctypes.c_float * 3),
        ("vel", ctypes.c_float * 3),
        ("yaw", ctypes.c_float),
        ("yaw_rate", ctypes.c_float),
        ("half_extents", ctypes.c_float * 3),
        ("current_zone_id", ctypes.c_uint16),
        ("next_zone_id", ctypes.c_uint16),
        ("priority", ctypes.c_uint8),
        ("battery_pct", ctypes.c_uint8),
        ("loaded", ctypes.c_uint8),
        ("vendor_type", ctypes.c_uint8),
        ("packet_timestamp_ns", ctypes.c_uint64),
    ]


class NexusReservationResultC(ctypes.Structure):
    _fields_ = [
        ("decision", ctypes.c_uint8),
        ("blackout_degraded", ctypes.c_uint8),
        ("sat_conflict_detected", ctypes.c_uint8),
        ("cbs_reroute_suggested", ctypes.c_uint8),
        ("winning_robot_id", ctypes.c_uint32),
        ("granted_zone_id", ctypes.c_uint16),
        ("reserved_pad", ctypes.c_uint16),
        ("recommended_speed_scale", ctypes.c_float),
        ("min_separation_m", ctypes.c_float),
        ("expanded_half_extents", ctypes.c_float * 3),
    ]


class NexusEdgeCBridge:
    """Thin ctypes wrapper around the compiled C-ABI nexus_edge library."""

    def __init__(self, lib_path: Optional[Path] = None):
        self.lib = None
        root = Path(__file__).resolve().parent.parent.parent
        candidates = [lib_path] if lib_path else [
            root / "build_bin" / "nexus_edge.dll",
            root / "build_msvc" / "nexus_edge.dll",
            root / "build" / "nexus_edge.dll",
            root / "build" / "Release" / "nexus_edge.dll",
            root / "build" / "libnexus_edge.so",
            root / "build_linux" / "libnexus_edge.so",
        ]
        for c in candidates:
            if c and c.exists():
                self.lib = ctypes.CDLL(str(c))
                self._bind()
                break

    def _bind(self) -> None:
        if not self.lib:
            return
        self.lib.nexus_init.argtypes = [ctypes.c_void_p]
        self.lib.nexus_init.restype = ctypes.c_int32
        self.lib.nexus_tick.argtypes = [ctypes.c_double]
        self.lib.nexus_tick.restype = ctypes.c_int32
        self.lib.nexus_submit_pose.argtypes = [ctypes.POINTER(NexusRobotPoseC)]
        self.lib.nexus_submit_pose.restype = ctypes.c_int32
        self.lib.nexus_query_reservation.argtypes = [
            ctypes.c_uint32,
            ctypes.c_uint16,
            ctypes.POINTER(NexusReservationResultC),
        ]
        self.lib.nexus_query_reservation.restype = ctypes.c_int32
        self.lib.nexus_get_metrics.argtypes = [ctypes.POINTER(NexusRuntimeMetricsC)]
        self.lib.nexus_get_metrics.restype = ctypes.c_int32
        self.lib.nexus_shutdown.argtypes = []
        self.lib.nexus_shutdown.restype = None

    @property
    def available(self) -> bool:
        return self.lib is not None

    def init(self) -> int:
        return int(self.lib.nexus_init(None)) if self.lib else -2

    def tick(self, dt: float) -> int:
        return int(self.lib.nexus_tick(dt)) if self.lib else -2

    def submit_pose(self, pose: NexusRobotPoseC) -> int:
        return int(self.lib.nexus_submit_pose(ctypes.byref(pose))) if self.lib else -2

    def query_reservation(self, robot_id: int, zone_id: int) -> Optional[NexusReservationResultC]:
        if not self.lib:
            return None
        res = NexusReservationResultC()
        rc = int(self.lib.nexus_query_reservation(robot_id, zone_id, ctypes.byref(res)))
        return res if rc == 0 else None

    def metrics(self) -> Dict[str, Any]:
        if not self.lib:
            return {"available": False}
        m = NexusRuntimeMetricsC()
        rc = int(self.lib.nexus_get_metrics(ctypes.byref(m)))
        if rc != 0:
            return {"available": True, "initialized": False}
        return {
            "available": True,
            "initialized": True,
            "active_entities": m.active_entities,
            "active_blackouts": m.active_blackouts,
            "sat_collisions_detected": m.sat_collisions_detected,
            "tiebreaks_resolved": m.tiebreaks_resolved,
            "cbs_resolutions": m.cbs_resolutions,
            "total_ticks": m.total_ticks,
            "last_tick_us": round(m.last_tick_us, 2),
            "max_tick_us": round(m.max_tick_us, 2),
            "p99_tick_us": round(m.p99_tick_us, 2),
            "arena_bytes_used": m.arena_bytes_used,
            "arena_bytes_capacity": m.arena_bytes_capacity,
        }

    def shutdown(self) -> None:
        if self.lib:
            self.lib.nexus_shutdown()


# ---------------------------------------------------------------------------
# FastAPI Service (`nexus-ops`)
# ---------------------------------------------------------------------------

app = FastAPI(title="NexusOS Industrial | nexus-ops Agent", version="1.0.0")
shadow_analyzer = ShadowModeAnalyzer()
predictor_engine = DeadlockPredictorEngine()
c_bridge = NexusEdgeCBridge()


class ShadowAnalyzeRequest(BaseModel):
    format: str = Field(default="jsonl", pattern="^(jsonl|csv)$")
    content: Optional[str] = None
    file_path: Optional[str] = None


class AgentSnapshotPayload(BaseModel):
    robot_id: str
    x: float
    y: float
    vx: float
    vy: float
    yaw: float = 0.0
    current_zone: str
    next_zone: str
    priority: int = 1
    battery_pct: float = 80.0
    loaded: bool = False
    speed: float = 1.0
    stale_reservation_age_s: float = 0.0
    lidar_blocked_ahead: bool = False
    peer_nearby: bool = False


class PredictRequest(BaseModel):
    sim_time_s: float = 0.0
    fleet: List[AgentSnapshotPayload]


@app.get("/health")
async def health() -> Dict[str, Any]:
    return {
        "status": "ok",
        "service": "nexus-ops",
        "c_abi_bridge_loaded": c_bridge.available,
    }


@app.post("/api/v1/shadow/analyze")
async def analyze_shadow_logs(req: ShadowAnalyzeRequest) -> Dict[str, Any]:
    if req.file_path:
        p = Path(req.file_path)
        if not p.exists():
            raise HTTPException(status_code=404, detail=f"Log file not found: {req.file_path}")
        records = shadow_analyzer.load_file(p)
    elif req.content:
        records = (
            shadow_analyzer.parse_csv(req.content)
            if req.format == "csv"
            else shadow_analyzer.parse_jsonl(req.content)
        )
    else:
        raise HTTPException(status_code=400, detail="Provide either file_path or content.")
    return shadow_analyzer.analyze(records).to_dict()


@app.post("/api/v1/predict")
async def predict_and_recover(req: PredictRequest) -> Dict[str, Any]:
    snaps = [AgentSnapshot(**item.model_dump()) for item in req.fleet]
    return predictor_engine.predict_and_recover(snaps, sim_time_s=req.sim_time_s)


@app.get("/api/v1/escalations")
async def list_escalations() -> Dict[str, Any]:
    return {
        "count": len(predictor_engine.escalations),
        "escalations": [
            {
                "incident_id": e.incident_id,
                "timestamp_s": e.timestamp_s,
                "severity": e.severity,
                "category": e.category,
                "zone_id": e.zone_id,
                "affected_robots": e.affected_robots,
                "root_cause_explanation": e.root_cause_explanation,
                "slm_backend": e.slm_backend,
                "requires_human_operator": e.requires_human_operator,
            }
            for e in predictor_engine.escalations
        ],
    }


@app.get("/api/v1/edge/metrics")
async def get_edge_metrics() -> Dict[str, Any]:
    return c_bridge.metrics()
