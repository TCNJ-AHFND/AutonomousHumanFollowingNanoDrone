"""Human detection, tracking and following for a webcam or the Bitcraze AI-deck."""
from .detector import Detection, YoloPersonDetector
from .filters import FilterConfig
from .gnc import GNCConfig, TargetError, pack_gnc, target_error, to_world
from .follow import CAMERA_HFOV, FollowConfig, FollowState, Zone, ZoneClassifier
from .pipeline import FrameResult, HumanFollowPipeline, ReliabilityConfig, draw
from .sources import AIDeckSource, open_source, simulate_aideck
from .smoothing import CommandSmoother, KalmanCV, OneEuroFilter, SmoothingConfig, TargetFilter
from .telemetry import SCHEMA_VERSION, TelemetryWriter, make_message, pack_crtp
from .tracker import PersonTracker, Track, TrackState

__all__ = [
    "AIDeckSource", "CAMERA_HFOV", "Detection", "FilterConfig", "FollowConfig", "FollowState",
    "FrameResult", "HumanFollowPipeline", "PersonTracker", "ReliabilityConfig", "SCHEMA_VERSION",
    "TelemetryWriter", "Track", "TrackState", "YoloPersonDetector", "Zone", "ZoneClassifier",
    "draw", "make_message", "open_source", "pack_crtp", "simulate_aideck",
    "CommandSmoother", "KalmanCV", "OneEuroFilter", "SmoothingConfig", "TargetFilter",
    "GNCConfig", "TargetError", "pack_gnc", "target_error", "to_world",
]
