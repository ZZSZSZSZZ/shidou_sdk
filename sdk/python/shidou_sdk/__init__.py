"""Official Python client SDK for Shidou v4 gateways (TLS 1.3, JSON control plane).

The public surface mirrors the C++20 and Rust SDKs: topic-first motion/control/sensor/
telemetry APIs, RAII leases with 300 ms automatic renewal, strict protocol major-version
handshake validation, and asset caching keyed by ``assets_sha256``.
"""

from __future__ import annotations

from . import _spec

_spec  # keep the generated contract package importable before mapping loads it

from ._spec import PROTOCOL_MAJOR, SCHEMA_HASH, SPEC_SEMVER
from .assets import AssetManifest, AssetSyncResult, sync_model_assets
from .client import ConnectOptions, RobotClient
from .pacer import LoopPacer
from .robot import (
    ArmController,
    ChassisController,
    CommandResult,
    DualArmController,
    GripperController,
    GroupStatus,
    LiftController,
    Pose,
    Robot,
)
from .targets import (
    ActuatorTarget,
    Capabilities,
    CspTarget,
    DampingTarget,
    GroupCapability,
    IkSolution,
    JointCapability,
    MitTarget,
    MotionLimits,
    PpTarget,
    TorqueTarget,
    VelTarget,
    ZeroTorqueTarget,
)
from .errors import (
    AssetError,
    ConnectionClosedError,
    HandshakeError,
    ProtocolMismatchError,
    SdkError,
    StatusError,
    TimeoutError,
    TlsPinError,
)
from .lease import LeaseGuard
from .native import NATIVE_AVAILABLE
from .mapping import (
    actuator_feedback_from_payload,
    control_mode_name,
    global_state_from_payload,
    group_state_name,
    motion_summary_from_payload,
    nav_pose_from_payload,
    system_health_name,
    system_mode_name,
)
from .transport import Subscription
from .tls import TlsConfig, default_device_ca_pem, fingerprint_from_der, load_certificate_der

__all__ = [
    "PROTOCOL_MAJOR",
    "SCHEMA_HASH",
    "SPEC_SEMVER",
    "ActuatorTarget",
    "ArmController",
    "AssetError",
    "AssetManifest",
    "AssetSyncResult",
    "Capabilities",
    "ChassisController",
    "CommandResult",
    "ConnectOptions",
    "ConnectionClosedError",
    "CspTarget",
    "DampingTarget",
    "DualArmController",
    "GripperController",
    "GroupCapability",
    "GroupStatus",
    "HandshakeError",
    "IkSolution",
    "JointCapability",
    "LeaseGuard",
    "LiftController",
    "LoopPacer",
    "MitTarget",
    "MotionLimits",
    "NATIVE_AVAILABLE",
    "Pose",
    "PpTarget",
    "ProtocolMismatchError",
    "Robot",
    "RobotClient",
    "SdkError",
    "StatusError",
    "Subscription",
    "TimeoutError",
    "TlsConfig",
    "TlsPinError",
    "TorqueTarget",
    "VelTarget",
    "ZeroTorqueTarget",
    "actuator_feedback_from_payload",
    "control_mode_name",
    "default_device_ca_pem",
    "fingerprint_from_der",
    "global_state_from_payload",
    "group_state_name",
    "load_certificate_der",
    "motion_summary_from_payload",
    "nav_pose_from_payload",
    "sync_model_assets",
    "system_health_name",
    "system_mode_name",
]
