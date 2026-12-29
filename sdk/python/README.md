# Shidou Python SDK (`shidou_sdk`)

Python 3.10+ client for Shidou v4 gateways. The default implementation is pure
Python (standard library + generated `shidou_spec` contracts) and exposes the
complete topic-first API: TLS 1.3 with pin, `Shidou Device CA` chain and
dev-profile TOFU trust, strict protocol-major handshake validation, RAII leases
with 300 ms automatic renewal, streaming callbacks, queries and the
`assets_sha256` model asset cache.

## Installation and contract generation

Installing with `pip` automatically generates and bundles `shidou_spec` inside
the wheel (via `setup.py`, requiring `PyYAML` only at build time; runtime
dependencies remain empty):

```bash
pip install ./sdk/python        # standard install (bundles shidou_spec)
pip install -e ./sdk/python     # editable install for source development
pip install shidou_sdk-*.whl    # prebuilt release wheel
```

After installation, `import shidou_sdk` works without setting `PYTHONPATH`,
`SHIDOU_SPEC_PYTHON_DIR`, or installing `PyYAML` at runtime.

For zero-install runs directly from a source checkout, `shidou_sdk/_spec.py`
still locates `shidou_spec` in this order:

1. an already importable `shidou_spec` package,
2. `SHIDOU_SPEC_PYTHON_DIR` (directory containing `shidou_spec/` or the package itself),
3. the build directory (`SHIDOU_SPEC_PYTHON_BUILD`, default `build/spec_python`),
4. generating it on demand with `spec/scripts/gen_contracts.py --root spec --out <dir> --lang python` (requires PyYAML).

```bash
python -c "import shidou_sdk; print(shidou_sdk.SCHEMA_HASH)"
```

## Usage

### Quick start (`Robot`)

The high-level `Robot` object manages per-group leases automatically, returns
typed `CommandResult` values, and does not require a `with` block:

```python
from shidou_sdk import Pose, Robot

robot = Robot.connect("gateway.local", cache_dir="/var/cache/shidou_assets")
try:
    print(robot.sn, robot.protocol_major, robot.schema_hash)
    sub = robot.on_global_state(lambda s: print(s.system_health))

    # Managed leases never auto-enable motors: enable explicitly first.
    robot.right_arm.enable()
    res = robot.right_arm.move_joints([0.1, -0.2, 0.0, 0.4, 0.0, -0.2, 0.0], duration_s=1.0)
    print(res.ok, res.action_id)

    robot.right_arm.move_pose(Pose(x=0.35, y=-0.15, z=0.45), speed=0.4)
    robot.right_arm.stop()                   # soft stop, stays energized in HOLD
    robot.right_arm.set_mode("damping")      # online damping (0 ms gap in MIT)
    print(robot.right_arm.status())          # GroupStatus(state, active_mode, ...)
    robot.right_arm.safe_disable(damping_s=1.5)  # soft-landing disable for brakeless arms
    robot.gripper.enable()
    robot.gripper.open(side="right")

    # Progressive override: optional session impedance defaults or per-call kp/kd/tau_ff/max_torque
    robot.right_arm.set_impedance(kp=60.0, kd=2.0, gravity_comp=True)
    robot.right_arm.move_joints([0.0] * 7, max_torque=8.0)
    robot.right_arm.clear_impedance()

    # Capability discovery (default modes, bumpless sets, physical bounds)
    caps = robot.capabilities()
    print(caps.group("right_arm"))

    # Direct L1 control with orthogonal MotionLimits + typed targets
    from shidou_sdk import MitTarget, MotionLimits, PpTarget
    lease = robot.client.acquire_control(group="right_arm", delegated=False)
    robot.client.send_actuators(lease, "right_arm", [
        MitTarget(motor_id=8, pos=0.1, kp=60.0, kd=2.0, vel=0.2, tau_ff=1.0,
                  limits=MotionLimits(max_vel=2.0, max_accel=12.0, max_torque=10.0)),
    ])
    lease.release()

    assets = robot.fetch_model_assets_cached()
    print(assets.cache_hit, assets.assets_sha256)
    sub.close()
finally:
    robot.close()
```

Prefer return-value checks over exceptions? Pass `raise_on_error=False`:

```python
robot = Robot.connect("gateway.local", raise_on_error=False)
res = robot.right_arm.enable()
if not res.ok:
    print(f"failed ({res.code}): {res.message}")
robot.close()
```

`Robot.connect(...)` accepts flexible arguments: host string, positional
`(host, port)`, keyword arguments, `ConnectOptions`, or a dict mapping
(e.g. `Robot.connect("gateway.local", 7443, timeout_s=3.0, raise_on_error=False)`).

Optional context-manager usage (`with Robot.connect(...) as robot:`) is also
supported.

### Advanced / low-level API (`RobotClient`)

Use `RobotClient` directly (or `robot.client`) when you need explicit lease
scopes, custom delegation, or raw RPC calls:

```python
from shidou_sdk import ConnectOptions, RobotClient

options = ConnectOptions(
    host="gateway.local",
    # Trust, highest priority first: cert_path/cert_fingerprint pin,
    # device_ca/ca_cert (custom Shidou Device CA chain + CN == sn), tofu, or
    # built-in Shidou Device CA with dev-profile TOFU fallback when unset.
    cache_dir="/var/cache/shidou_assets",
)

client = RobotClient.connect(options)
try:
    lease = client.acquire_control(group="right_arm")
    try:
        client.enable_motion(lease)
        client.set_joint_target(
            lease,
            {
                "planning_group": "right_arm",
                "joint_names": [f"right_arm_joint_{i}" for i in range(1, 8)],
                "positions": [0.1, -0.2, 0.0, 0.4, 0.0, -0.2, 0.0],
                "max_vel": [0.5] * 7,
                "max_accel": [1.0] * 7,
                "duration_sec": 0.2,
            },
            group="right_arm",
        )
    finally:
        lease.release()
finally:
    client.close()
```

`publish_joint_target` and `publish_cartesian_target` remain available as
compatibility aliases for `set_joint_target` and `set_cartesian_target`.

Public exports (`shidou_sdk.__all__`) include `Robot`, `ArmController`,
`GripperController`, `LiftController`, `ChassisController`, `CommandResult`,
`Pose`, `RobotClient`, `ConnectOptions`, `LeaseGuard`, `Subscription`,
`TlsConfig`, `AssetManifest`, `AssetSyncResult`, `sync_model_assets`, mapping
helpers (`global_state_from_payload`, `motion_summary_from_payload`,
`actuator_feedback_from_payload`, `nav_pose_from_payload`), error classes and
contract constants (`PROTOCOL_MAJOR`, `SCHEMA_HASH`, `SPEC_SEMVER`).

## Small examples

`sdk/python/examples/` contains thirteen standalone runnable examples, in order
from simple to advanced. Each file is self-contained with no shared helper
module:

| Example | What it shows |
| --- | --- |
| `01_connect.py` | Connect with `Robot` over TLS 1.3 and print handshake identity |
| `02_query_state.py` | Read global state, fault summary, readiness, E-STOP flag and `--joints` |
| `03_capabilities.py` | Model, group modes, `has_brake`, driver info and joint limits (`--group`) |
| `04_subscribe.py` | Live global state and online motion feedback (callbacks or `--poll`), plus drop stats |
| `05_assets.py` | Model asset cache: first download, then cache hit (`--cache-dir` optional) |
| `06_robot_motion.py` | High-level `Robot` facade: `--group`/`--delta`, `action_status` polling, `has_brake`-aware cleanup |
| `07_lease_actuators.py` | Low-level `RobotClient`: undelegated lease, `--mode`, 50 Hz streaming loop, lease stats |
| `08_cartesian_and_presets.py` | Named preset + Cartesian pose move using `raise_on_error=False` checks |
| `09_gripper_lift_chassis.py` | Gripper open/close, gentle relative lift target and chassis 250 ms deadman velocity stream |
| `10_modes_and_recovery.py` | Damping/zero-torque/teach transitions, typed errors, E-STOP and group `clear_fault` recovery |
| `11_impedance_and_servo.py` | Session-level MIT impedance streaming, Cartesian servo and multi-waypoint trajectories |
| `12_diagnostics_and_faults.py` | Read-only identity, ownership, gateway, sensors, controllers, actions, fault history and diagnostics |
| `13_calibration.py` | Decoupled zero-offset calibration, asymmetric end-stop limit calibration and rollback |

Connecting for the first time (install once with `pip install ./sdk/python`,
then run examples directly without certificate arguments):

```bash
# Install the SDK once (bundles shidou_spec)
pip install ./sdk/python

# Connect directly without certificate arguments
python sdk/python/examples/01_connect.py gateway.local

# Pin a gateway certificate
SHIDOU_GATEWAY_CERT_PATH=/path/to/gateway.crt \
  python sdk/python/examples/01_connect.py gateway.local

# Override with a custom Shidou Device CA (SHIDOU_CA_CERT is an alias)
SHIDOU_DEVICE_CA=/path/to/device_ca.crt \
  python sdk/python/examples/01_connect.py gateway.local

# Motion examples run a read-only preflight; pass --allow-motion to move
python sdk/python/examples/06_robot_motion.py \
  gateway.local --group right_arm --delta 0.03 --allow-motion
```

(When running directly from an uninstalled source checkout, prefix with
`PYTHONPATH=sdk/python` on Linux/macOS or set `$env:PYTHONPATH = "sdk/python"` in
PowerShell.)

Each example accepts optional `HOST` (default `127.0.0.1`) and `--port` (default
`7443`). Connect directly without certificate arguments; override trust at
runtime with `SHIDOU_GATEWAY_CERT_PATH` (pin a gateway certificate) or
`SHIDOU_DEVICE_CA` (custom CA, alias `SHIDOU_CA_CERT`). `02_query_state.py` adds
`--joints`; `03_capabilities.py` adds `--group`; `04_subscribe.py` adds
`--poll` and `--duration SEC`; `05_assets.py` adds `--https-port` (default
`8443`) and optional `--cache-dir` (defaults to `<temp>/shidou-assets-example`);
`06` and `07` add `--group`, `--delta RAD` and `--allow-motion` (`07` also adds
`--mode MIT|CSP|PP`); `08` adds `--group`, `--preset` and `--allow-motion`;
`09` adds `--subsystem` and `--allow-motion`; `10` adds `--group`,
`--allow-motion` and `--demo-estop-recovery`; `11` adds `--group`,
`--mode joints|servo|waypoints`, `--delta RAD` and `--allow-motion`; `12` adds
`--fault-limit N`; `13` adds `--group`, `--task zero|limits|rollback`,
`--assist`, `--hard-margin`, `--soft-margin`, `--note` and
`--allow-calibration`. Exit codes are `0` for success, dry run or skip, `2` for
invalid arguments, and `1` for SDK/runtime errors.

`01_connect.py` through `05_assets.py` and `12_diagnostics_and_faults.py` always
connect as a read-only `viewer` and never acquire leases or enable motors. `06`
through `11` first run a read-only preflight. Without `--allow-motion` they
print a dry-run line and exit 0 without enabling. `13_calibration.py` likewise
requires `--allow-calibration`. If the target group is missing or the robot is
in a stop/fault state, they print `Skipped: ...` and exit 0. With
`--allow-motion` they always clean up (damping soft-landing on brakeless
arms/grippers when supported, direct disable on braked arms and lift, stop +
disable on chassis), release leases and close the connection.

Public enum label helpers `system_health_name`, `system_mode_name`,
`group_state_name` and `control_mode_name` are exported from `shidou_sdk`.
`stop_before_release=True` calls `shidou/rpc/control/stop` to soft-stop each
leased group into `HOLD` before releasing (it never commands zero).

Subscription callbacks run on the dispatcher thread; a subscription created
without a callback can be polled with `next_event()`, `next_message()` or
`drain()`.

## Optional nanobind native extension

`sdk/python/nanobind` contains nanobind 2.x bindings around the C++20 SDK for
callers that want the compiled TLS stack and lease renewer:

```bash
python -m pip install 'nanobind>=2.0'
python sdk/python/build_native.py            # builds _native next to shidou_sdk
python -c "import sys; sys.path.insert(0,'sdk/python'); import shidou_sdk; print(shidou_sdk.NATIVE_AVAILABLE)"
```

`build_native.py` skips cleanly (exit 0) when nanobind is not installed and
fails with exit 1 if `--require` is passed. It builds the static `shidou_spec`
and `shidou_sdk` targets as position-independent code and configures both
Python discovery paths with the running interpreter. The native module exposes
`RobotClient` (JSON-string results such as `call_rpc_json`,
`publish_joint_target_json`, query `*_json` helpers), `ConnectOptions`,
`LeaseOptions`, `LeaseGuard`, `JsonSubscription` (polling via `next_json`),
exceptions and asset cache structs. The pure-Python client remains the complete API surface (typed callbacks and
mapping helpers).

## Smoke verification

```bash
pip install ./sdk/python
python -c "import shidou_sdk; print(shidou_sdk.SCHEMA_HASH)"
python sdk/python/examples/01_connect.py --help
```

## Limitations

- Python 3.10+ and standard library only; PyYAML is needed only when the
  contract package must be generated on demand.
- Off-board host client only: no Python daemon runs on the board.
- The TLS control plane is a JSON-line protocol over TLS 1.3 with certificate
  pin, factory `Shidou Device CA` chain and dev-profile TOFU trust; no client
  certificates or administrator passwords are supported.
- Trust resolution: pin (`cert_path`/`cert_fingerprint`) wins; otherwise
  explicit `device_ca`/`ca_cert` verifies a custom `Shidou Device CA` signature
  chain and requires leaf `CN == hello_ack.sn` (independent of dynamic IP),
  falling back to dev TOFU only when `allow_dev_tofu=True` (or
  `SHIDOU_TLS_ALLOW_DEV_TOFU=1`); explicit `tofu`/`trust_on_first_use` requires
  a valid self-signed leaf, `CN == sn`, `profile == "dev"` and a stored
  fingerprint in `tofu_store` (`SHIDOU_TOFU_STORE`/`SHIDOU_KNOWN_HOSTS`, default
  `<cache_dir>/tofu_pins.json`). When no explicit pin, CA or TOFU option/env
  var is set, the SDK defaults to the embedded public `Shidou Device CA` root
  certificate (no private key is shipped) with automatic dev-profile TOFU
  fallback for unprovisioned `dev` boards. Environment fallbacks include
  `SHIDOU_GATEWAY_CERT_PATH`,
  `SHIDOU_DEVICE_CA`/`SHIDOU_CA_CERT`/`SHIDOU_DEVICE_CA_CERT` and
  `SHIDOU_TLS_TOFU`. Altered pinned fingerprints, unknown CA chains and CN
  mismatches raise `TlsPinError`; `prod` self-signed leaves and HTTPS
  `X-Shidou-Sn` / `X-Shidou-Profile` mismatches are rejected. Verification is
  never bypassed globally.
- `discover()` returns an empty list in this build; connect directly by
  host/port.
- `fetch_model_assets_cached()` requires a non-empty `cache_dir` and raises
  `AssetError` when it is unset.
- `nanobind` bindings are optional and not built by default; the pure-Python
  client has no compiled dependency. Local SDK runs without `nanobind` skip the
  native binding tests; CI installs nanobind, builds `_native`, and enables
  `SHIDOU_REQUIRE_NATIVE=1`.
