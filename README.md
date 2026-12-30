# Shidou SDK (`shidou_sdk`)

Official off-board client SDKs for Shidou v4 gateways, generated on top of the
single-source `shidou_spec` contract:

| Language | Location | Binding | Transport |
| --- | --- | --- | --- |
| C++20 | `sdk/cpp` | hand-written C++20 library (`shidou_sdk` static lib) | OpenSSL TLS 1.3 + JSON-line control plane |
| Python | `sdk/python` | pure-Python client + optional `nanobind` 2.x native extension | standard library `ssl` socket |
| Rust | `sdk/rust` | `shidou-sdk` crate (`shidou_sdk` lib + examples) | `rustls` + `ring` |
| ROS 2 / MoveIt 2 | `sdk/bridge` | `ament_cmake` package (`shidou_bridge`, Humble & Jazzy) | wraps C++20 `shidou_sdk` over TLS 1.3 |

All three clients share the same contract constants (`PROTOCOL_MAJOR`,
`SCHEMA_HASH`, `SPEC_SEMVER`), handshake rules, lease semantics, asset cache
layout and streaming behavior. None of them is ever deployed on the robot: SDKs
run off-board (L5 host / workstation) and connect to `shidou_gateway` over the
LAN (`:7443` control, `:8443` HTTPS asset plane).

## Quick start

Build and test everything from a source checkout (or from an exported bundle,
which mirrors the same layout):

```bash
# C++20 (host only; skipped when cross-compiling for the board)
cmake -S . -B build/host -G Ninja
cmake --build build/host --target shidou_sdk_cpp_tests \
  shidou_sdk_cpp_example_01_connect shidou_sdk_cpp_example_02_query_state \
  shidou_sdk_cpp_example_03_capabilities shidou_sdk_cpp_example_04_subscribe \
  shidou_sdk_cpp_example_05_assets shidou_sdk_cpp_example_06_robot_motion \
  shidou_sdk_cpp_example_07_lease_actuators shidou_sdk_cpp_example_08_cartesian_and_presets \
  shidou_sdk_cpp_example_09_gripper_lift_chassis shidou_sdk_cpp_example_10_modes_and_recovery \
  shidou_sdk_cpp_example_11_impedance_and_servo shidou_sdk_cpp_example_12_diagnostics_and_faults
ctest --test-dir build/host --output-on-failure -R shidou_sdk_cpp_unit

# Rust
cargo test -p shidou-sdk --locked
cargo build -p shidou-sdk --examples --locked

# Python (install wheel with bundled shidou_spec)
pip install ./sdk/python
python -c "import shidou_sdk; print(shidou_sdk.SCHEMA_HASH)"
```

Per-language guides:

- [sdk/cpp/README.md](cpp/README.md)
- [sdk/python/README.md](python/README.md)
- [sdk/rust/README.md](rust/README.md)
- [sdk/bridge/README.md](bridge/README.md) — ROS 2 (Humble/Jazzy) & MoveIt 2 integration

## Small examples

Each language ships twelve standalone examples (`01_connect` through
`12_diagnostics_and_faults`), and Python also ships `13_calibration.py`, in
order from simple to advanced. Every file is self-contained: no shared helper
module and only the flags needed for that task.

| Example | What it shows |
| --- | --- |
| `01_connect` | Connect with `Robot` over TLS 1.3 and print handshake identity (read-only) |
| `02_query_state` | Read global state, fault summary, readiness, E-STOP flag and `--joints` (read-only) |
| `03_capabilities` | Print model, group modes, `has_brake`, driver info and joint limits (`--group`) (read-only) |
| `04_subscribe` | Receive live global state and online motion feedback via callbacks or `--poll`, plus drop stats (read-only) |
| `05_assets` | Download model assets once, then reuse local cache (`--cache-dir` optional) (read-only) |
| `06_robot_motion` | High-level `Robot` facade: `--group`/`--delta`, `action_status` polling, `has_brake`-aware cleanup |
| `07_lease_actuators` | Low-level `RobotClient`: undelegated lease, `--mode`, 50 Hz streaming loop, lease stats |
| `08_cartesian_and_presets` | Named preset + Cartesian pose move using non-throwing `CommandResult` checks |
| `09_gripper_lift_chassis` | Gripper open/close, gentle relative lift target and chassis 250 ms safety watchdog velocity stream |
| `10_modes_and_recovery` | Damping/zero-torque/teach transitions, typed errors, E-STOP and group `clear_fault` recovery |
| `11_impedance_and_servo` | Session-level MIT impedance streaming, Cartesian servo and multi-waypoint trajectories |
| `12_diagnostics_and_faults` | Read-only identity, ownership, gateway, sensors, controllers, actions, fault history and diagnostics |
| `13_calibration.py` | Python only: decoupled zero-offset calibration, asymmetric end-stop limit calibration and rollback |

Connecting for the first time (connect directly without certificate arguments;
override trust at runtime with `SHIDOU_GATEWAY_CERT_PATH` to pin a gateway
certificate or `SHIDOU_DEVICE_CA` to use a custom CA):

```bash
# Python (install once with: pip install ./sdk/python)
python sdk/python/examples/01_connect.py gateway.local
# C++ (CMake target shidou_sdk_cpp_example_<name>)
./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local
# Rust (Cargo example <name>)
cargo run -p shidou-sdk --example 01_connect -- gateway.local
```

(When running Python examples directly from an uninstalled source checkout,
prefix with `PYTHONPATH=sdk/python` on Linux/macOS or set
`$env:PYTHONPATH = "sdk/python"` in PowerShell.)

Replace `01_connect` with any of the example names. Run any example with
`--help` to see its flags. Exit codes are `0` for success, dry run or skip, `2`
for invalid arguments, and `1` for SDK/runtime errors.

Safety defaults:

- `01_connect` through `05_assets` and `12_diagnostics_and_faults` always
  connect as a read-only `viewer` and never acquire leases or enable motors.
- `06` through `11` first run a read-only preflight. Without `--allow-motion`
  they print a dry-run line and exit 0 without enabling. `13_calibration.py`
  likewise requires `--allow-calibration`. If the requested group is missing
  or the robot is in a stop/fault state, they print `Skipped: ...` and exit 0.
- `06` and `07` accept `--group left_arm|right_arm` and `--delta RAD` (default
  `0.03`, validated in `(0, 0.2]`). Direct L1 streaming in `07` uses
  `delegated=false` and a 50 Hz cosine ramp to stay inside the 100 ms arm
  safety watchdog window.
- Cleanup always runs, including on errors: damping soft-landing when
  supported on arms/grippers, direct disable on lift, stop + disable on
  chassis, lease release and connection close.
- `stop_before_release = true` calls `shidou/rpc/control/stop` to soft-stop each
  leased group into `HOLD` before releasing the lease (it never commands zero).

## Two-layer API overview

All three languages expose the same two layers:

1. **Simple object layer (`Robot`)** — recommended for application code.
   Connect with a bare host (`Robot.connect("gateway.local")`), call subsystem
   methods (`right_arm`, `left_arm`, `gripper`, `lift`, `chassis`) with zero
   manual lease plumbing or raw JSON, and inspect typed `CommandResult` values
   (`ok`, `code`, `message`, `action_id`, `data`). Python and C++ throw on
   failure by default (`try`/`except`, `try`/`catch`) or return
   `CommandResult(ok=False, ...)` when `raise_on_error=False` /
   `throw_on_error=false`; Rust returns `Result<CommandResult, Error>`.
   Managed leases never silently enable motors — call `enable()` explicitly.
2. **Low-level layer (`RobotClient`)** — for advanced orchestration, custom
   lease scopes, and bridges. Accepts a bare host string, provides complete
   typed RPC wrappers (`enable_motion`, `switch_mode`, `disable_motion`,
   `stop_group`, `clear_fault`, `clear_group_fault`, `move_joints`,
   `stream_joints`, `stream_pose`, `enter_teach`/`exit_teach`,
   `enter_damping`/`exit_damping`, `enter_policy`/`exit_policy`,
   `enter_servo`/`exit_servo`, `enter_maintenance`/
   `exit_maintenance`, `get_action_status`, `cancel_action`,
   `list_active_actions`). Use `robot.client` / `bot->client()` / `robot.client()`
   as the escape hatch from the high-level handle.

## Handshake and contract compatibility

Every connection starts with a `hello` RPC carrying the SDK's
`protocol_major` (currently `4`), `schema_hash` and `spec_semver` (from
`shidou_spec`). The gateway replies with `hello_ack`; each SDK validates the
acknowledged contract against the constants compiled or generated from
`shidou_spec` and rejects a protocol major mismatch deterministically during
the handshake, before any subscription or lease is created:

- C++: `HandshakeError` / `ProtocolMismatchError` (`code`, `name`,
  `expected_protocol_major`, `expected_schema_hash`).
- Python: `HandshakeError`, `ProtocolMismatchError` subclasses of `SdkError`
  with the same attributes.
- Rust: `Error` variants exposing `code()`, `name()`, `is_protocol_mismatch()`,
  `expected_protocol_major()` and `expected_schema_hash()`.

`ConnectOptions.protocol_major` and `ConnectOptions.schema_hash` exist only to
exercise rejection paths in tests; production callers leave them unset.

## TLS 1.3 trust model

The gateway presents an ECDSA P-256 server certificate with `CN=<sn>` and fixed
validity `2020-01-01` to `2050-01-01` over TLS 1.3. Clients never disable
certificate verification and do not accept plaintext. Trust is resolved in this
priority order; all three SDKs expose the same `ConnectOptions` fields and
environment fallbacks:

1. **Certificate pin** — `cert_path` (PEM/DER certificate file) or
   `cert_fingerprint` (SHA-256 of the certificate DER, hex with optional
   `sha256:` prefix and separators). `SHIDOU_GATEWAY_CERT_PATH` supplies
   `cert_path` when no pin is configured. A pin mismatch raises a pin error
   (`TlsPinError` in C++/Rust and Python).
2. **Custom `Shidou Device CA` chain** — `device_ca` (alias `ca_cert`, env
   `SHIDOU_DEVICE_CA`/`SHIDOU_CA_CERT`/`SHIDOU_DEVICE_CA_CERT`). The CA must be a
   self-issued ECDSA certificate (P-256 or P-384) with `CN = Shidou Device CA`
   and current validity. Clients validate the CA signature chain and require leaf
   `CN == hello_ack.sn`, independent of the dynamic DHCP/link-local IP or SANs.
   Explicit `device_ca` mode falls back to dev TOFU only when
   `allow_dev_tofu=True` (or `SHIDOU_TLS_ALLOW_DEV_TOFU=1`).
3. **Local TOFU pinning** — `tofu` / `trust_on_first_use` (env
   `SHIDOU_TLS_TOFU=1`) accepts a structurally valid self-signed ECDSA leaf,
   requires `CN == sn` and `profile == "dev"`, and stores/checks its SHA-256
   fingerprint per serial in `tofu_store` (env `SHIDOU_TOFU_STORE` /
   `SHIDOU_KNOWN_HOSTS`; default `<cache_dir>/tofu_pins.json`, with
   `SHIDOU_CACHE_DIR` or the platform cache directory when `cache_dir` is
   unset). An altered certificate for a pinned serial fails with a TOFU
   fingerprint mismatch.
4. **Built-in `Shidou Device CA` + dev TOFU fallback (default)** — when no
   explicit pin, CA or TOFU option/env var is supplied, all three SDKs verify
   against the embedded public `Shidou Device CA` root certificate (no private
   key is shipped). Provisioned production robots connect and fetch `:8443`
   model assets with zero configuration. Unprovisioned `dev` boards presenting a
   self-signed leaf fall back automatically to dev-profile TOFU (`CN == sn`,
   `profile == "dev"`), while unprovisioned `prod` self-signed leaves and leaves
   signed by unknown CAs are strictly rejected with a pin error.

HTTPS asset downloads (`:8443`) use the same trust mode and additionally verify
the `X-Shidou-Sn` / `X-Shidou-Profile` response headers against the leaf
certificate (`CN == sn`; self-signed only on `dev`).

Host defaults to `127.0.0.1`; ports default to `7443` (gateway) and `8443`
(HTTPS asset server).

## Leases and RAII renewal

Control frames are rejected by the gateway without a valid lease. Every
`acquire_control*` call returns a lease guard with RAII lifetime:

- The guard renews the lease in the background every `renew_interval_s`
  (default `0.3` s, i.e. 300 ms) while alive and releases it on destruction or
  when `release()` is called.
- `refresh()` forces an immediate renew and returns the remaining TTL.
- Leases can cover named groups or a bitmask (`kGroupWholeBody = 31`,
  `kGroupGrippers = 4`, `kGroupLift = 8`, `kGroupChassis = 16`).
- `stop_before_release = true` calls `shidou/rpc/control/stop` to soft-stop
  each leased group into `HOLD` before releasing (it never commands zero).
- Renewal counters (`renewals`, `renew_errors`, `reacquisitions`,
  `last_remaining_ms`, `last_renew_error`) are exposed for diagnostics.

## Streaming, telemetry and queries

Topic-first APIs subscribe to gateway topics and fan frames out to bounded
per-subscription queues:

- Typed helpers: `on_global_state`, `on_motion_summary`, `on_motion_feedback`,
  `on_nav_pose`, plus generic `on_topic(key_expr)`.
- Every subscription reports `received`, `dropped`, `max_queue_depth`,
  `queue_depth` and `callback_errors`; overflowing queues drop the oldest frame
  instead of blocking the network thread.
- Snapshot/query RPCs: `get_snapshot`, `get_global_state`, `get_fault_history`,
  `get_diagnostics`, `list_sensors`, `list_controllers`, `get_identity`,
  `get_ownership`, `get_gateway_status`, `get_forwarded_commands`, `estop`.
- Motion/control helpers: `enable_motion`, `disable_motion`, `switch_mode`,
  `get_capabilities`, `send_actuators` (orthogonal two-axis `MotionLimits` +
  typed mode targets: `MIT`/`CSP`/`PP`/`VEL`/`TORQUE`/`DAMPING`/`ZERO_TORQUE`),
  `clear_fault`, `clear_group_fault`, `move_joints`, `stream_joints`
  (with optional progressive overrides `velocities`, `effort_ff`, `kp`, `kd`,
  `max_torque`, `gravity_comp`), `stream_pose`, `move_preset`,
  `set_gripper`, `set_lift`, `stream_chassis_velocity`, `move_pose`,
  `move_waypoints`, `enter_teach`, `exit_teach`, `enter_damping`,
  `exit_damping`, `stop_group`, `enter_servo`,
  `exit_servo`, `enter_policy`, `exit_policy`,
  `enter_maintenance`, `exit_maintenance`, `get_action_status`, `cancel_action`,
  `list_active_actions`.

Subscriptions support callback delivery or polling. A Python subscription
invokes callbacks on its dispatcher thread and can instead be polled with
`next_event()`, `next_message()` or `drain()` when no callback is set; a C++
`Subscription<T>` accepts an optional callback and polls with
`next_message()`; a Rust raw subscription (`subscribe(key_expr, None,
queue_size)`) polls with `next_event()` / `drain()` while typed `on_*` helpers
take a callback. Callback delivery and polling compete for the same bounded
queue, so use separate subscriptions when mixing both modes.

## Model asset cache

`sync_assets()` synchronizes model assets (URDF, meshes, model
manifest) through the HTTPS asset plane and caches them locally keyed by
`assets_sha256`:

1. The client asks the gateway for the current asset manifest and aggregate
   `assets_sha256`.
2. If `<cache_dir>/<assets_sha256>/` already holds a verified copy (every file
   matches its SHA-256 and the aggregate digest matches the manifest), it is
   reused immediately with zero network downloads (`cache_hit = true`).
3. Otherwise files are downloaded into a staging directory, verified per file
   and against the aggregate digest, and atomically promoted into the cache.
4. Reconnecting with an unchanged `assets_sha256` therefore completes from the
   local cache in well under 100 ms.

`cache_dir` must be set on `ConnectOptions`: when it is unset or empty,
`sync_assets()` fails with `AssetError` (C++/Python) or
`Error::Asset` (Rust) instead of guessing a directory. Asset manifest parsing
rejects unsafe relative paths, unknown schema versions, duplicate or missing
files and digest mismatches.

## SDK package layout

```text
sdk/
├── VERSION              # SDK version (0.1.0)
├── README.md            # this document (also copied to bundle root as README.md)
├── CMakeLists.txt       # adds the C++20 SDK and off-board bridge targets
├── bridge/              # off-board ROS 2 (Humble/Jazzy) & MoveIt 2 colcon package
├── cpp/                 # C++20 client library, examples and unit tests
├── python/              # Python client, examples, optional nanobind bindings, native build script
└── rust/                # Rust crate, examples and unit tests
```

## Limitations

- SDKs are host/off-board artifacts; the C++ CMake target intentionally skips
  itself when `SHIDOU_TARGET_RK3576` is set, and no Python daemon runs on the
  robot.
- Plain LAN TLS 1.3 with pin, factory `Shidou Device CA` chain and dev-profile
  TOFU trust; there is no client mTLS, administrator password or cloud relay
  fallback.
- The optional nanobind extension covers transport, leases, control helpers,
  topic polling and asset cache; the full typed API (callbacks, mapping
  helpers, typed subscriptions) lives in the pure-Python client, which is the
  default implementation and the one exercised by the integration suite.
- Asset download requires the gateway HTTPS asset plane to be enabled and
  seeded with matching model assets; offline hosts can still verify and reuse
  an existing cache directory.
- Certificates, Device CA material, and keys are never shipped: integration
  tests generate fresh gateway certificates, CA chains and fingerprints at
  runtime in temporary directories.
- The `spec/` contract package is not committed as generated source; each SDK
  produces it at build time through its language generator (`spec/CMakeLists.txt`
  for C++, `spec/rust/build.rs` for Rust, `sdk/python/shidou_sdk/_spec.py` for
  Python) or consumes a pre-generated package.
