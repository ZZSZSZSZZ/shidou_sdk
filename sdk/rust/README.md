# Shidou Rust SDK (`shidou-sdk` / `shidou_sdk`)

Rust 1.80+ (Edition 2021) client for Shidou v4 gateways. The crate builds on
the generated `shidou_spec` Rust contract (`shidou_spec::{PROTOCOL_MAJOR,
SCHEMA_HASH, SPEC_SEMVER}`), uses `rustls` with `ring` for TLS 1.3 with pin,
`Shidou Device CA` chain and dev-profile TOFU trust, and provides RAII
automatic lease renewal (300 ms default), topic-first streaming, control/query
helpers and the `assets_sha256` model asset cache.

## Dependencies

Third-party crates are limited to the repository license allowlist:

| Crate | Role |
| --- | --- |
| `shidou-spec` (`path = "../../spec/rust"`) | generated contract types, registries and constants |
| `rustls` (`ring`, `std`, `logging`) | TLS 1.3 transport |
| `ring` | SHA-256 digests, ECDSA chain/self-signature verification and TOFU pin checks |
| `base64` | certificate/base64 helpers |
| `hex` | digest formatting |

The host workspace root `Cargo.toml` (generated in exported bundles) defines
the shared workspace package attributes (`version`, `edition`, `rust-version`,
`publish`) consumed by `spec/rust` and `sdk/rust`.

## Build and tests

From the repository root (or exported bundle root):

```bash
cargo build -p shidou-sdk --locked
cargo test -p shidou-sdk --locked
cargo build -p shidou-sdk --examples --locked
cargo deny check licenses
```

The crate provides:

- library `shidou_sdk` (`sdk/rust/src/lib.rs`),
- twelve standalone examples under `sdk/rust/examples/` with no shared helper
  module (`cargo run -p shidou-sdk --example <name> -- --help`),
- unit tests under `sdk/rust/tests/` covering constants, JSON, TLS pinning,
  Device CA/TOFU trust, errors, mapping, and asset manifest verification.

## Usage

### Quick start (`Robot`)

```rust
use shidou_sdk::{GripperOptions, JointMoveOptions, Pose, PoseMoveOptions, Robot};

let robot = Robot::connect("gateway.local")?;
// Also supports ("gateway.local", 7443), ConnectOptions, RobotOptions, or:
// let robot = Robot::builder("gateway.local").port(7443).timeout_s(3.0).connect()?;
println!("{} {} {}", robot.sn(), robot.protocol_major(), robot.schema_hash());

// Managed leases never auto-enable motors: enable explicitly first.
robot.right_arm().enable(None)?;
let res = robot.right_arm().move_joints(
    &[0.1, -0.2, 0.0, 0.4, 0.0, -0.2, 0.0],
    &JointMoveOptions {
        duration_s: 1.0,
        ..JointMoveOptions::default()
    },
)?;
println!("ok={} action_id={}", res.ok, res.action_id);

robot
    .right_arm()
    .move_pose(Pose::xyz(0.35, -0.15, 0.45), &PoseMoveOptions::default())?;
robot.right_arm().stop()?;               // soft stop, stays energized in HOLD
robot.right_arm().enter_damping(2.5)?;   // online damping (0 ms gap in MIT)
let st = robot.right_arm().status()?;
robot.right_arm().safe_disable(1.5, 3.0)?; // soft-landing disable for brakeless arms
println!("{} {}", st.state, st.active_mode);
robot.gripper().enable(None)?;
robot.gripper().open(&GripperOptions {
    side: "right".to_string(),
    ..GripperOptions::default()
})?;
robot.close();
```

### Advanced / low-level API (`RobotClient`)

Use `RobotClient` directly (or `robot.client()`) when you need explicit lease
lifetimes, custom delegation, or low-level RPCs:

```rust
use shidou_sdk::{ConnectOptions, LeaseOptions, RobotClient, SCHEMA_HASH};

let mut options = ConnectOptions::with_host("gateway.local");
// Trust options, highest priority first: cert_path/cert_fingerprint pin,
// device_ca/ca_cert (custom Shidou Device CA chain + CN == sn), tofu, or
// built-in Shidou Device CA with dev-profile TOFU fallback when unset.
options.cache_dir = Some("/var/cache/shidou_assets".into());

let client = RobotClient::connect(options)?;
println!("{} {} {}", client.sn(), client.protocol_major(), SCHEMA_HASH);

let state = client.get_snapshot(5.0)?;

// RAII lease: background renewer runs every 300 ms and releases on drop
{
    let mut lease_options = LeaseOptions::default();
    lease_options.group_mask = Some(shidou_sdk::mapping::group_mask_from_name("right_arm")?);
    let lease = client.acquire_control(lease_options)?;
    client.enable_motion(&lease, 5.0)?;
    // client.set_joint_target(&lease, &target, "right_arm", 5.0)?;
    // Capability discovery & direct two-axis L1 command (MotionLimits + typed target)
    let _caps = client.get_capabilities(5.0)?;
    let _ = client.send_actuators(&lease, "right_arm", &[
        shidou_sdk::ActuatorTarget::Mit {
            motor_id: 8, pos: 0.1, vel: 0.2, kp: 60.0, kd: 2.0, tau_ff: 1.0,
            limits: Some(shidou_sdk::MotionLimits {
                max_vel: Some(2.0), max_accel: Some(12.0), max_torque: Some(10.0),
                ..shidou_sdk::MotionLimits::default()
            }),
        },
    ], None, 5.0)?;
} // lease released and renewal thread stopped here

let assets = client.fetch_model_assets_cached(None, 20.0)?;
println!("cache_hit={} assets_sha256={}", assets.cache_hit, assets.assets_sha256);
```

`publish_joint_target` and `publish_cartesian_target` remain available as
compatibility aliases for `set_joint_target` and `set_cartesian_target`.

Subscriptions are available through the typed helpers `on_global_state`,
`on_motion_summary`, `on_motion_feedback`, `on_nav_pose`, `on_topic` (each takes
a callback) and the raw `subscribe(key_expr, callback, queue_size)`. A raw
subscription created without a callback can be polled with
`Subscription::next_event` or `Subscription::drain`, decoding frames with the
`mapping` helpers; each subscription exposes queue depth, drop and
callback-error counters. Callback delivery and polling compete for the same
bounded queue, so use separate subscriptions when mixing both modes.

## Small examples

`sdk/rust/examples/` contains twelve standalone runnable examples, in order from
simple to advanced. Each file is self-contained with no shared helper module:

| Example | What it shows |
| --- | --- |
| `01_connect.rs` | Connect with `Robot` over TLS 1.3 and print handshake identity |
| `02_query_state.rs` | Read global state, fault summary, readiness, E-STOP flag and `--joints` |
| `03_capabilities.rs` | Model, group modes, `has_brake`, driver info and joint limits (`--group`) |
| `04_subscribe.rs` | Live global state and online motion feedback (callbacks or `--poll`), plus drop stats |
| `05_assets.rs` | Model asset cache: first download, then cache hit (`--cache-dir` optional) |
| `06_robot_motion.rs` | High-level `Robot` facade: `--group`/`--delta`, `action_status` polling, `has_brake`-aware cleanup |
| `07_lease_actuators.rs` | Low-level `RobotClient`: undelegated lease, `--mode`, 50 Hz streaming loop, lease stats |
| `08_cartesian_and_presets.rs` | Named preset + Cartesian pose move inspecting `Result` values |
| `09_gripper_lift_chassis.rs` | Gripper open/close, gentle relative lift target and chassis 250 ms deadman velocity stream |
| `10_modes_and_recovery.rs` | Damping/zero-torque/teach transitions, typed errors, E-STOP and group `clear_fault` recovery |
| `11_impedance_and_servo.rs` | Session-level MIT impedance streaming, Cartesian servo and multi-waypoint trajectories |
| `12_diagnostics_and_faults.rs` | Read-only identity, ownership, gateway, sensors, controllers, actions, fault history and diagnostics |

Connecting for the first time:

```bash
# Connect directly without certificate arguments
cargo run -p shidou-sdk --example 01_connect -- gateway.local

# Pin a gateway certificate
SHIDOU_GATEWAY_CERT_PATH=/path/to/gateway.crt \
  cargo run -p shidou-sdk --example 01_connect -- gateway.local

# Override with a custom Shidou Device CA (SHIDOU_CA_CERT is an alias)
SHIDOU_DEVICE_CA=/path/to/device_ca.crt \
  cargo run -p shidou-sdk --example 01_connect -- gateway.local

# Motion examples run a read-only preflight; pass --allow-motion to move
cargo run -p shidou-sdk --example 06_robot_motion -- \
  gateway.local --group right_arm --delta 0.03 --allow-motion
```

Replace `01_connect` with any of the twelve example names. Each example accepts
optional `HOST` (default `127.0.0.1`) and `--port` (default `7443`). Connect
directly without certificate arguments; override trust at runtime with
`SHIDOU_GATEWAY_CERT_PATH` (pin a gateway certificate) or `SHIDOU_DEVICE_CA`
(custom CA, alias `SHIDOU_CA_CERT`). `02_query_state` adds `--joints`;
`03_capabilities` adds `--group`; `04_subscribe` adds `--poll` and
`--duration SEC`; `05_assets` adds `--https-port` (default `8443`) and optional
`--cache-dir` (defaults to `<temp>/shidou-assets-example`); `06` and `07` add
`--group`, `--delta RAD` and `--allow-motion` (`07` also adds
`--mode MIT|CSP|PP`); `08` adds `--group`, `--preset` and `--allow-motion`;
`09` adds `--subsystem` and `--allow-motion`; `10` adds `--group`,
`--allow-motion` and `--demo-estop-recovery`; `11` adds `--group`,
`--mode joints|servo|waypoints`, `--delta RAD` and `--allow-motion`; `12` adds
`--fault-limit N`. Run any example with `--help` for its usage. Exit codes are
`0` for success, dry run or skip, `2` for invalid arguments, and `1` for
SDK/runtime errors.

`01_connect` through `05_assets` and `12_diagnostics_and_faults` always connect
as a read-only `viewer` and never acquire leases or enable motors. `06` through
`11` first run a read-only preflight. Without `--allow-motion` they print a
dry-run line and exit 0 without enabling. If the target group is missing or the
robot is in a stop/fault state, they print `Skipped: ...` and exit 0. With
`--allow-motion` they always clean up (damping soft-landing on brakeless
arms/grippers when supported, direct disable on braked arms and lift, stop +
disable on chassis), release leases and close the connection.

Public enum label helpers `system_health_name`, `system_mode_name`,
`group_state_name` and `control_mode_name` are re-exported from `shidou_sdk`.
`stop_before_release = true` calls `shidou/rpc/control/stop` to soft-stop each
leased group into `HOLD` before releasing (it never commands zero).

## Behavior notes

- **Handshake**: `RobotClient::connect` sends `hello` with the spec protocol
  major and schema hash, validates `hello_ack`, and returns a deterministic
  protocol-mismatch error (with expected major/hash accessors) on an
  incompatible gateway. Overrides on `ConnectOptions` exist for tests only.
- **TLS trust**: `cert_path` accepts PEM or raw DER; `cert_fingerprint` accepts
  hex with optional `sha256:` prefix and separators. A pin mismatch is reported
  as a TLS pin error. Without a pin, explicit `device_ca`/`ca_cert` verifies a
  custom `Shidou Device CA` signature chain and requires leaf
  `CN == hello_ack.sn`, independent of the connection IP (falling back to dev
  TOFU only when `allow_dev_tofu` is true or `SHIDOU_TLS_ALLOW_DEV_TOFU=1`).
  Explicit `tofu`/`trust_on_first_use` accepts only a valid self-signed leaf
  with `CN == sn`, `profile == "dev"` and TOFU pinning in `tofu_store`
  (`SHIDOU_TOFU_STORE`/`SHIDOU_KNOWN_HOSTS`, default
  `<cache_dir>/tofu_pins.json`). When no explicit pin, CA or TOFU option/env
  var is set, the SDK defaults to the embedded public `Shidou Device CA` root
  certificate (no private key is shipped) with automatic dev-profile TOFU
  fallback for unprovisioned `dev` boards; `prod` self-signed leaves and
  unknown CA chains are always rejected. Env fallbacks include
  `SHIDOU_GATEWAY_CERT_PATH`,
  `SHIDOU_DEVICE_CA`/`SHIDOU_CA_CERT`/`SHIDOU_DEVICE_CA_CERT` and
  `SHIDOU_TLS_TOFU`. HTTPS asset requests validate `X-Shidou-Sn` and
  `X-Shidou-Profile` against the leaf.
- **Leases**: `LeaseGuard` owns a background renewal thread (default 0.3 s),
  exposes `renewals`, `renew_errors`, `reacquisitions`, `last_remaining_ms`
  and `last_renew_error`, and supports `refresh()` and `release()`.
  `stop_before_release = true` calls `shidou/rpc/control/stop` to soft-stop each
  leased group into `HOLD` before releasing (it never commands zero).
- **Streaming**: bounded per-subscription queues drop oldest frames on
  overflow instead of blocking the transport reader.
- **Asset cache**: verify-then-promote cache under
  `<cache_dir>/<assets_sha256>/`; a valid cache hit downloads nothing and
  returns quickly on reconnect. `ConnectOptions::cache_dir` must be set,
  otherwise `fetch_model_assets_cached` returns `Error::Asset`.

## Limitations

- Off-board host SDK only; not part of the board-side runtime.
- TLS 1.3 with pin, factory `Shidou Device CA` chain and dev-profile TOFU
  trust; no client certificates or passwords.
- `discover()` returns an empty list in this build; connect directly by
  host/port.
- `cargo build` in an exported bundle resolves dependencies from crates.io;
  no vendored crate registry or `Cargo.lock` is shipped in the bundle.
- Callbacks run on the subscription thread; keep them short. Polling requires a
  raw subscription (`subscribe(..., None, queue_size)` + `next_event()` /
  `drain()`), because the typed `on_*` helpers take a callback.
