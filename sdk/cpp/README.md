# Shidou C++20 Client SDK (`shidou_sdk`)

Host-side C++20 library for Shidou v4 gateways: TLS 1.3 transport with
certificate pin, `Shidou Device CA` chain and dev-profile TOFU trust, strict
protocol-major handshake validation, RAII automatic lease renewal, topic-first
streaming, control/query helpers and model asset caching keyed by
`assets_sha256`. The library is built on the generated `shidou_spec` C++
contract (`shidou::v1::kProtocolMajor`, `kSchemaHash`, `kSpecSemver`).

## Requirements

- C++20 compiler (GCC 12.2+, Clang 16+, or MinGW-w64 GCC on Windows)
- CMake 3.25+ and Ninja
- OpenSSL 3.x (SSL + Crypto); discovered through `SHIDOU_OPENSSL_ROOT`,
  `OPENSSL_DIR`, `OPENSSL_ROOT_DIR`, `CMAKE_PREFIX_PATH`, or a MinGW
  `<prefix>/opt` layout
- Python 3 with PyYAML for `spec/scripts/gen_contracts.py` code generation

On RK3576 board builds (`SHIDOU_TARGET_RK3576`) the CMake directory skips
itself: the SDK is an off-board artifact only.

## Build and tests

From the repository root (or an exported bundle root):

```bash
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/host --target shidou_sdk_cpp_tests \
  shidou_sdk_cpp_example_01_connect shidou_sdk_cpp_example_02_query_state \
  shidou_sdk_cpp_example_03_capabilities shidou_sdk_cpp_example_04_subscribe \
  shidou_sdk_cpp_example_05_assets shidou_sdk_cpp_example_06_robot_motion \
  shidou_sdk_cpp_example_07_lease_actuators shidou_sdk_cpp_example_08_cartesian_and_presets \
  shidou_sdk_cpp_example_09_gripper_lift_chassis shidou_sdk_cpp_example_10_modes_and_recovery \
  shidou_sdk_cpp_example_11_impedance_and_servo shidou_sdk_cpp_example_12_diagnostics_and_faults
ctest --test-dir build/host --output-on-failure -R shidou_sdk_cpp_unit
```

Targets:

| Target | Purpose |
| --- | --- |
| `shidou_sdk` | static client library |
| `shidou_sdk_cpp_example_<name>` | standalone examples in `examples/` (`01_connect` through `12_diagnostics_and_faults`) |
| `shidou_sdk_cpp_tests` | unit tests registered as CTest `shidou_sdk_cpp_unit` |

## Usage

### Quick start (`Robot`)

```cpp
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

auto bot = Robot::connect("gateway.local");

// Managed leases never auto-enable motors: enable explicitly first.
bot->right_arm().enable();
CommandResult res = bot->right_arm().move_joints(
    {0.1, -0.2, 0.0, 0.4, 0.0, -0.2, 0.0},
    JointMoveOptions{.duration_s = 1.0});

bot->right_arm().move_pose(Pose{0.35, -0.15, 0.45});
bot->right_arm().stop();                 // soft stop, stays energized in HOLD
bot->right_arm().set_mode("damping");    // online damping (0 ms gap in MIT)
GroupStatus st = bot->right_arm().status();
bot->right_arm().safe_disable(1.5, 3.0); // soft-landing disable for brakeless arms
bot->gripper().enable();
bot->gripper().open(GripperOptions{.side = "right"});

// Return-value error handling without exceptions (variadic opt::* helpers):
auto checked = Robot::connect(
    "gateway.local", 7443,
    opt::timeout_s(3.0),
    opt::lease_ttl_ms(2000),
    opt::throw_on_error(false));
if (CommandResult enable_res = checked->right_arm().enable(); !enable_res.ok) {
  // inspect enable_res.code and enable_res.message
}
checked->close();
```

### Advanced / low-level API (`RobotClient`)

Use `RobotClient` directly (or `bot->client()`) for explicit lease lifetimes,
custom delegation, and low-level RPCs:

```cpp
#include "shidou_sdk/client.hpp"

using namespace shidou::sdk;

ConnectOptions options;
options.host = "gateway.local";
// Trust, highest priority first: cert_path/cert_fingerprint pin,
// device_ca/ca_cert (custom Shidou Device CA chain + CN == sn), tofu, or
// built-in Shidou Device CA with dev-profile TOFU fallback when unset.
options.cache_dir = "/var/cache/shidou_assets";

auto client = RobotClient::connect(options);

// Topic-first telemetry subscription (callback optional; poll with next_message)
auto state_sub = client->on_global_state();
auto summary_sub = client->on_motion_summary();

// RAII lease: renews every 300 ms while alive, releases on scope exit
{
  LeaseOptions lease_options;
  lease_options.group_mask = kGroupWholeBody;
  auto lease = client->acquire_control(lease_options);

  client->enable_motion(*lease);

  shidou::v1::JointAngleTarget target;
  target.planning_group = "right_arm";
  target.joint_names = {"right_arm_joint_1", "right_arm_joint_2"};
  target.positions = {0.1, -0.2};
  target.max_vel = {0.5, 0.5};
  target.max_accel = {1.0, 1.0};
  target.duration_sec = 0.2;
  client->set_joint_target(*lease, target, "right_arm");
  // Capability discovery & direct two-axis L1 command (MotionLimits + typed target)
  auto caps = client->get_capabilities();
  RobotClient::MotionLimits lim{.max_vel = 2.0, .max_accel = 12.0, .max_torque = 10.0};
  client->send_actuators(*lease, "right_arm", {
      RobotClient::ActuatorTarget::mit(8, 0.1, 60.0, 2.0, 0.2, 1.0, lim),
  });
}

// Asset cache: verified reuse of <cache_dir>/<assets_sha256>/ without download
AssetSyncResult assets = client->fetch_model_assets_cached();
bool reused = assets.cache_hit;
```

`publish_joint_target` and `publish_cartesian_target` remain available as
compatibility aliases for `set_joint_target` and `set_cartesian_target`.

Key headers live in `include/shidou_sdk/`:

- `robot.hpp`: `Robot`, `ArmController`, `GripperController`, `LiftController`,
  `ChassisController`, `CommandResult`, `Pose`, `RobotOptions`.
- `client.hpp`: `RobotClient`, `ConnectOptions`, `LeaseOptions`, `LeaseGuard`, group mask constants.
- `subscription.hpp`: `Subscription<T>` with bounded queue and drop counters.
- `assets.hpp`: `AssetManifest`, `AssetSyncResult`.
- `errors.hpp`: `SdkError`, `HandshakeError`, `ProtocolMismatchError`,
  `StatusError`, `TlsPinError`, `ConnectionClosedError`, `TimeoutError`, `AssetError`.
- `json.hpp`: lightweight JSON value/parser/serializer and base64 helpers.
- `transport.hpp`: TLS transport, `ConnectionTrustOptions`, and frame connection primitives.

Internal helpers under `src/` (`tls.hpp`, `mapping.hpp`, `assets_internal.hpp`)
hold certificate pin/Device CA/TOFU verification, contract-to-wire mapping and
cache internals.

## Small examples

`examples/` contains twelve standalone runnable examples, in order from simple
to advanced. Each file is self-contained with no shared helper header and has
its own CMake target `shidou_sdk_cpp_example_<name>`:

| Example | What it shows |
| --- | --- |
| `01_connect.cpp` | Connect with `Robot` over TLS 1.3 and print handshake identity |
| `02_query_state.cpp` | Read global state, fault summary, readiness, E-STOP flag and `--joints` |
| `03_capabilities.cpp` | Model, group modes, `has_brake`, driver info and joint limits (`--group`) |
| `04_subscribe.cpp` | Live global state and online motion feedback (callbacks or `--poll`), plus drop stats |
| `05_assets.cpp` | Model asset cache: first download, then cache hit (`--cache-dir` optional) |
| `06_robot_motion.cpp` | High-level `Robot` facade: `--group`/`--delta`, `action_status` polling, `has_brake`-aware cleanup |
| `07_lease_actuators.cpp` | Low-level `RobotClient`: undelegated lease, `--mode`, 50 Hz streaming loop, lease stats |
| `08_cartesian_and_presets.cpp` | Named preset + Cartesian pose move using non-throwing `CommandResult` checks |
| `09_gripper_lift_chassis.cpp` | Gripper open/close, gentle relative lift target and chassis 250 ms deadman velocity stream |
| `10_modes_and_recovery.cpp` | Damping/zero-torque/teach transitions, typed errors, E-STOP and group `clear_fault` recovery |
| `11_impedance_and_servo.cpp` | Session-level MIT impedance streaming, Cartesian servo and multi-waypoint trajectories |
| `12_diagnostics_and_faults.cpp` | Read-only identity, ownership, gateway, sensors, controllers, actions, fault history and diagnostics |

Connecting for the first time:

```bash
# Connect directly without certificate arguments
./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local

# Pin a gateway certificate
SHIDOU_GATEWAY_CERT_PATH=/path/to/gateway.crt \
  ./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local

# Override with a custom Shidou Device CA (SHIDOU_CA_CERT is an alias)
SHIDOU_DEVICE_CA=/path/to/device_ca.crt \
  ./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local

# Motion examples run a read-only preflight; pass --allow-motion to move
./build/host/bin/shidou_sdk_cpp_example_06_robot_motion \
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
`group_state_name` and `control_mode_name` are declared in `shidou_sdk/client.hpp`.
`stop_before_release = true` invokes `shidou/rpc/control/stop` to soft-stop each
leased group into `HOLD` before releasing the lease (it never commands zero).

## Behavior notes

- **Handshake**: `connect()` sends `hello` with the SDK's protocol major and
  schema hash and validates `hello_ack` against the compiled spec constants; an
  incompatible protocol major throws `ProtocolMismatchError` before any
  subscription or lease exists. `ConnectOptions::protocol_major` and
  `schema_hash` overrides exist for rejection tests only.
- **TLS trust**: supply a certificate path or DER SHA-256 fingerprint for
  pinning; when both are present the loaded certificate must match the
  fingerprint. Without a pin, explicit `device_ca`/`ca_cert` validates a custom
  `Shidou Device CA` signature chain with OpenSSL and requires leaf
  `CN == hello_ack.sn`, independent of the connection IP (falling back to dev
  TOFU only when `allow_dev_tofu` is true or `SHIDOU_TLS_ALLOW_DEV_TOFU=1`).
  Explicit `tofu`/`trust_on_first_use` accepts only a valid self-signed leaf
  with `CN == sn`, `profile == "dev"` and TOFU pinning in `tofu_store`
  (`SHIDOU_TOFU_STORE`/`SHIDOU_KNOWN_HOSTS`, default
  `<cache_dir>/tofu_pins.json`). When no explicit pin, CA or TOFU option/env
  var is set, the SDK defaults to the embedded public `Shidou Device CA` root
  certificate (no private key is shipped) with automatic dev-profile TOFU
  fallback for unprovisioned `dev` boards; `prod` self-signed leaves and
  unknown CA chains are rejected. Env fallbacks include
  `SHIDOU_GATEWAY_CERT_PATH`,
  `SHIDOU_DEVICE_CA`/`SHIDOU_CA_CERT`/`SHIDOU_DEVICE_CA_CERT` and
  `SHIDOU_TLS_TOFU`. HTTPS asset requests validate `X-Shidou-Sn` and
  `X-Shidou-Profile` against the leaf, and altered pins or CN mismatches raise
  `TlsPinError`.
- **Leases**: the guard runs a background renewer at `renew_interval_s`
  (default 0.3 s) and releases in its destructor. `refresh()` renews
  immediately; `release()` stops renewal and releases the gateway lease.
  `stop_before_release = true` calls `shidou/rpc/control/stop` to soft-stop each
  leased group into `HOLD` before releasing (it never commands zero).
- **Subscriptions**: each subscription is bounded (`queue_size`, default from
  `ConnectOptions::queue_size`); the oldest frame is dropped when full and
  `received`/`dropped`/`max_queue_depth`/`callback_errors` stay observable.
  Callback delivery and polling (`next_message()`) compete for the same queue;
  use separate subscriptions when mixing both modes.
- **Asset cache**: files are downloaded over the HTTPS asset plane into a
  staging directory, verified individually and against the aggregate
  `assets_sha256`, then promoted atomically. A verified cache hit performs no
  downloads. `cache_dir` must be non-empty, otherwise `fetch_model_assets_cached()`
  throws `AssetError`.

## Limitations

- Off-board host SDK only; no board target wiring and no ROS 2 dependencies.
- TLS 1.3 with pin, factory `Shidou Device CA` chain and dev-profile TOFU trust
  (no client certificates or passwords).
- The library links OpenSSL dynamically by default; Windows builds copy the
  required runtime DLLs next to the example and unit-test executables.
- `discover()` is a stub returning no entries in this build; connect directly
  by host/port.
- A subscription callback runs on the per-subscription thread; keep callbacks
  short. Callback delivery and polling (`next_message()`) share one queue, so
  use separate subscriptions when mixing both modes.
