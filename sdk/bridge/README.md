# Off-Board Ecosystem Protocol Bridge (`shidou_bridge`)

Host-side C++20 bridge that exposes a Shidou v4 gateway to external ROS 2 and
Zenoh clients through pluggable protocol adapters. Everything that touches the
robot flows through `shidou_sdk` over TLS 1.3 to `shidou_gateway:7443`, so the
bridge owns no hardware, never bypasses leases, and stays completely off the
RK3576 board image.

The bridge has two adapter identities with a shared runtime:

| Adapter | Default namespace | External shape | Default transport |
| --- | --- | --- | --- |
| `ros2` | `/<sn_snake>` | ROS 2-style message fields and topic names | simulator loopback JSON-lines |
| `zenoh_ext` | `<sn_snake>` | external Zenoh-style key expressions with JSON payloads | simulator loopback JSON-lines |

`--adapter all` runs both adapters in one process on separate loopback ports.
All external namespaces are derived from the canonical serial reported by the
gateway handshake, so two bridges connected to two gateways never share topic
names, action names, goal IDs, or leases.

## Board zero-ROS-2 guarantee

The RK3576 on-board product is 100% free of ROS 2 headers, libraries, packages,
and runtime dependencies. This is enforced by build structure and verified by an
automated audit:

- `sdk/bridge/CMakeLists.txt` returns before declaring any option, package
  lookup, library, executable, or test when `SHIDOU_TARGET_RK3576` is set. The
  `rk3576` and `rk3576-debug` presets select the cross toolchain that sets
  `SHIDOU_TARGET_RK3576=ON`, so the bridge is never part of a board build.
- The seven board services (`shidou_safety`, `shidou_motion`, `shidou_sensor`,
  `shidou_control`, `shidou_telemetry`, `shidou_sys`, `shidou_gateway`) are the
  only entries in `services/CMakeLists.txt` and
  `manifests/services.manifest.yaml`. None of them links `shidou_bridge`.
- `SHIDOU_BRIDGE_WITH_ROS2` and `SHIDOU_BRIDGE_WITH_ZENOH_C` default to `OFF`.
  The default host build compiles `src/ros2_adapter.cpp` and
  `src/zenoh_ext_adapter.cpp` with no ROS 2 or Zenoh-C include directories, no
  linked transport libraries, and both compile definitions set to `0`.
- The default `Ros2Adapter` and `ZenohExtAdapter` implementations use only the
  local simulator loopback transport and `shidou_sdk`. Their default translation
  units (`src/ros2_adapter.cpp`, `src/zenoh_ext_adapter.cpp`) include only
  project headers and return `nullptr` from the real transport factories.
- The real providers live in `src/ros2_real.cpp` and `src/zenoh_real.cpp`.
  They are excluded from the default source list and are compiled only when the
  matching opt-in CMake option is enabled.
- Board sources are scanned by `tests/bridge/test_board_zero_ros2.py` together
  with the RK3576 preset and toolchain, board service manifests, `Cargo.lock`
  and workspace manifests, host compile commands, `CMakeCache.txt`, and built
  artifacts. The audit asserts zero ROS 2 references outside the off-board
  bridge tree and markdown documentation.
- The bridge's default build adds no third-party dependency beyond `shidou_sdk`
  (which already requires OpenSSL 3.x), `shidou_spec`, and `Threads`. No copyleft
  component is introduced by the bridge.

The real ROS 2 and Zenoh-C transports are opt-in, off-board-only providers in
`src/ros2_real.cpp` and `src/zenoh_real.cpp`. They must never be added to board
targets, board manifests, or the RK3576 preset.

## Architecture

```text
external ROS 2-style client          external Zenoh-style client
            |                                      |
    JSON-lines or real transport          JSON-lines or real transport
            v                                      v
    Ros2Adapter (loopback or ros2_real) ZenohExtAdapter (loopback or zenoh_real)
        (namespace /<sn_snake>)             (namespace <sn_snake>)
            \                                      /
             +------------ IBridgeAdapter --------+
                                  |
                          ICommandSink commands
                                  |
                         BridgeRuntime (C++20)
                    |-- telemetry fan-out from shidou_sdk
                    |-- per-group delegated LeaseGuard cache
                    |-- chassis velocity safety watchdog worker
                    |-- follow_cartesian action state machine
                    |
                    v
        shidou_sdk::RobotClient (TLS 1.3, certificate pinning)
                    |
                    v
        shidou_gateway:7443  (board network boundary)
```

Key properties:

- One `BridgeRuntime` owns one `shidou_sdk::RobotClient` and dispatches every
  external command through `ICommandSink`. Adapters never call hardware or
  gateway RPCs directly; they validate and translate external frames into sink
  calls.
- The runtime subscribes to `MotionSummary`, `RobotGlobalState`, `NavPoseState`,
  and `shidou/sensor/lidar/points` through the SDK, then fans snapshots out to
  every enabled adapter. Each adapter applies its own style and namespace.
- Commands acquire a delegated `CSP` lease for the target group and reuse it for
  the bridge lifetime. A `chassis` safety watchdog worker sends one zero-velocity stop
  when a non-zero `cmd_vel` burst times out. Shutdown sends a final zero stop
  and releases every lease.
- `follow_cartesian` is implemented as a bridge-side action state machine. The
  runtime forwards the goal through `shidou_sdk`, correlates the gateway
  `action_id`, subscribes to `shidou/telemetry/action/<action_id>` when the
  gateway returns a real action ID, and falls back to a deterministic simulated
  timeline otherwise.

## Source layout and targets

```text
sdk/bridge/
├── CMakeLists.txt
├── README.md
├── include/shidou_bridge/
│   ├── bridge.hpp          IBridgeAdapter, ICommandSink, BridgeRuntime, snapshots
│   ├── codec.hpp           ROS 2-style and Zenoh-style payload codecs
│   ├── config.hpp          BridgeConfig, CLI and JSON config parsing
│   ├── sim_loopback.hpp    LoopbackServer and topic matching
│   └── sn.hpp              SHIDOU-SN-v2/v1 validation and namespace helpers
├── src/
│   ├── adapter_internal.hpp
│   ├── bridge.cpp          runtime, leases, telemetry, actions, safety watchdog
│   ├── codec.cpp           telemetry serialization and command parsers
│   ├── config.cpp          CLI flags, defaults, validation, usage text
│   ├── loopback_adapter.cpp
│   ├── loopback_adapter.hpp
│   ├── main.cpp            shidou_bridge executable and READY/shutdown output
│   ├── ros2_adapter.cpp    Ros2Adapter factory and real-transport dispatch
│   ├── ros2_real.cpp       opt-in rclcpp provider for Ros2Adapter
│   ├── sim_loopback.cpp    TCP JSON-lines transport
│   ├── sn.cpp              serial normalization and namespace derivation
│   ├── zenoh_ext_adapter.cpp
│   └── zenoh_real.cpp      opt-in zenoh-c provider for ZenohExtAdapter
└── tests/test_bridge.cpp   C++ unit tests
```

| Target | Kind | Purpose |
| --- | --- | --- |
| `shidou_bridge_core` | static library | adapters, codec, config, runtime, SN helpers |
| `shidou_bridge` | executable | host bridge process, output in `${CMAKE_BINARY_DIR}/bin` |
| `shidou_bridge_tests` | executable | C++ unit tests, CTest name `shidou_bridge_cpp_unit` |

## Build and test

Requirements: C++20 compiler (GCC 12.2+, Clang 16+, or MinGW-w64 GCC on
Windows), CMake 3.25+, Ninja, OpenSSL 3.x (found by `shidou_sdk`), Python 3 with
PyYAML for contract generation, and a Rust toolchain for the simulated gateway
used by the integration tests. No ROS 2 installation is required for the default
build or for any test in this repository.

```bash
cmake --preset host
cmake --build --preset host --target shidou_bridge shidou_bridge_tests
ctest --test-dir build/host --output-on-failure -R shidou_bridge_cpp_unit
```

The `host` preset exports `build/host/compile_commands.json`, which the board
audit reads. To compile the optional real transports off-board:

```bash
cmake --preset host -DSHIDOU_BRIDGE_WITH_ROS2=ON
cmake --preset host -DSHIDOU_BRIDGE_WITH_ZENOH_C=ON
```

Both options default to `OFF`. When enabled, CMake appends the shipped provider
`src/ros2_real.cpp` (requiring `rclcpp`, `sensor_msgs`, `nav_msgs`,
`geometry_msgs`, `std_msgs`, `tf2_msgs`, `rosidl_default_runtime`, and
`rclcpp_action`) or `src/zenoh_real.cpp` (requiring `zenoh-c` 1.x with the
`zenohc` CMake package and header `<zenoh.h>`). The providers are not exercised
by the default host build, the board build, or repository tests and CI because
those toolchains are not installed there. See
[Real ROS 2 and external Zenoh providers](#real-ros-2-and-external-zenoh-providers).
The board build never evaluates these options.

Run the Python bridge suite from the repository root:

```bash
python -m unittest discover -s tests/bridge -p "test_*.py" -v
```

`tests/bridge/_support.py` rebuilds `shidou_bridge` when its sources are newer
than the binary, starts real `shidou_gateway --backend=sim` processes, and
speaks the simulator loopback protocol. Set `SHIDOU_BRIDGE_SKIP_BUILD=1` to use
an existing binary without rebuilding. Tests generate temporary certificates and
keys at runtime; no private key, certificate, or binary is committed.

## Command-line interface and configuration

```text
Usage: shidou_bridge [options]
```

| Flag | Default | Meaning |
| --- | --- | --- |
| `--config <path>` | none | load JSON configuration file |
| `--backend <sim\|ros2\|zenoh_ext>` | `sim` | external transport backend; `ros2`/`zenoh_ext` require the matching adapter and opt-in build |
| `--adapter <all\|ros2\|zenoh_ext>` | `all` | enabled adapter set |
| `--sn <SHIDOU-SN-v2\|v1>` | gateway serial | expected canonical serial (new boards use `SHIDOU-SN-v2`, legacy `SHIDOU-SN-v1` accepted); normalized and checked against the gateway handshake |
| `--host <host>` | `127.0.0.1` | gateway host |
| `--port <port>` | `7443` | gateway TLS port |
| `--https-port <port>` | `8443` | gateway HTTPS asset port |
| `--cert-path <path>` | none | pinned gateway certificate (DER or PEM) |
| `--cert-fingerprint <hex>` | none | pinned certificate SHA-256 fingerprint |
| `--sim-host <host>` | `127.0.0.1` | loopback transport bind host |
| `--sim-port <port>` | `0` | loopback bind port; `0` selects an ephemeral port per adapter |
| `--zenoh-prefix <prefix>` | `<sn_snake>` | external Zenoh key expression prefix override |
| `--lidar-rate-hz <hz>` | `5` | LiDAR fan-out rate limit; range `(0, 1000]` |
| `--cmd-vel-watchdog-ms <ms>` | `250` | chassis velocity safety watchdog timeout (legacy alias: `--cmd-vel-deadman-ms`) |
| `--lease-ttl-ms <ms>` | `1000` | delegated lease TTL; minimum `100`, gateway clamps to its own bounds |
| `--lease-renew-interval-s <s>` | `0.3` | lease renewal interval; range `(0, 60)` |
| `--action-sim-duration-ms <ms>` | `400` | fallback action completion duration when no upstream action ID is returned |
| `--action-sim-interval-ms <ms>` | `80` | fallback feedback tick; must be positive when duration is positive |
| `--connect-timeout-s <s>` | `5` | gateway connect timeout; range `(0, 120]` |
| `--duration-ms <ms>` | none | exit automatically after the given duration |
| `--sim-transport` / `--no-sim-transport` | `--sim-transport` | toggle the simulator loopback transport; `--backend=sim` requires it |
| `--verbose` | off | emit verbose logging |
| `--help`, `-h` | | print usage and exit `0` |

Flags accept both `--flag value` and `--flag=value`. `--config` is scanned first
so explicit flags override file values regardless of order. A JSON configuration
file must be an object and rejects unknown keys and wrong value types. Valid
keys are:

```json
{
  "backend": "sim",
  "adapter": "all",
  "sn": "SD-7K4M-9P2X-8C",
  "host": "127.0.0.1",
  "port": 7443,
  "https_port": 8443,
  "cert_path": "/path/to/gateway.crt",
  "cert_fingerprint": "<sha256 hex>",
  "sim_host": "127.0.0.1",
  "sim_port": 0,
  "zenoh_prefix": "sd_7k4m_9p2x_8c",
  "lidar_rate_hz": 5.0,
  "cmd_vel_watchdog_ms": 250,
  "lease_ttl_ms": 1000,
  "lease_renew_interval_s": 0.3,
  "action_sim_duration_ms": 400,
  "action_sim_interval_ms": 80,
  "connect_timeout_s": 5.0,
  "sim_transport": true,
  "verbose": false
}
```

`run_duration_ms` is optional; when present it must be positive. Omit optional
keys instead of using `null`.

On successful startup the process prints one single-line JSON record to stdout:

```text
READY {"type":"ready","ready":true,"backend":"sim","adapter":"all","sn":"SD-7K4M-9P2X-8C","snake":"sd_7k4m_9p2x_8c","namespace":"/sd_7k4m_9p2x_8c","ros2_namespace":"/sd_7k4m_9p2x_8c","zenoh_namespace":"sd_7k4m_9p2x_8c","gateway":{"host":"127.0.0.1","port":7443,"https_port":8443},"adapters":{"ros2":{"name":"ros2","transport":"sim","host":"127.0.0.1","port":51234,"namespace":"/sd_7k4m_9p2x_8c","stats":{...}},"zenoh_ext":{"name":"zenoh_ext","transport":"sim","host":"127.0.0.1","port":51235,"namespace":"sd_7k4m_9p2x_8c","prefix":"sd_7k4m_9p2x_8c","stats":{...}}}}
```

`SIGINT`, `SIGTERM`, and (on Windows) `SIGBREAK`, or a loopback `shutdown`
request, stop the adapters, stop the worker, release all leases, and print:

```text
{"type":"shutdown","ok":true,"sn":"SD-7K4M-9P2X-8C","stats":{...}}
```

Startup and configuration errors are single-line JSON on stderr:

```json
{"type":"error","ok":false,"code":"config_error","message":"..."}
```

| Exit code | Meaning |
| --- | --- |
| `0` | normal shutdown or `--help` |
| `1` | gateway connection, serial mismatch, or bridge startup failure (`bridge_error`) |
| `2` | CLI/config validation failure, invalid sn, unknown adapter, or unavailable requested real backend |

Errors carry stable codes: `config_error`, `sn_error`, `adapter_error`,
`bridge_error`, and `startup_error`. A configured `--sn` that normalizes to a
different value than the gateway handshake serial is rejected during startup
with `bridge_error` naming both serials.

## Canonical serial and namespace isolation

`shidou_bridge` normalizes every serial through the `SHIDOU-SN-v2` (primary)
and legacy `SHIDOU-SN-v1` rules in `include/shidou_bridge/sn.hpp`:

- canonical `SHIDOU-SN-v2` form is 15 characters: `SD-<R4>-<R4>-<R1><CHK1>`;
  legacy `SHIDOU-SN-v1` is 17 characters: `SD-<MODEL2><CFG1>-<YYMM4>-<SEQ4><CHK1>`
- surrounding ASCII whitespace is trimmed and ASCII letters are upper-cased
- a canonical dashed serial is accepted after Crockford Base32 alphabet and
  weighted Mod-32 check-character validation; compact serials are also accepted:
  10 characters wrap as v2 `SD-<0..4>-<4..8>-<8..10>`, 12 characters are tried
  as both a `SD`-prefixed v2 candidate and a v1 candidate (rejected as
  ambiguous if both validate), 14 `SD`-prefixed characters wrap as v1, and any
  other shape is rejected
- invalid input is rejected with `SnError` / `config_error` before startup

| Canonical `sn` | Snake / Zenoh prefix | ROS 2 namespace |
| --- | --- | --- |
| `SD-7K4M-9P2X-8C` | `sd_7k4m_9p2x_8c` | `/sd_7k4m_9p2x_8c` |
| `SD-S1A-2612-00425` (legacy v1) | `sd_s1a_2612_00425` | `/sd_s1a_2612_00425` |

Namespace rules:

- ROS 2 topics are always `/<sn_snake>/<relative>`; the Zenoh external prefix is
  `<sn_snake>/<relative>`.
- `--zenoh-prefix` overrides only the Zenoh prefix. Leading and trailing
  whitespace and `/` are stripped; segments may contain only ASCII letters,
  digits, `_`, `-`, and `.`; empty segments and wildcard characters are
  rejected.
- Every external topic, subscription pattern, publish target, and action name
  must begin with `<namespace>/`. Anything else returns `namespace_mismatch`.
- Subscription patterns may use `*` for exactly one segment and a trailing `**`
  for one or more remaining segments. Embedded wildcards and non-trailing `**`
  are rejected as `invalid_topic`. Publish targets must not contain wildcards
  (`wildcard_not_allowed`).
- Each bridge process binds one gateway serial. To bridge multiple robots, run
  one gateway and one bridge per robot on distinct gateway and loopback ports.
  Because namespaces derive from the canonical serial, subscribers and
  publishers from one robot namespace cannot observe or command another robot.

## External protocol adapters

### Adapter interface

`include/shidou_bridge/bridge.hpp` defines the seam:

```cpp
class IBridgeAdapter {
 public:
  virtual ~IBridgeAdapter() = default;

  virtual std::string name() const = 0;
  virtual std::string namespace_prefix() const = 0;
  virtual std::string transport_kind() const = 0;

  virtual void init(const BridgeConfig& config, sdk::RobotClient& client) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;

  virtual void publish_joint_states(const JointStateSnapshot& state) = 0;
  virtual void publish_odom(const OdomSnapshot& odom) = 0;
  virtual void publish_lidar_points(const sdk::Json& payload) = 0;
  virtual void publish_system_state(const SystemStateSnapshot& state) = 0;
  virtual void publish_action_update(const ActionUpdate& update) = 0;

  virtual sdk::Json stats() const = 0;
  virtual std::uint16_t sim_port() const { return 0; }

  void bind_commands(ICommandSink* sink) { commands_ = sink; }
};
```

Lifecycle and ownership:

- `Ros2Adapter` (concrete class built by `make_ros2_adapter()`) and
  `ZenohExtAdapter` (`make_zenoh_ext_adapter()`) are thin facades selecting the
  simulator loopback implementation when `backend == "sim"`, or the real factory
  when `backend` names that adapter.
- `BridgeRuntime::add_adapter()` accepts adapters before `start()`. On `start()`
  the runtime connects to the gateway, validates the serial, calls
  `bind_commands(this)`, then `init(config, *client)` for each adapter, then
  `start()` for each adapter, and finally attaches telemetry subscriptions and
  the worker thread. The adapter config carries the canonical `sn`, resolved
  ROS 2 namespace, and Zenoh prefix.
- On stop, adapters stop in reverse order, the action/watchdog worker is joined,
  telemetry and action subscriptions are closed, a pending chassis motion gets
  a zero-velocity stop, and every lease is released. All callbacks and the
  worker are joined before `stop()` returns. Adapter destructors are safe after
  partial startup.
- `ICommandSink` is the only write path: `publish_joint_target`,
  `publish_cartesian_target`, `command_chassis_velocity`,
  `send_follow_cartesian`, `cancel_follow_cartesian`, `bridge_stats`, and
  `request_shutdown`. A sink failure raises `AdapterError(code, message)` to the
  adapter so it can return a stable error frame.
- A custom adapter can be added by declaring its factory in
  `src/adapter_internal.hpp`, defining it in a new translation unit, and
  extending `create_adapter()` in `src/loopback_adapter.cpp` plus the CLI
  `--adapter` validation. Keep any non-standard dependency strictly off-board.

### Telemetry mapping

The runtime publishes the following relative topics under the adapter namespace:

| Relative topic | Source SDK stream | ROS 2-style payload | Zenoh-style payload |
| --- | --- | --- | --- |
| `joint_states` | `MotionSummary` | `header{stamp{sec,nanosec},frame_id:""}`, `name`, `position`, `velocity`, `effort` | `sn`, `stamp_ns`, `names`, `positions`, `velocities`, `efforts` |
| `odom` | `NavPoseState` | `header`, `child_frame_id`, `pose{pose{position,orientation},covariance[36]}`, `twist{twist{linear,angular},covariance[36]}` | `sn`, `stamp_ns`, `frame_id`, `child_frame_id`, `pose{position,orientation}`, `twist{linear,angular}` |
| `tf` | `NavPoseState` | `transforms:[{header,child_frame_id,transform{translation,rotation}}]` (map to base_link) | `sn`, `stamp_ns`, `frame_id`, `child_frame_id`, `transform{translation,rotation}` |
| `lidar/points` | `shidou/sensor/lidar/points` JSON | `header`, `frame_id`, `height`, `width`, `point_count`, PointCloud2-like `fields` (x/y/z), `point_step:12`, `row_step`, `is_bigendian:false`, `is_dense:true`, `points` | `sn`, `stamp_ns`, `frame_id`, `point_count`, `source_points`, `points` |
| `system_state` | `RobotGlobalState` | `header`, `sn`, `hardware_sku`, `system_mode`, `system_health`, `estop_latched`, `joint_count`, `group_count`, `fault_count` | `stamp_ns` in place of `header`, plus the same fields |
| `follow_cartesian/_action/status` | action runtime | `header` or `sn`+`stamp_ns`, `goal_id`, `action_id`, `status`, `progress_pct`, `detail` | same fields with `sn` |
| `follow_cartesian/_action/feedback` | action runtime | same shape as status, progress during execution | same fields with `sn` |
| `follow_cartesian/_action/result` | action runtime | same shape plus `result` object | same fields with `sn` |

Every outbound Zenoh-style payload includes the canonical `sn`. Frame ids are
`map` (or the pose map frame) and `base_link` for odometry and `lidar_link` by
default for LiDAR points. LiDAR fan-out is rate-limited to `lidar_rate_hz`;
frames arriving before the next allowed window are dropped and counted in
`lidar_dropped`.

### Command mapping

Incoming publish frames must target one of these relative topics. `group` is one
of `left_arm`, `right_arm`, `grippers`, `lift`, or `chassis`, normalized to
lower case. Unknown groups fail with `unknown_group`.

| Relative topic | Payload | Response |
| --- | --- | --- |
| `cmd/joint_target/<group>` | object with `name` or `joint_names` or `names`, and `position` or `positions`; optional `max_vel`, `max_accel` (same length), `duration_sec` (>= 0), `sequence` | gateway publish acknowledgement plus `lease_id` and `planning_group` |
| `cmd/cartesian_target/<group>` | object with `target_pose` or `pose`; optional `base_frame` (default `base_link`), `ee_frame` (default `ee_link`), `feedforward_vel`/`feedforward`, `velocity_scale` in `(0, 10]` (default `0.5`), `sequence` | gateway publish acknowledgement plus `lease_id` and `planning_group` |
| `cmd_vel` | `{"linear":{"x":...},"angular":{"z":...}}`; only `linear.x` and `angular.z` may be non-zero, other axes fail with `unsupported_twist` | gateway response plus `forwarded:true`, `linear_x_mps`, `angular_z_rps`, `hold_ms`, `watchdog_ms` (legacy alias: `deadman_ms`), `lease_id` |

Pose objects for Cartesian targets and action goals use
`{"position":{"x":..,"y":..,"z":..},"orientation":{"x":..,"y":..,"z":..,"w":..}}`;
orientation may be a four-element `[x,y,z,w]` array or omitted for identity.

Publishing to a telemetry or action topic from an external client fails with
`read_only_topic`. Unknown relative topics fail with `unknown_topic`. Malformed
payloads fail with `invalid_payload`. Every command is forwarded through
`ICommandSink`; no adapter talks to the gateway or actuators directly.

### `follow_cartesian` action mapping

The only action is `follow_cartesian` at `<namespace>/follow_cartesian`.
Loopback clients use `action_send_goal` and `action_cancel`; the shipped real
adapters accept JSON goal and cancel requests on their middleware-specific
action endpoints and publish status, feedback, and result events as described in
[Real ROS 2 and external Zenoh providers](#real-ros-2-and-external-zenoh-providers).

Goal object:

- `planning_group`: one of the five groups, default `left_arm`
- either a non-empty `waypoints` array (each item needs `pose` or `target_pose`,
  optional `blend_radius_m` >= 0, optional `velocity_scale`) or a single
  `target_pose`/`pose`
- optional `base_frame` (default `base_link`), `ee_frame` (default `ee_link`),
  `velocity_scale` in `(0, 10]` (default `0.5` for waypoints or the single-pose
  goal), `accel_scale` in `(0, 10]` (default `1.0`), `jerk_scale` in `(0, 10]`
  (default `1.0`), `check_env_collision` (default `true`)

Accepted response fields include `accepted:true`, `goal_id`, `action_id`,
`status:"ACCEPTED"`, `planning_group`, `lease_id`, and gateway response details.
If the client omits `goal_id`, the adapter generates
`goal-<adapter>-<sequence>`. Duplicate active goal IDs fail with
`duplicate_goal`; unknown or finished IDs on cancel fail with `unknown_goal`.

Lifecycle and events:

- `ACCEPTED` status is emitted first (`goal accepted`).
- With the simulated gateway the SDK call returns no upstream action ID, so the
  bridge assigns `sim-<goal_id>` and emits `RUNNING` status, periodic feedback
  ticks, then `SUCCEEDED` status and a result after `action_sim_duration_ms`.
- When the gateway returns a real `action_id`, the bridge subscribes to
  `shidou/telemetry/action/<action_id>` and translates upstream `RUNNING`,
  `SUCCEEDED`, `CANCELED`, and `FAILED` updates into status, feedback, and
  result events. Progress is monotonic and capped below 100 until terminal.
- `action_cancel` marks the goal `CANCELED`, emits `CANCELED` status
  (`goal canceled by external client`) and a result with `completed:false`,
  `canceled:true`, `goal_id`, `action_id`, `planning_group`, `waypoint_count`,
  and `state`. The response is
  `{goal_id, action_id, planning_group, canceled:true, status:"CANCELED"}`.
  The bridge also makes a best-effort `shidou/rpc/action/cancel` RPC call.
- Action control reports progress in `progress_pct` (0..100). Result payloads
  carry the final progress and state. Canceling does not release the group
  lease; leases are held for reuse until bridge shutdown.

### Leases, safety watchdog, and lifecycle safety

- The first command for a group acquires a delegated `CSP` lease through
  `RobotClient::acquire_control()` with `display_name="shidou_bridge"`,
  `lease_ttl_ms` (default 1000, gateway clamps to its supported range), and
  `lease_renew_interval_s` (default 0.3). The lease is cached per group and
  reused by joint targets, Cartesian targets, actions, and chassis velocity.
- A lease denial surfaces as `lease_denied`; no command is sent without a valid
  lease. The bridge never re-enables motion after a disconnect and does not
  bypass `shidou_motion` safety or ownership rules.
- A non-zero `cmd_vel` arms the chassis safety watchdog. The worker checks the timeout
  every 5 ms; after `cmd_vel_watchdog_ms` without another chassis command it
  sends one zero-velocity stop on the `chassis` lease and increments
  `watchdog_stops`. A zero-velocity command disarms the watchdog without a
  separate stop.
- On shutdown, while any chassis motion is still armed the runtime sends a zero
  stop first, then releases every active lease. The shutdown summary reports
  `leases_acquired`, `leases_active`, and `leases_released`.
- The runtime's action/watchdog worker checks goals and the chassis safety watchdog
  every 5 ms while running; all callbacks stop and are joined before shutdown
  completes.

## Simulator loopback backend

The default `sim` backend gives both adapters a deterministic local TCP
transport that mirrors the external message shapes without ROS 2 or Zenoh, so
end-to-end tests can run anywhere. Each adapter binds its own loopback port
(`--sim-port=0` selects an ephemeral port) and advertises it in the `READY`
record. All robot traffic still goes through `shidou_sdk` to a real
`shidou_gateway`.

### Wire framing

Newline-delimited JSON objects over TCP. External request objects carry `op`,
an optional integer `id`, and top-level operation fields. Replies are:

```json
{"type":"ok","id":1,"data":{...}}
{"type":"error","id":1,"code":"namespace_mismatch","message":"..."}
```

Topic pushes are unsolicited lines matching a connection's subscriptions:

```json
{"type":"topic","topic":"/sd_7k4m_9p2x_8c/joint_states","payload":{...}}
```

A minimal exchange:

```text
-> {"op":"ping","id":1}
<- {"type":"ok","id":1,"data":{"pong":true,"adapter":"ros2","namespace":"/sd_7k4m_9p2x_8c"}}

-> {"op":"subscribe","id":2,"topic":"/sd_7k4m_9p2x_8c/**"}
<- {"type":"ok","id":2,"data":{"topic":"/sd_7k4m_9p2x_8c/**","subscribed":true}}

-> {"op":"publish","id":3,"topic":"/sd_7k4m_9p2x_8c/cmd/joint_target/left_arm","payload":{"joint_names":["left_arm_joint_1"],"positions":[0.1]}}
<- {"type":"ok","id":3,"data":{...}}

-> {"op":"action_send_goal","id":4,"action":"/sd_7k4m_9p2x_8c/follow_cartesian","goal_id":"goal-1","goal":{"planning_group":"left_arm","waypoints":[{"pose":{"position":{"x":0.4,"y":-0.1,"z":0.6}}}]}}
<- {"type":"ok","id":4,"data":{"accepted":true,"goal_id":"goal-1","action_id":"sim-goal-1","status":"ACCEPTED","planning_group":"left_arm","lease_id":"..."}}
```

### Operations

| `op` | Fields | Result data |
| --- | --- | --- |
| `ping` | none | `{pong:true, adapter, namespace}` |
| `subscribe` | `topic` pattern | `{topic, subscribed:true}` |
| `unsubscribe` | `topic` pattern | `{topic, subscribed:false}` |
| `publish` | `topic`, object `payload` | command response object |
| `action_send_goal` | optional `action`, object `goal`, optional string `goal_id` | accepted goal response |
| `action_cancel` | optional `action`, string `goal_id` | canceled response |
| `stats` | none | `{adapter:{...}, bridge:{...}}` |
| `shutdown` | none | `{shutting_down:true, adapter}` then clean process exit |

`publish` accepts only valid target topics; `subscribe`/`unsubscribe` allow the
segment wildcards described above. Request validation errors return an error
frame with these stable codes:

| Code | Cause |
| --- | --- |
| `namespace_mismatch` | topic, pattern, or action outside the adapter namespace |
| `invalid_topic` | empty segments, double or trailing slash, malformed wildcard |
| `wildcard_not_allowed` | wildcard in a publish target |
| `read_only_topic` | publish to a bridge-owned telemetry or action topic |
| `unknown_topic` | publish target not recognized |
| `invalid_request` | missing or mistyped `op` fields, e.g. non-string topic or missing `goal_id` |
| `invalid_payload` | malformed JSON payload shape or value |
| `unknown_action` | action name not equal to `<namespace>/follow_cartesian` |
| `unsupported_op` | unknown loopback operation |
| `unsupported_twist` | non-zero linear.y/z or angular.x/y |
| `unknown_group` | actuator or planning group outside the five supported groups |
| `duplicate_goal` | active goal ID reused |
| `unknown_goal` | cancel for missing, finished, or pending-only goal |
| `lease_denied` | gateway rejected lease acquisition |
| `not_connected` | sink call before gateway connection exists |
| `forward_failed` | unexpected sink or gateway failure |
| `internal_error` | adapter not initialized or unbound |

Validation errors detected before command dispatch (namespace, topic,
wildcards, request shape, read-only/unknown topics, action-name checks) do not
increment `commands_rejected` or bridge `errors`. Errors raised while dispatching
an accepted command (invalid payload/codec errors, unknown group, duplicate or
unknown goal, lease denial, gateway failures) increment
`commands_rejected` and bridge `errors`.

### Statistics

Adapter `stats()` fields: `adapter`, `style`, `transport`, `sn`, `namespace`,
`host`, `port`, `initialized`, `started`, `connections_total`,
`connections_active`, `frames_received`, `broadcasts`, `dropped`,
`subscriptions_total`, `commands_received`, `commands_rejected`,
`published_joint_states`, `published_odom`, `published_tf`,
`published_lidar`, `published_system_state`, `published_action_events`.

Bridge `stats_json()` fields: `sn`, `running`, `shutdown_requested`,
`joint_targets_forwarded`, `cartesian_targets_forwarded`,
`chassis_commands_forwarded`, `watchdog_stops`, `action_goals`,
`action_cancels`, `action_terminal`, `joint_states_published`,
`odom_published`, `lidar_published`, `lidar_dropped`,
`system_states_published`, `leases_acquired`, `leases_released`,
`leases_active`, `errors`, `actions_active`, and an `adapters` map keyed by
adapter name. The loopback `stats` operation returns both documents.

## Real ROS 2 and external Zenoh providers

The real transports are shipped as opt-in, off-board-only translation units:
`src/ros2_real.cpp` defines `make_real_ros2_adapter()` and `src/zenoh_real.cpp`
defines `make_real_zenoh_adapter()` (both declared in
`src/adapter_internal.hpp`). Each file keeps every middleware include and all
implementation code inside its opt-in guard
(`#if defined(SHIDOU_BRIDGE_WITH_ROS2) && SHIDOU_BRIDGE_WITH_ROS2` or
`#if defined(SHIDOU_BRIDGE_WITH_ZENOH_C) && SHIDOU_BRIDGE_WITH_ZENOH_C`) and uses
`__has_include` to raise a clear `#error` when the expected middleware header is
missing. The default build never compiles these files: only when the matching
CMake option is `ON` does `sdk/bridge/CMakeLists.txt` append the provider, look
up its packages, set `SHIDOU_BRIDGE_WITH_*_BUILT=ON`, and compile the bridge with
`SHIDOU_BRIDGE_WITH_*=1`.

The public adapter interface, payload codecs, namespace rules, lease handling,
safety watchdog, and action state machine are shared; the providers only connect a real
middleware to `IBridgeAdapter`. They are not exercised by the default host
build, the board build, or repository tests and CI because those environments do
not provide the ROS 2 or zenoh-c toolchains. Validate them on an off-board host
that has the matching middleware installed before relying on them in a
deployment.

### ROS 2 transport and MoveIt 2 integration

`sdk/bridge/` is packaged as a standard `ament_cmake` ROS 2 package (`package.xml`,
`CMakeLists.txt`, `launch/shidou_bridge.launch.py`, and
`config/moveit_controllers.yaml`) targeting **ROS 2 Humble (Ubuntu 22.04)** and
**ROS 2 Jazzy (Ubuntu 24.04)**.

Prerequisites: a sourced ROS 2 environment providing `rclcpp`, `rclcpp_action`,
`sensor_msgs`, `nav_msgs`, `geometry_msgs`, `std_msgs`, `std_srvs`, `tf2_msgs`,
`control_msgs`, `trajectory_msgs`, and `rosidl_default_runtime`, plus a C++20
compiler (install `g++-12` on Ubuntu 22.04 Humble) and OpenSSL 3 development
headers (`libssl-dev`).

Build directly as a `colcon` package from the exported SDK tree or source repo:

```bash
# Ubuntu 22.04 (Humble): export CC=gcc-12 CXX=g++-12
source /opt/ros/jazzy/setup.bash
colcon build --base-paths sdk/bridge --packages-select shidou_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch shidou_bridge shidou_bridge.launch.py host:=<ROBOT_IP> sync_assets:=true
```

Or compile inside the CMake host build:

```bash
source /opt/ros/jazzy/setup.bash
cmake --preset host -DSHIDOU_BRIDGE_WITH_ROS2=ON
cmake --build --preset host --target shidou_bridge
```

`sdk/bridge/CMakeLists.txt` checks that `src/ros2_real.cpp` exists, finds the
packages listed above (including `std_msgs`, `std_srvs`, `tf2_msgs`,
`control_msgs`, and `trajectory_msgs`), appends the translation unit, sets
`SHIDOU_BRIDGE_WITH_ROS2=1`, and calls `ament_target_dependencies`.

`Ros2RealAdapter` creates a node named `shidou_bridge_ros2_<sn_snake>` in the
namespace `/<sn_snake>` (calling `rclcpp::init` with any `--ros-args` passed
on the command line), spins a `MultiThreadedExecutor` (4 threads), and maps:

| Direction | ROS 2 endpoint (under `/<sn_snake>`) | Interface type | Behavior |
| --- | --- | --- | --- |
| publish | `joint_states` | `sensor_msgs/msg/JointState` | names, positions, velocities, efforts |
| publish | `odom` | `nav_msgs/msg/Odometry` | `map` to `base_link`, zero-filled covariances |
| publish | `tf` | `tf2_msgs/msg/TFMessage` | single `map` to `base_link` transform |
| publish | `lidar/points` | `sensor_msgs/msg/PointCloud2` | packed little-endian float32 x/y/z, `point_step=12`, `lidar_link` frame |
| publish | `system_state` | `std_msgs/msg/String` | JSON from `codec::system_state_payload(Style::Ros2, ...)` |
| publish | `robot_description`, `robot_description_semantic` | `std_msgs/msg/String` (transient_local) | synced URDF (with `file://` mesh URIs) and SRDF when `--sync-assets` is enabled |
| publish | `follow_cartesian/_action/status`, `.../feedback`, `.../result` | `std_msgs/msg/String` | JSON from `codec::action_payload(Style::Ros2, ...)` |
| subscribe | `cmd/joint_target/<group>` | `sensor_msgs/msg/JointState` | forwarded through `ICommandSink::publish_joint_target` (`left_arm`, `right_arm`, `dual_arm`, `grippers`, `lift`, `chassis`) |
| subscribe | `cmd/cartesian_target/<group>` | `geometry_msgs/msg/PoseStamped` | forwarded through `ICommandSink::publish_cartesian_target` |
| subscribe | `cmd_vel` | `geometry_msgs/msg/Twist` | forwarded through `ICommandSink::command_chassis_velocity` with the configured safety watchdog |
| subscribe | `follow_cartesian/_action/send_goal` | `std_msgs/msg/String` | JSON object with optional `goal_id` and `goal`; forwarded through `ICommandSink::send_follow_cartesian` |
| subscribe | `follow_cartesian/_action/cancel` | `std_msgs/msg/String` | JSON object with non-empty `goal_id`; forwarded through `ICommandSink::cancel_follow_cartesian` |
| action | `left_arm_controller/follow_joint_trajectory`, `right_arm_controller/follow_joint_trajectory`, `dual_arm_controller/follow_joint_trajectory`, `lift_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | MoveIt 2 trajectory interpolation at `--trajectory-rate-hz` (default 50 Hz) with preemption, cancel, feedback, and path/goal tolerance checks |
| action | `left_gripper_controller/gripper_cmd`, `right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | normalized `[0.0, 1.0]` position and effort-limited gripper control |
| service | `enable`, `disable`, `stop`, `estop`, `clear_fault` | `std_srvs/srv/Trigger` | whole-robot explicit lifecycle & safety control (zero custom msg packages) |
| service | `<group>/set_enabled` | `std_srvs/srv/SetBool` | per-group enable/disable using `--default-mode` (default `CSP`) |
| service | `<group>/safe_disable`, `<group>/stop`, `<group>/clear_fault` | `std_srvs/srv/Trigger` | per-group damping soft-landing disable (for unbraked groups), soft stop, and fault clear |

New CLI / config options for ROS 2 & MoveIt 2 workflows:

- `--cache-dir <dir>`: local directory for `sync_assets()` model cache.
- `--sync-assets` / `--no-sync-assets`: fetch URDF/SRDF and meshes via HTTPS `:8443` on startup and publish latched `robot_description` / `robot_description_semantic`.
- `--urdf-out <path>`, `--srdf-out <path>`: write synced URDF (rewritten with `file://` mesh URIs) and SRDF to disk for `robot_state_publisher` or MoveIt 2.
- `--trajectory-rate-hz <hz>`: joint trajectory sampling frequency in `(0, 250]` (default `50`).
- `--default-mode <mode>`: control mode passed when enabling groups (`CSP`, `MIT`, etc.; default `CSP`).
- `--ros-args ...`: forwarded verbatim to `rclcpp::init`.

Each command handler validates the payload, routes through the bound
`ICommandSink`, increments adapter counters, and logs rejected requests through
ROS 2 logging; sink errors never bypass leases or safety. The node uses the
runtime's ROS 2 namespace, so topics from another robot's serial are not
observed. DDS domain, discovery, and RMW settings follow the ambient ROS 2
environment.

Launch with `--backend=ros2 --adapter=ros2`. Selecting `--backend=ros2` in a
default build fails at startup with a `BridgeError` telling you to check this
README. The option is rejected on RK3576 because the board directory returns
before the option exists.

### External Zenoh transport

Prerequisites: a zenoh-c 1.x installation providing the CMake package `zenohc`
(target `zenohc::zenohc`) and the header `<zenoh.h>`.

```bash
cmake --preset host -DSHIDOU_BRIDGE_WITH_ZENOH_C=ON
cmake --build --preset host --target shidou_bridge
```

`sdk/bridge/CMakeLists.txt` checks that `src/zenoh_real.cpp` exists, calls
`find_package(zenohc REQUIRED)`, appends the translation unit, sets
`SHIDOU_BRIDGE_WITH_ZENOH_C=1`, and links `zenohc::zenohc`.

`ZenohRealAdapter` opens a Zenoh session with the default configuration and
unconditionally sets `scouting/multicast/enabled` to `"false"` through
`zc_config_insert_json5`, so the bridge never falls back to multicast discovery.
Session listen and connect endpoints, TLS, and access control come from the
ambient Zenoh configuration (for example `ZENOH_CONFIG` or
`ZENOH_CONFIG_OVERRIDE`), because the bridge CLI has no Zenoh endpoint flags.
Key expressions use the normalized prefix (default `<sn_snake>`):

| Direction | Key (under `<prefix>/`) | Payload |
| --- | --- | --- |
| publish | `joint_states`, `odom`, `tf`, `lidar/points`, `system_state` | JSON from the matching `codec::*_payload(Style::ZenohExt, ...)` helper, including canonical `sn` |
| publish | `follow_cartesian/_action/status`, `.../feedback`, `.../result` | JSON from `codec::action_payload(Style::ZenohExt, ...)` |
| subscribe | `cmd/**` | JSON on `cmd_vel`, `cmd/joint_target/<group>`, or `cmd/cartesian_target/<group>`; validated and routed through `ICommandSink` |
| subscribe | `follow_cartesian/_action/send_goal`, `.../cancel` | JSON goal and cancel objects routed through `ICommandSink::send_follow_cartesian` and `cancel_follow_cartesian` |

Samples whose key expression falls outside the adapter prefix are rejected and
never forwarded. Subscriptions and publishers are declared during `init()`;
`start()` activates publishing and command handling, and `stop()` drops declared
resources, closes the session, and is safe after partial initialization.

Launch with `--backend=zenoh_ext --adapter=zenoh_ext`. External clients connect
to the bridge's Zenoh session and use the serial-derived key prefix.

`tests/bridge/test_board_zero_ros2.py` asserts that the default host compile
commands, include directories, CMake cache, source includes, and built artifacts
contain no ROS 2 dependencies, and that the bridge directory is skipped before
any target is defined on RK3576. The opt-in real files are the only place where
ROS 2 or Zenoh-C headers may appear. `tests/bridge/test_real_transport_sources.py`
pins the provider guards, middleware includes, command-sink routing, CMake
opt-in wiring, and this documentation contract.

## Multi-robot isolation

Isolation is structural rather than a naming convention:

- Each bridge connects to exactly one gateway and validates its configured `--sn`
  against the gateway handshake. A mismatched serial fails before any adapter
  starts.
- Each adapter derives its namespace from the canonical serial, then rejects any
  topic, subscription pattern, publish, or action outside that namespace with
  `namespace_mismatch`.
- Goal IDs, action records, group lease caches, safety watchdog state, and adapters are
  process-local. Loopback ports are per-adapter and ephemeral by default.
- `tests/bridge/test_multi_robot_isolation.py` starts two gateways (for the
  legacy v1 fixtures `SD-S1A-2612-00425` and `SD-S1A-2612-00436`) and two
  bridges simultaneously, then verifies wildcard telemetry streams, system-state serials, goal and cancel
  isolation, lease holder ownership, cartesian and joint target routing, safety watchdog
  stop scoping, foreign-namespace rejection, and shutdown lease release. Each
  gateway observes only its own forwarded commands and holders; no other
  serial, namespace, goal ID, or action ID appears in either stream.

## Test coverage

| Suite | What it covers |
| --- | --- |
| `shidou_bridge_tests` (C++) | serial validation and namespaces, config/CLI precedence and validation, adapter factory, telemetry codecs, joint/Cartesian/twist/goal parsers, wildcard topic matching |
| `test_cli_lifecycle.py` | help output, config validation, SERIAL checks, READY line, signals and `--duration-ms`, shutdown output, failures before startup |
| `test_ros2_bridge_e2e.py` | ROS 2-style adapter against a real simulated gateway: handshake, telemetry subscriptions, wildcards, joint/Cartesian targets, chassis velocity and safety watchdog stop, read-only/namespace errors, stats |
| `test_zenoh_ext_e2e.py` | Zenoh-style adapter: serial-bearing payloads, namespaces, telemetry, joint/Cartesian/chassis commands, lease reuse, wildcard subscriptions, stats |
| `test_actions_e2e.py` | `follow_cartesian` goal accept, status transitions, feedback progress, results, cancel semantics, lease retention, stop behavior |
| `test_multi_robot_isolation.py` | two gateways and two bridges with distinct serials: zero crosstalk, serial mismatch rejection, namespace rejection, action/lease routing, clean shutdown |
| `test_board_zero_ros2.py` | board build graph, seven core services manifest, RK3576 preset and toolchain, bridge CMake guard and opt-in defaults, board source scan, host compile commands and cache, default bridge includes, Cargo workspace/lockfile, built artifacts and `ldd` |
| `test_real_transport_sources.py` | opt-in `ros2_real.cpp` and `zenoh_real.cpp` source contracts: middleware guard and include placement, command-sink routing, multicast scouting hard-disable, CMake opt-in wiring, README provider contract |

Run everything from the repository root:

```bash
cmake --preset host
cmake --build --preset host --target shidou_bridge shidou_bridge_tests
ctest --test-dir build/host --output-on-failure -R shidou_bridge_cpp_unit
python -m unittest discover -s tests/bridge -p "test_*.py" -v
```

No test downloads or requires ROS 2. Tests use the simulator backend and
temporary certificates issued by real `shidou_gateway --backend=sim` processes.

## Limitations

- The default build and repository test suite implement and exercise only the
  `sim` transport backend. The real providers `src/ros2_real.cpp` and
  `src/zenoh_real.cpp` are opt-in and are not exercised by repository tests or CI
  because the ROS 2 and zenoh-c toolchains are not installed there; build and
  validate them on an off-board host with the required middleware. Selecting
  `--backend=ros2` or `--backend=zenoh_ext` in a default build fails at startup
  with `BridgeError`.
- The simulator loopback is JSON-lines over TCP with ROS 2-shaped field names.
  It is not DDS/RTPS, not CDR-serialized, and not wire-compatible with ROS 2
  middleware or zenoh-c sessions; it is the deterministic test and demo transport.
- The opt-in ROS 2 provider relies on the ambient RMW/DDS environment for domain,
  discovery, and security settings; the opt-in Zenoh provider relies on the
  ambient Zenoh configuration for endpoints, TLS, and ACLs and only hard-disables
  multicast scouting (`scouting/multicast/enabled=false`).
- On the `sim` backend external types are JSON documents, not generated ROS 2
  message types. The loopback lidar topic carries JSON point arrays with
  PointCloud2-like metadata instead of packed PointCloud2 bytes; the opt-in ROS 2
  provider packs x/y/z float32 PointCloud2 bytes, while `system_state` and action
  streams use JSON over `std_msgs/msg/String` because stock ROS 2 distributions do
  not define matching messages and no custom `.action` IDL package is generated.
- Odometry and TF derive from `NavPoseState`; covariances are zero-filled on all
  transports and no multi-frame TF tree is produced. TF exposes a single
  map-to-base_link transform.
- `follow_cartesian` is the only action. Action progress from the real gateway
  depends on telemetry on `shidou/telemetry/action/<action_id>`; without an
  upstream action ID the bridge runs a deterministic fallback timeline.
- Cancel marks the action terminal locally and sends a best-effort
  `shidou/rpc/action/cancel` RPC; it does not release the group lease early.
- Chassis safety watchdog sends one zero stop per non-zero velocity burst. It does not
  cancel actions or release leases; `ESTOP` and hardware safety remain owned by
  the board stack and the gateway rejects commands accordingly.
- A bridge process handles one robot gateway at a time. Real deployments with
  multiple robots run one bridge per robot on distinct ports, with each bridge
  deriving its namespaces from that robot's canonical serial.
- `--sn` must match the gateway; there is no offline mode and no local
  simulation of the board stack inside the bridge itself.
- Configuration carries no credentials beyond a gateway certificate path or
  fingerprint; there is no client certificate, password, or token option because
  the board gateway uses LAN TLS 1.3 with certificate pinning.
- The default bridge is a host/off-board artifact. There is no board installation
  path, systemd unit, or `.spkg` packaging, and the RK3576 build skips the
  bridge directory entirely.
