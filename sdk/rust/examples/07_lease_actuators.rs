//! 07_lease_actuators — 使用底层 `RobotClient` 在非托管租约下以 50 Hz 流式直控执行器（进阶示例）。
//!
//! # 适用场景
//! 高频轨迹流、遥操作、自定义阻抗/力矩控制律或需要精确管理租约作用域时使用。
//! 关键要点：
//! 1. 直控执行器（`send_actuators`）必须使用非托管租约（`delegated: false`）；
//! 2. `ttl_ms = 1500` 配 `renew_interval_s = 0.3`：后台每 300 ms 续租，断网超时自动失能防止失控运动；
//! 3. 正交两轴参数：`MotionLimits`（安全限幅）+ `ActuatorTarget::{Mit, Csp, Pp}`（模式目标）；
//! 4. 50 Hz（20 ms 周期）往返余弦插值流式下发（去 → 回原位），稳居 100 ms 手臂安全看门狗窗口内。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅做只读预检，不申请租约、不使能电机。
//! - 传入 `--allow-motion` 后才会使能并下发目标流，请确认周边安全且急停在手边。
//! - 退出或异常时，若支持阻尼则先切 `DAMPING` 缓降 300 ms，再失能并释放租约。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 07_lease_actuators -- gateway.local --group right_arm --delta 0.03 --allow-motion
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = SDK/运行错误。

use std::f64::consts::PI;
use std::thread;
use std::time::Duration;

use shidou_sdk::{
    control_mode_name, group_state_name, system_health_name, system_mode_name, ActuatorTarget,
    ConnectOptions, Error, GroupCapability, JointCapability, LeaseGuard, LeaseOptions,
    MotionLimits, RobotClient,
};

const MAX_DELTA_RAD: f64 = 0.2;
const STREAM_STEPS: usize = 50;
const STREAM_DT_MS: u64 = 20; // 50 Hz 下发周期（20 ms），稳居手臂 100 ms 安全看门狗窗口内
const POSITION_MODES: &[&str] = &["CSP", "MIT", "PP"];
const ARM_GROUPS: &[&str] = &["left_arm", "right_arm"];

struct Args {
    host: String,
    port: u16,
    group: String,
    mode: Option<String>,
    delta: f64,
    allow_motion: bool,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            group: "left_arm".to_string(),
            mode: None,
            delta: 0.03,
            allow_motion: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 07_lease_actuators [HOST] [--port PORT] [--group GROUP]");
    println!("                         [--mode MODE] [--delta RAD] [--allow-motion]");
    println!();
    println!("使用底层 RobotClient 在显式非托管租约下以 50 Hz 流式直控执行器（默认空跑）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）");
    println!("  --mode MODE       显式指定控制模式: MIT / CSP / PP（默认按设备 default_mode 选择）");
    println!("  --delta RAD       首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认: 0.03）");
    println!("  --allow-motion    确认周边安全后真正申请租约、使能并流式下发目标");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 07_lease_actuators -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 07_lease_actuators -- gateway.local --group right_arm --mode MIT --delta 0.03 --allow-motion");
    println!();
    println!("退出码: 0=成功/空跑/跳过，2=参数错误，1=SDK/运行错误");
}

fn parse_port(text: &str, name: &str) -> Result<u16, String> {
    let value: u32 = text.parse().map_err(|_| format!("invalid {name} value"))?;
    if value == 0 || value > 65535 {
        return Err(format!("invalid {name} value"));
    }
    Ok(value as u16)
}

fn parse_delta(text: &str) -> Result<f64, String> {
    let value: f64 = text.parse().map_err(|_| "invalid --delta value".to_string())?;
    if !(value > 0.0 && value <= MAX_DELTA_RAD) {
        return Err(format!("--delta must be in (0, {MAX_DELTA_RAD}]"));
    }
    Ok(value)
}

fn parse_args(argv: &[String]) -> Result<Args, String> {
    let mut args = Args::default();
    let mut host_seen = false;
    let mut index = 0;
    while index < argv.len() {
        let arg = argv[index].as_str();
        match arg {
            "-h" | "--help" => {
                args.help = true;
                return Ok(args);
            }
            "--allow-motion" => args.allow_motion = true,
            "--port" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
            }
            "--delta" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--delta requires a value".to_string())?;
                args.delta = parse_delta(value)?;
            }
            "--mode" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--mode requires a mode name".to_string())?;
                let upper = value.to_ascii_uppercase();
                if !POSITION_MODES.contains(&upper.as_str()) {
                    return Err("--mode must be MIT, CSP or PP".to_string());
                }
                args.mode = Some(upper);
            }
            "--group" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--group requires a group name".to_string())?;
                if !ARM_GROUPS.contains(&value.as_str()) {
                    return Err("--group must be left_arm or right_arm".to_string());
                }
                args.group = value.clone();
            }
            _ if arg.starts_with('-') => return Err(format!("unknown option {arg}")),
            _ => {
                if host_seen {
                    return Err(format!("unexpected argument {arg}"));
                }
                args.host = arg.to_string();
                host_seen = true;
            }
        }
        index += 1;
    }
    Ok(args)
}

fn select_mode(group: &GroupCapability) -> Option<String> {
    let has = |candidate: &str| group.supported_modes.iter().any(|mode| mode == candidate);
    let default_mode = group.default_mode.to_ascii_uppercase();
    if POSITION_MODES.contains(&default_mode.as_str()) && has(&default_mode) {
        return Some(default_mode);
    }
    POSITION_MODES
        .iter()
        .find(|candidate| has(candidate))
        .map(|candidate| (*candidate).to_string())
}

fn positive_or(value: f64, fallback: f64) -> f64 {
    if value > 0.0 { value } else { fallback }
}

fn mit_gain(default_value: f64, max_value: f64, fallback: f64) -> f64 {
    // 按设备上报的 mit_kp_max / mit_kd_max 钳位默认增益，避免越界。
    let value = positive_or(default_value, fallback);
    if max_value > 0.0 { value.min(max_value) } else { value }
}

fn stream_target(
    client: &RobotClient,
    lease: &LeaseGuard,
    group_name: &str,
    group_cap: &GroupCapability,
    mode: &str,
    delta: f64,
) -> Result<(), Error> {
    let state = client.get_global_state(5.0)?;
    let joint_caps: Vec<&JointCapability> = group_cap
        .joints
        .iter()
        .filter(|joint| !joint.joint_name.is_empty())
        .collect();
    let motion = match state.motion.as_ref() {
        Some(motion) if !joint_caps.is_empty() => motion,
        _ => {
            println!("Skipped: no joint state available");
            return Ok(());
        }
    };
    for joint in &joint_caps {
        if !motion.joints.iter().any(|item| item.joint_name == joint.joint_name) {
            println!("Skipped: joint {} is missing from state", joint.joint_name);
            return Ok(());
        }
    }
    let first = joint_caps[0];
    let start = motion
        .joints
        .iter()
        .find(|item| item.joint_name == first.joint_name)
        .map(|item| item.position)
        .unwrap_or(0.0);
    let mut target = start + delta;
    if !first.continuous && first.soft_upper > first.soft_lower {
        if target > first.soft_upper {
            target = start - delta;
        }
        target = first.soft_lower.max(first.soft_upper.min(target));
    }
    if (target - start).abs() < 1e-9 {
        println!("Skipped: target equals current position");
        return Ok(());
    }
    // 正交两轴设计：MotionLimits 统一描述安全限幅，与具体控制模式目标解耦。
    let motor_id = if first.motor_id > 0 { first.motor_id } else { 1 };
    let limits = MotionLimits {
        max_vel: Some(positive_or(first.max_vel, 0.3).min(0.3)),
        max_accel: Some(positive_or(first.default_accel, 1.0).min(1.0)),
        max_torque: Some(positive_or(first.max_torque, 5.0).min(5.0)),
        ..MotionLimits::default()
    };

    if mode == "PP" {
        // PP 为驱动器本地轮廓位置模式：去程与返程各下发一次目标与限幅。
        println!("Sending PP target for motor {motor_id} ({}): {target:.4} rad", first.joint_name);
        client.send_actuators(
            lease,
            group_name,
            &[ActuatorTarget::Pp { motor_id, pos: target, limits: Some(limits.clone()) }],
            None,
            5.0,
        )?;
        thread::sleep(Duration::from_millis(1000));
        println!("Returning PP target for motor {motor_id} ({}): {start:.4} rad", first.joint_name);
        client.send_actuators(
            lease,
            group_name,
            &[ActuatorTarget::Pp { motor_id, pos: start, limits: Some(limits) }],
            None,
            5.0,
        )?;
        thread::sleep(Duration::from_millis(1000));
    } else {
        // MIT / CSP 为周期流式模式：使用往返余弦插值以 50 Hz 平滑刷新。
        let kp = mit_gain(first.default_mit_kp, first.mit_kp_max, 40.0);
        let kd = mit_gain(first.default_mit_kd, first.mit_kd_max, 1.0);
        if mode == "MIT" {
            println!("MIT gains: kp={kp:.2} kd={kd:.2}");
        }
        println!(
            "Streaming {STREAM_STEPS} {mode} frames per leg (round-trip) at 50 Hz for motor {motor_id} ({}): {start:.4} -> {target:.4} -> {start:.4} rad",
            first.joint_name
        );
        for i in 1..=STREAM_STEPS {
            let alpha = 0.5 * (1.0 - (PI * i as f64 / STREAM_STEPS as f64).cos());
            let pos = start + (target - start) * alpha;
            let item = if mode == "MIT" {
                ActuatorTarget::Mit {
                    motor_id,
                    pos,
                    vel: 0.0,
                    kp,
                    kd,
                    tau_ff: 0.0,
                    limits: Some(limits.clone()),
                }
            } else {
                ActuatorTarget::Csp {
                    motor_id,
                    pos,
                    vel_ff: 0.0,
                    tau_ff: 0.0,
                    limits: Some(limits.clone()),
                }
            };
            client.send_actuators(lease, group_name, &[item], None, 5.0)?;
            thread::sleep(Duration::from_millis(STREAM_DT_MS));
        }
        for i in 1..=STREAM_STEPS {
            let alpha = 0.5 * (1.0 + (PI * i as f64 / STREAM_STEPS as f64).cos());
            let pos = start + (target - start) * alpha;
            let item = if mode == "MIT" {
                ActuatorTarget::Mit {
                    motor_id,
                    pos,
                    vel: 0.0,
                    kp,
                    kd,
                    tau_ff: 0.0,
                    limits: Some(limits.clone()),
                }
            } else {
                ActuatorTarget::Csp {
                    motor_id,
                    pos,
                    vel_ff: 0.0,
                    tau_ff: 0.0,
                    limits: Some(limits.clone()),
                }
            };
            client.send_actuators(lease, group_name, &[item], None, 5.0)?;
            thread::sleep(Duration::from_millis(STREAM_DT_MS));
        }
    }

    let after = client.get_global_state(5.0)?;
    if let Some(motion) = after.motion.as_ref() {
        for group in &motion.groups {
            if group.group_name == group_name {
                println!(
                    "Group: {} state={} active_mode={}",
                    group.group_name,
                    group_state_name(group.state),
                    control_mode_name(group.active_mode)
                );
                break;
            }
        }
    }
    Ok(())
}

fn cleanup_lease(
    client: &RobotClient,
    lease: &LeaseGuard,
    group_name: &str,
    group_cap: &GroupCapability,
    mode: &str,
) {
    // 无抱闸手臂且支持在线无扰切阻尼（或当前已处 MIT）时，先切 DAMPING 缓降 300 ms 再失能。
    // 带抱闸手臂（has_brake = true）disable() 会自动抱闸锁止。
    let has_damp = group_cap.supported_modes.iter().any(|m| m == "DAMPING");
    let bumpless_damp = group_cap.bumpless_modes.iter().any(|m| m == "DAMPING");
    if !group_cap.has_brake && has_damp && (bumpless_damp || mode == "MIT") {
        if client.switch_mode(lease, group_name, "DAMPING", 5.0).is_ok() {
            thread::sleep(Duration::from_millis(300));
        }
    }
    match client.disable_motion_group(group_name, false, 5.0) {
        Ok(_) => println!("Disable: ok=true"),
        Err(err) => eprintln!("Warning: disable failed: {err}"),
    }
    // 释放前打印续租健康统计，便于排查网络抖动或续租异常。
    println!(
        "Lease stats: renewals={} renew_errors={} last_remaining_ms={}",
        lease.renewals(),
        lease.renew_errors(),
        lease.last_remaining_ms()
    );
    lease.release();
    println!("Lease released");
}

fn run(args: &Args) -> Result<(), Error> {
    let mut options = ConnectOptions::with_host(&args.host);
    options.port = args.port;
    options.read_only = !args.allow_motion;
    let client = RobotClient::connect(options)?;
    let outcome = (|| -> Result<(), Error> {
        let caps = client.get_capabilities(5.0)?;
        let Some(group_cap) = caps.group(&args.group) else {
            println!("Skipped: group {} is not reported by the robot", args.group);
            return Ok(());
        };
        let state = client.get_global_state(5.0)?;
        let health = system_health_name(state.system_health);
        let sys_mode = state
            .motion
            .as_ref()
            .map(|motion| system_mode_name(motion.system_mode))
            .unwrap_or("UNSPECIFIED");
        if matches!(health, "ESTOP" | "FAULT" | "SAFE_STOP") || matches!(sys_mode, "ESTOP" | "FAULT") {
            println!("Skipped: robot health={health} system_mode={sys_mode}");
            return Ok(());
        }
        let mode = match &args.mode {
            Some(requested) => {
                if !group_cap.supported_modes.iter().any(|m| m == requested) {
                    println!(
                        "Skipped: group {} does not support mode {requested} (supported: {})",
                        args.group,
                        group_cap.supported_modes.join(", ")
                    );
                    return Ok(());
                }
                requested.clone()
            }
            None => match select_mode(&group_cap) {
                Some(selected) => selected,
                None => {
                    println!("Skipped: group {} supports none of CSP, MIT, PP", args.group);
                    return Ok(());
                }
            },
        };
        println!(
            "Preflight: group={} mode={mode} supported={} has_brake={}",
            args.group,
            group_cap.supported_modes.join(", "),
            if group_cap.has_brake { "true" } else { "false" }
        );
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to enable and stream targets");
            return Ok(());
        }

        // 直控执行器（send_actuators）必须设 delegated = false，确保执行绑定校验与租约匹配。
        // ttl_ms = 1500 配 renew_interval_s = 0.3：后台每 300 ms 续租，断网超时后板端自动失能。
        // stop_before_release = false：本例由 cleanup_lease() 自行控制阻尼缓降顺序。
        let lease_options = LeaseOptions {
            groups: vec![args.group.clone()],
            mode: mode.clone(),
            delegated: false,
            ttl_ms: 1500,
            stop_before_release: false,
            renew_interval_s: 0.3,
            ..LeaseOptions::default()
        };
        let lease = client.acquire_control(lease_options)?;
        println!("Connected to {} as {}", client.sn(), client.role());
        println!("Lease: id={} group_mask=0x{:x}", lease.lease_id(), lease.group_mask());
        let inner = (|| -> Result<(), Error> {
            client.enable_motion_with_mode(&lease, &mode, 5.0)?;
            println!("Enable: ok=true");
            stream_target(&client, &lease, &args.group, &group_cap, &mode, args.delta)
        })();
        cleanup_lease(&client, &lease, &args.group, &group_cap, &mode);
        inner
    })();
    client.close();
    println!("Connection closed");
    outcome
}

fn main() {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let args = match parse_args(&argv) {
        Ok(args) => args,
        Err(err) => {
            eprintln!("Error: {err}");
            std::process::exit(2);
        }
    };
    if args.help {
        print_help();
        return;
    }
    if let Err(err) = run(&args) {
        eprintln!("Error: {err}");
        std::process::exit(1);
    }
}
