//! 11_impedance_and_servo — 柔顺阻抗流式控制、笛卡尔实时伺服与多路点轨迹示例。
//!
//! # 适用场景
//! 通过 `--mode` 演示三种进阶高层运动接口：
//! - `joints`（默认）：`set_impedance()` 设置会话级 MIT 刚度/阻尼与重力补偿，
//!   以 50 Hz（20 ms）调用 `stream_joints()` 往返余弦平滑微动首关节（去 → 回原位），结束后 `clear_impedance()`。
//! - `servo`：`enter_servo()` 后以 20 Hz（50 ms）连续刷新末端微幅轨迹，适合遥操作/视觉伺服。
//! - `waypoints`：下发带融合半径的多路点轨迹 `move_waypoints()`，并查询 `active_actions()`。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅以只读方式做预检，不会使能或运动。
//! - 传入 `--allow-motion` 后才会使能手臂并执行运动，运行前请确认周边安全、急停在手边。
//! - 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 `disable()` 自动抱闸锁止。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 11_impedance_and_servo -- gateway.local --mode joints --allow-motion
//! cargo run -p shidou-sdk --example 11_impedance_and_servo -- gateway.local --mode servo --allow-motion
//! cargo run -p shidou-sdk --example 11_impedance_and_servo -- gateway.local --mode waypoints --allow-motion
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = SDK/运行错误。

use std::f64::consts::PI;
use std::thread;
use std::time::{Duration, Instant};

use shidou_sdk::{
    system_health_name, system_mode_name, ArmController, ArmImpedance, Error, GroupCapability,
    JointCapability, JointMoveOptions, Pose, Robot, RobotOptions, Waypoint, WaypointMoveOptions,
};
use shidou_spec::messages as M;

const MAX_DELTA_RAD: f64 = 0.2;
const JOINT_STREAM_FRAMES: usize = 25;
const JOINT_STREAM_DT_MS: u64 = 20; // 50 Hz 下发周期（20 ms）
const SERVO_FRAMES: usize = 10;
const SERVO_DT_MS: u64 = 50; // 20 Hz 笛卡尔伺服刷新周期（50 ms）
const ARM_GROUPS: &[&str] = &["left_arm", "right_arm"];
const DEMO_MODES: &[&str] = &["joints", "servo", "waypoints"];

struct Args {
    host: String,
    port: u16,
    group: String,
    mode: String,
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
            mode: "joints".to_string(),
            delta: 0.03,
            allow_motion: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 11_impedance_and_servo [HOST] [--port PORT] [--group GROUP]");
    println!("                             [--mode joints|servo|waypoints]");
    println!("                             [--delta RAD] [--allow-motion]");
    println!();
    println!("演示会话级阻抗流式关节控制、笛卡尔实时伺服与多路点融合轨迹（默认空跑）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）");
    println!("  --mode MODE       演示子模式: joints / servo / waypoints（默认: joints）");
    println!("  --delta RAD       joints 模式下首关节微动幅值（rad），范围 (0, 0.2]（默认: 0.03）");
    println!("  --allow-motion    确认周边安全后真正使能手臂并执行运动演示");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 11_impedance_and_servo -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 11_impedance_and_servo -- gateway.local --mode joints --allow-motion");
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
            "--group" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--group requires a group name".to_string())?;
                if !ARM_GROUPS.contains(&value.as_str()) {
                    return Err("--group must be left_arm or right_arm".to_string());
                }
                args.group = value.clone();
            }
            "--mode" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--mode requires a mode name".to_string())?;
                if !DEMO_MODES.contains(&value.as_str()) {
                    return Err("--mode must be joints, servo or waypoints".to_string());
                }
                args.mode = value.clone();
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

fn clamp_gain(default_val: f64, max_val: f64, scale: f64, fallback: f64) -> f64 {
    let base = if default_val > 0.0 { default_val } else { fallback };
    let scaled = base * scale;
    if max_val > 0.0 { scaled.min(max_val) } else { scaled }
}

fn is_terminal_state(state: &str) -> bool {
    matches!(
        state,
        "SUCCEEDED" | "DONE" | "FAILED" | "CANCELED" | "CANCELLED" | "ABORTED"
    )
}

fn wait_for_action(robot: &Robot, action_id: &str, timeout_s: f64) {
    if action_id.is_empty() {
        println!("Action id not returned (simulated/sync); waiting 0.5 s");
        thread::sleep(Duration::from_millis(500));
        return;
    }
    let deadline = Instant::now() + Duration::from_secs_f64(timeout_s);
    while Instant::now() < deadline {
        if let Ok(res) = robot.action_status(action_id) {
            let state = res
                .data
                .get("state")
                .and_then(|v| v.as_str())
                .unwrap_or("")
                .to_ascii_uppercase();
            if is_terminal_state(&state) {
                println!("Action {action_id} finished: state={state}");
                return;
            }
        }
        thread::sleep(Duration::from_millis(100));
    }
    println!("Action {action_id} wait timed out after {timeout_s:.1} s");
}

fn run_joints_demo(
    arm: &ArmController<'_>,
    group_cap: &GroupCapability,
    state: &M::RobotGlobalState,
    delta: f64,
) -> Result<(), Error> {
    let joint_caps: Vec<&JointCapability> = group_cap
        .joints
        .iter()
        .filter(|j| !j.joint_name.is_empty())
        .collect();
    let Some(motion) = state.motion.as_ref().filter(|_| !joint_caps.is_empty()) else {
        println!("Skipped: no joint state available");
        return Ok(());
    };
    let mut joint_names = Vec::with_capacity(joint_caps.len());
    let mut current = Vec::with_capacity(joint_caps.len());
    for jcap in &joint_caps {
        let Some(item) = motion.joints.iter().find(|j| j.joint_name == jcap.joint_name) else {
            println!("Skipped: joint {} is missing from state", jcap.joint_name);
            return Ok(());
        };
        joint_names.push(jcap.joint_name.clone());
        current.push(item.position);
    }
    let first = joint_caps[0];
    let mut target = current[0] + delta;
    if !first.continuous && first.soft_upper > first.soft_lower {
        if target > first.soft_upper {
            target = current[0] - delta;
        }
        target = target.clamp(first.soft_lower, first.soft_upper);
    }

    // 以模型默认 MIT 增益的 60% 构造柔顺阻抗参数，并严格钳位至设备上报上限之内。
    let kp: Vec<f64> = joint_caps
        .iter()
        .map(|j| clamp_gain(j.default_mit_kp, j.mit_kp_max, 0.6, 30.0))
        .collect();
    let kd: Vec<f64> = joint_caps
        .iter()
        .map(|j| clamp_gain(j.default_mit_kd, j.mit_kd_max, 0.6, 1.5))
        .collect();
    let max_vel: Vec<f64> = joint_caps
        .iter()
        .map(|j| (if j.max_vel > 0.0 { j.max_vel } else { 0.3 }).min(0.3))
        .collect();
    let max_accel: Vec<f64> = joint_caps
        .iter()
        .map(|j| (if j.default_accel > 0.0 { j.default_accel } else { 1.0 }).min(1.0))
        .collect();

    // 会话级阻抗设置会自动合并到后续 stream_joints() / move_joints() 调用中。
    arm.set_impedance(ArmImpedance {
        kp,
        kd,
        gravity_comp: Some(true),
    });
    let outcome = (|| -> Result<(), Error> {
        for i in 1..=JOINT_STREAM_FRAMES {
            let alpha = 0.5 * (1.0 - (PI * i as f64 / JOINT_STREAM_FRAMES as f64).cos());
            let mut cmd = current.clone();
            cmd[0] = current[0] + (target - current[0]) * alpha;
            let opts = JointMoveOptions {
                joint_names: joint_names.clone(),
                max_vel: max_vel.clone(),
                max_accel: max_accel.clone(),
                duration_s: 0.04,
                ..JointMoveOptions::default()
            };
            arm.stream_joints(&cmd, &opts)?;
            thread::sleep(Duration::from_millis(JOINT_STREAM_DT_MS));
        }
        for i in 1..=JOINT_STREAM_FRAMES {
            let alpha = 0.5 * (1.0 + (PI * i as f64 / JOINT_STREAM_FRAMES as f64).cos());
            let mut cmd = current.clone();
            cmd[0] = current[0] + (target - current[0]) * alpha;
            let opts = JointMoveOptions {
                joint_names: joint_names.clone(),
                max_vel: max_vel.clone(),
                max_accel: max_accel.clone(),
                duration_s: 0.04,
                ..JointMoveOptions::default()
            };
            arm.stream_joints(&cmd, &opts)?;
            thread::sleep(Duration::from_millis(JOINT_STREAM_DT_MS));
        }
        Ok(())
    })();
    arm.clear_impedance();
    arm.stop()?;
    println!(
        "Joint streaming complete: frames={} (round-trip)",
        JOINT_STREAM_FRAMES * 2
    );
    outcome
}

fn run_servo_demo(arm: &ArmController<'_>, group_name: &str) -> Result<(), Error> {
    let y_pos = if group_name == "left_arm" { 0.15 } else { -0.15 };
    // 进入笛卡尔实时伺服时限制线速度（0.15 m/s）与角速度（0.5 rad/s）上限。
    arm.enter_servo("", 0.15, 0.5)?;
    let outcome = (|| -> Result<(), Error> {
        for i in 1..=SERVO_FRAMES {
            let offset_z = 0.01 * (2.0 * PI * i as f64 / SERVO_FRAMES as f64).sin();
            arm.stream_pose(
                Pose::xyz(0.35, y_pos, 0.45 + offset_z),
                "base_link",
                "",
                0.3,
            )?;
            thread::sleep(Duration::from_millis(SERVO_DT_MS));
        }
        Ok(())
    })();
    let _ = arm.exit_servo("");
    println!("Cartesian servo complete: frames={SERVO_FRAMES}");
    outcome
}

fn run_waypoints_demo(
    robot: &Robot,
    arm: &ArmController<'_>,
    group_name: &str,
) -> Result<(), Error> {
    let y_pos = if group_name == "left_arm" { 0.15 } else { -0.15 };
    let waypoints = [
        Waypoint {
            pose: Pose::xyz(0.35, y_pos, 0.45),
            blend_radius_m: 0.01,
            velocity_scale: 0.3,
        },
        Waypoint {
            pose: Pose::xyz(0.35, y_pos, 0.48),
            blend_radius_m: 0.01,
            velocity_scale: 0.3,
        },
    ];
    let res = arm.move_waypoints(&waypoints, &WaypointMoveOptions::default())?;
    println!(
        "Waypoints: ok={} action_id={}",
        if res.ok { "true" } else { "false" },
        if res.action_id.is_empty() { "-" } else { &res.action_id }
    );
    let active = robot.active_actions()?;
    let count = active
        .data
        .get("actions")
        .and_then(|v| v.as_array())
        .map(|arr| arr.len())
        .unwrap_or(0);
    println!("Active actions: {count}");
    wait_for_action(robot, &res.action_id, 5.0);
    Ok(())
}

fn run(args: &Args) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(!args.allow_motion);
    let robot = Robot::connect_with(options)?;
    let mut do_motion_cleanup = false;
    let mut group_cap: Option<GroupCapability> = None;
    let outcome = (|| -> Result<(), Error> {
        let Some(found) = robot.capabilities()?.group(&args.group) else {
            println!("Skipped: group {} is not reported by the robot", args.group);
            return Ok(());
        };
        let state = robot.state()?;
        let health = system_health_name(state.system_health);
        let sys_mode = state
            .motion
            .as_ref()
            .map(|motion| system_mode_name(motion.system_mode))
            .unwrap_or("UNSPECIFIED");
        println!(
            "Preflight: group={} demo={} default_mode={} has_brake={} health={health}",
            args.group,
            args.mode,
            found.default_mode,
            if found.has_brake { "true" } else { "false" }
        );
        if matches!(health, "ESTOP" | "FAULT" | "SAFE_STOP") || matches!(sys_mode, "ESTOP" | "FAULT") {
            println!("Skipped: robot health={health} system_mode={sys_mode}");
            return Ok(());
        }
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to run {} demo", args.mode);
            return Ok(());
        }
        group_cap = Some(found.clone());
        do_motion_cleanup = true;
        let arm = robot.arm(&args.group)?;
        arm.enable(None)?;
        match args.mode.as_str() {
            "joints" => run_joints_demo(&arm, &found, &state, args.delta),
            "servo" => run_servo_demo(&arm, &args.group),
            _ => run_waypoints_demo(&robot, &arm, &args.group),
        }
    })();
    if do_motion_cleanup {
        if let Some(cap) = &group_cap {
            if let Ok(arm) = robot.arm(&args.group) {
                // 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
                let res = if !cap.has_brake && cap.supported_modes.iter().any(|m| m == "DAMPING") {
                    arm.safe_disable(0.5, 3.0).or_else(|_| arm.disable(false))
                } else {
                    arm.disable(false)
                };
                match res {
                    Ok(r) => println!("Disable: ok={}", if r.ok { "true" } else { "false" }),
                    Err(err) => eprintln!("Warning: disable failed: {err}"),
                }
            }
            robot.release_control(Some(&args.group));
        }
    }
    robot.close();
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
