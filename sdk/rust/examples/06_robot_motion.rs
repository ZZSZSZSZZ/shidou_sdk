//! 06_robot_motion — 使用高层 `Robot` 门面安全微动机械臂单关节（推荐业务层写法）。
//!
//! # 适用场景
//! 常规业务开发推荐参考本例：自动管理租约与续租，无需手写底层 RPC JSON。
//! 完整流程：只读预检 → `enable()` → `move_joints()` → 轮询 `action_id` → `safe_disable()`。
//! 如需 50 Hz 高频直控单电机或自定义租约，请参考 `07_lease_actuators.rs`。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅以只读方式做预检，不会使能或运动。
//! - 传入 `--allow-motion` 后才会微动首关节（默认 `0.03 rad` ≈ 1.7°，上限 `0.2 rad`），
//!   并在软限位 `[soft_lower, soft_upper]` 内自动反向/钳位防撞限位。
//! - 运行前请确认工作空间安全、急停开关在手边；退出或异常时自动 `safe_disable()` 并释放租约。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 06_robot_motion -- gateway.local
//! cargo run -p shidou-sdk --example 06_robot_motion -- gateway.local --group right_arm --delta 0.03 --allow-motion
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = SDK/运行错误。

use std::thread;
use std::time::{Duration, Instant};

use shidou_sdk::{
    system_health_name, system_mode_name, CommandResult, Error, GroupCapability, JointCapability,
    JointMoveOptions, Robot, RobotOptions,
};

const MAX_DELTA_RAD: f64 = 0.2;
const POSITION_MODES: &[&str] = &["CSP", "MIT", "PP"];
const ARM_GROUPS: &[&str] = &["left_arm", "right_arm", "dual_arm"];

struct Args {
    host: String,
    port: u16,
    group: String,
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
            delta: 0.03,
            allow_motion: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 06_robot_motion [HOST] [--port PORT] [--group GROUP]");
    println!("                      [--delta RAD] [--allow-motion]");
    println!();
    println!("使用高层 Robot 接口将指定手臂的首关节微动一小段距离（默认空跑，不运动）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP     目标手臂组: left_arm、right_arm 或 dual_arm（默认: left_arm）");
    println!("  --delta RAD       首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认: 0.03，约 1.7°）");
    println!("  --allow-motion    确认周边安全后真正使能并移动手臂");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 06_robot_motion -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 06_robot_motion -- gateway.local --group right_arm --delta 0.03 --allow-motion");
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
                    return Err("--group must be left_arm, right_arm, or dual_arm".to_string());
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
    // 优先选用设备默认位置模式；否则按 CSP / MIT / PP 顺序兜底。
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

fn is_terminal_state(state: &str) -> bool {
    matches!(
        state,
        "SUCCEEDED" | "DONE" | "FAILED" | "CANCELED" | "CANCELLED" | "ABORTED"
    )
}

fn wait_for_action(robot: &Robot, action_id: &str, timeout_s: f64) {
    // move_joints() 返回异步 action_id；轮询直至进入终态或超时。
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

fn cleanup_robot(robot: &Robot, group_name: &str, group_cap: &GroupCapability) {
    // 安全收尾顺序：失能 -> 释放控制租约。
    // 无抱闸手臂（如 S1 灵足）且支持 DAMPING 时，safe_disable() 会先阻尼缓降避免掉臂；
    // 带抱闸手臂（has_brake = true，如 H1 EYOU PHU）disable() 会自动抱闸锁止。
    let disable_outcome = (|| -> Result<CommandResult, Error> {
        let arm = robot.arm(group_name)?;
        let mut result = None;
        if !group_cap.has_brake && group_cap.supported_modes.iter().any(|m| m == "DAMPING") {
            if let Ok(damped) = arm.safe_disable(1.0, 3.0) {
                result = Some(damped);
            }
        }
        match result {
            Some(value) if value.ok => Ok(value),
            _ => arm.disable(false),
        }
    })();
    match disable_outcome {
        Ok(result) => println!("Disable: ok={}", if result.ok { "true" } else { "false" }),
        Err(err) => eprintln!("Warning: disable failed: {err}"),
    }
    robot.release_control(Some(group_name));
}

fn run(args: &Args) -> Result<(), Error> {
    // 未传 --allow-motion 时强制只读连接，避免误触发运动。
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(!args.allow_motion);
    let robot = Robot::connect_with(options)?;
    let mut group_cap: Option<GroupCapability> = None;
    let mut do_motion_cleanup = false;
    let outcome = (|| -> Result<(), Error> {
        // 预检：确认目标组存在、整机未处急停/故障态、且存在可用位置模式。
        let caps = robot.capabilities()?;
        let Some(found) = caps.group(&args.group) else {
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
        if matches!(health, "ESTOP" | "FAULT" | "SAFE_STOP") || matches!(sys_mode, "ESTOP" | "FAULT") {
            println!("Skipped: robot health={health} system_mode={sys_mode}");
            return Ok(());
        }
        let Some(mode) = select_mode(&found) else {
            println!("Skipped: group {} supports none of CSP, MIT, PP", args.group);
            return Ok(());
        };
        println!(
            "Preflight: group={} mode={mode} supported={} has_brake={}",
            args.group,
            found.supported_modes.join(", "),
            if found.has_brake { "true" } else { "false" }
        );
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to enable and move the arm");
            return Ok(());
        }
        group_cap = Some(found.clone());
        do_motion_cleanup = true;
        let arm = robot.arm(&args.group)?;
        println!("Connected to {} as {}", robot.sn(), robot.role());
        // 托管租约绝不会自动上电，必须显式调用 enable()。
        let enable_result = arm.enable(Some(&mode))?;
        println!("Enable: ok={}", if enable_result.ok { "true" } else { "false" });
        if !enable_result.ok {
            return Ok(());
        }
        let joint_caps: Vec<&JointCapability> = found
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
        let mut joint_names = Vec::with_capacity(joint_caps.len());
        let mut current = Vec::with_capacity(joint_caps.len());
        for joint in &joint_caps {
            let Some(item) = motion.joints.iter().find(|j| j.joint_name == joint.joint_name) else {
                println!("Skipped: joint {} is missing from state", joint.joint_name);
                return Ok(());
            };
            joint_names.push(joint.joint_name.clone());
            current.push(item.position);
        }
        // 基于当前实际位置计算微幅目标：单臂微动首关节；dual_arm 同步微动左右首关节（0 与 7）。
        let indices: Vec<usize> = if args.group == "dual_arm" && joint_caps.len() >= 14 {
            vec![0, 7]
        } else {
            vec![0]
        };
        let mut targets = current.clone();
        let mut moved_desc = Vec::with_capacity(indices.len());
        let mut returned_desc = Vec::with_capacity(indices.len());
        for &idx in &indices {
            let jc = joint_caps[idx];
            let mut tgt = current[idx] + args.delta;
            if !jc.continuous && jc.soft_upper > jc.soft_lower {
                if tgt > jc.soft_upper {
                    tgt = current[idx] - args.delta;
                }
                tgt = jc.soft_lower.max(jc.soft_upper.min(tgt));
            }
            if (tgt - current[idx]).abs() < 1e-9 {
                println!("Skipped: target equals current position for {}", joint_names[idx]);
                return Ok(());
            }
            targets[idx] = tgt;
            moved_desc.push(format!("{}({:+.4} rad)", joint_names[idx], tgt - current[idx]));
            returned_desc.push(joint_names[idx].as_str());
        }
        // 保守限速与限加速度，保证演示微动平稳可控。
        let mut move_options = JointMoveOptions::default();
        move_options.joint_names = joint_names.clone();
        move_options.max_vel = joint_caps
            .iter()
            .map(|j| (if j.max_vel > 0.0 { j.max_vel } else { 0.3 }).min(0.3))
            .collect();
        move_options.max_accel = joint_caps
            .iter()
            .map(|j| (if j.default_accel > 0.0 { j.default_accel } else { 1.0 }).min(1.0))
            .collect();
        move_options.duration_s = 1.0;
        println!("Moving {} with mode {mode}", moved_desc.join(", "));
        let move_res = arm.move_joints(&targets, &move_options)?;
        println!(
            "Move: ok={} action_id={}",
            if move_res.ok { "true" } else { "false" },
            if move_res.action_id.is_empty() { "-" } else { &move_res.action_id }
        );
        wait_for_action(&robot, &move_res.action_id, 5.0);
        if move_res.ok {
            println!("Returning {} to start position", returned_desc.join(", "));
            let return_res = arm.move_joints(&current, &move_options)?;
            println!(
                "Return: ok={} action_id={}",
                if return_res.ok { "true" } else { "false" },
                if return_res.action_id.is_empty() { "-" } else { &return_res.action_id }
            );
            wait_for_action(&robot, &return_res.action_id, 5.0);
        }
        let status = arm.status()?;
        println!(
            "Status: state={} active_mode={} fault_code={}",
            status.state, status.active_mode, status.fault_code
        );
        Ok(())
    })();
    if do_motion_cleanup {
        if let Some(cap) = &group_cap {
            cleanup_robot(&robot, &args.group, cap);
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
