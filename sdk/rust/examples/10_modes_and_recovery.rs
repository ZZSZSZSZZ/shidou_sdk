//! 10_modes_and_recovery — 阻尼/示教模式切换、分层错误处理与可选急停恢复演示。
//!
//! # 适用场景
//! 1. 演示在线模式切换：`enter_damping()`/`exit_damping()`、`enter_teach()`/`exit_teach()`、`stop()`（保持 `HOLD`）；
//! 2. 演示按错误类型分类处理（`is_protocol_mismatch()` / `is_tls_pin()` / `status()`），快速定位故障；
//! 3. 可选通过 `--demo-estop-recovery` 演示急停锁存与显式 `clear_fault` 恢复（清故障后绝不自动重使能）。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅做只读预检，不使能、不切模式、不触发急停。
//! - `--demo-estop-recovery` 会真实触发急停瞬断动力，真机上请扶稳无抱闸手臂后再测试。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 10_modes_and_recovery -- gateway.local --allow-motion
//! cargo run -p shidou-sdk --example 10_modes_and_recovery -- gateway.local --allow-motion --demo-estop-recovery
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = SDK/运行错误。

use shidou_sdk::{
    system_health_name, system_mode_name, Error, GroupCapability, Robot, RobotOptions,
};

const ARM_GROUPS: &[&str] = &["left_arm", "right_arm"];

struct Args {
    host: String,
    port: u16,
    group: String,
    allow_motion: bool,
    demo_estop_recovery: bool,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            group: "left_arm".to_string(),
            allow_motion: false,
            demo_estop_recovery: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 10_modes_and_recovery [HOST] [--port PORT] [--group GROUP]");
    println!("                            [--allow-motion] [--demo-estop-recovery]");
    println!();
    println!("演示阻尼/示教模式切换、分层错误处理与可选急停恢复流程（默认空跑）。");
    println!();
    println!("参数说明:");
    println!("  HOST                   网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT            网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP          目标手臂组: left_arm 或 right_arm（默认: left_arm）");
    println!("  --allow-motion         确认周边安全后使能手臂并执行模式切换");
    println!("  --demo-estop-recovery  额外触发一次急停（瞬断动力）并演示 clear_fault 恢复");
    println!("  -h, --help             显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 10_modes_and_recovery -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 10_modes_and_recovery -- gateway.local --allow-motion");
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
            "--demo-estop-recovery" => args.demo_estop_recovery = true,
            "--port" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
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

fn run(args: &Args) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(!args.allow_motion);
    let robot = Robot::connect_with(options)?;
    let mut do_motion_cleanup = false;
    let mut group_cap: Option<GroupCapability> = None;
    let outcome = (|| -> Result<(), Error> {
        let Some(found) = robot.capabilities()?.group(&args.group).cloned() else {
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
            "Preflight: group={} default_mode={} supported={} bumpless={} has_brake={} health={health}",
            args.group,
            found.default_mode,
            found.supported_modes.join(", "),
            found.bumpless_modes.join(", "),
            if found.has_brake { "true" } else { "false" }
        );
        if matches!(health, "ESTOP" | "FAULT" | "SAFE_STOP") || matches!(sys_mode, "ESTOP" | "FAULT") {
            println!("Skipped: robot health={health} system_mode={sys_mode}");
            return Ok(());
        }
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to run mode transitions");
            return Ok(());
        }
        group_cap = Some(found.clone());
        do_motion_cleanup = true;
        let arm = robot.arm(&args.group)?;
        arm.enable(None)?;
        // 阻尼模式（DAMPING）：输出与速度反向的阻尼力矩，适合无抱闸手臂手扶缓降。
        // 带抱闸手臂（如 H1 EYOU PHU）因高减速比本身已有较大阻尼感，通常不启用 DAMPING。
        if found.supported_modes.iter().any(|m| m == "DAMPING") {
            arm.enter_damping(2.5)?;
            let status = arm.status()?;
            println!("Damping status: state={} active_mode={}", status.state, status.active_mode);
            arm.exit_damping()?;
        } else {
            println!(
                "Damping skipped: not supported on this group (has_brake={})",
                if found.has_brake { "true" } else { "false" }
            );
        }
        // 零力矩模式（ZERO_TORQUE）：若支持在线无扰切换则演示。
        // 注意：带抱闸高减速比手臂在 ZERO_TORQUE 下仍有明显阻力；无抱闸手臂请人工扶稳避免下垂。
        if found.supported_modes.iter().any(|m| m == "ZERO_TORQUE")
            && found.bumpless_modes.iter().any(|m| m == "ZERO_TORQUE")
        {
            arm.switch_mode("ZERO_TORQUE")?;
            let zt_status = arm.status()?;
            println!(
                "Zero-torque status: state={} active_mode={}",
                zt_status.state, zt_status.active_mode
            );
            arm.stop()?;
        }
        // 示教模式（teach）：重力补偿 + 轻阻尼，方便人工拖动示教。
        arm.enter_teach(1.0)?;
        arm.exit_teach()?;
        // stop() 为柔和停机并停留在 HOLD 状态（不断使能）。
        arm.stop()?;
        println!("Mode transitions complete");

        if args.demo_estop_recovery {
            // estop() 立即瞬断动力并锁存故障；clear_fault() 仅解除整机锁存，绝不自动重使能防飞车。
            robot.estop("example_demo")?;
            println!(
                "After estop: estop_latched={}",
                if robot.is_estopped()? { "true" } else { "false" }
            );
            robot.clear_fault("example_recovery")?;
            let recovered = robot.state()?;
            println!(
                "After clear_fault: health={} ready={}",
                system_health_name(recovered.system_health),
                if robot.is_ready()? { "true" } else { "false" }
            );
            // 若仅单个执行器组发生驱动故障或硬限位锁存（非整机急停），可使用组级 clear_fault()。
            let grp_res = arm.clear_fault("example_group_recovery")?;
            println!(
                "After group clear_fault: ok={}",
                if grp_res.ok { "true" } else { "false" }
            );
        }
        Ok(())
    })();
    if do_motion_cleanup {
        if let Some(cap) = &group_cap {
            if let Ok(arm) = robot.arm(&args.group) {
                // 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
                let res = if !cap.has_brake && cap.supported_modes.iter().any(|m| m == "DAMPING") {
                    arm.safe_disable(0.3, 2.5).or_else(|_| arm.disable(false))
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
    // 按错误类型分类输出排查方向：协议不匹配 / TLS 信任失败 / 业务 RPC 错误 / 其他 SDK 错误。
    if let Err(err) = run(&args) {
        if err.is_protocol_mismatch() {
            eprintln!(
                "Protocol mismatch (expected major {:?}): {err}",
                err.expected_protocol_major()
            );
        } else if err.is_tls_pin() {
            eprintln!("TLS trust error: {err}");
        } else if let Some(status) = err.status() {
            eprintln!("RPC error {} ({}): {err}", status.code, status.name);
        } else {
            eprintln!("SDK error: {err}");
        }
        std::process::exit(1);
    }
}
