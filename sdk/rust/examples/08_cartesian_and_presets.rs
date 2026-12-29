//! 08_cartesian_and_presets — 命名预设姿态与笛卡尔位姿控制（`Result` 返回值检查风格）。
//!
//! # 适用场景
//! 1. 演示通过 Rust `Result` 与 `CommandResult::{ok, code, message}` 显式处理错误；
//! 2. 演示 `move_preset()`（如 `home` / `ready` / `park`）与 `move_pose()`（基座坐标系末端位姿，单位 m）。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅做只读预检，不会使能或运动。
//! - 传入 `--allow-motion` 后才会执行预设姿态和笛卡尔位姿运动，请确认周边无障碍、急停在手边。
//! - 退出或异常时自动安全失能（支持阻尼时先阻尼缓降）、释放租约并断开连接。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 08_cartesian_and_presets -- gateway.local --group right_arm --preset home --allow-motion
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = 使能失败或 SDK/运行错误。

use std::thread;
use std::time::{Duration, Instant};

use shidou_sdk::{
    system_health_name, system_mode_name, Error, GroupCapability, Pose, PoseMoveOptions, Robot,
    RobotOptions,
};

const ARM_GROUPS: &[&str] = &["left_arm", "right_arm"];

struct Args {
    host: String,
    port: u16,
    group: String,
    preset: String,
    allow_motion: bool,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            group: "left_arm".to_string(),
            preset: "home".to_string(),
            allow_motion: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 08_cartesian_and_presets [HOST] [--port PORT] [--group GROUP]");
    println!("                               [--preset NAME] [--allow-motion]");
    println!();
    println!("通过 Result 与 CommandResult 检查执行命名预设姿态与笛卡尔位姿移动（默认空跑）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）");
    println!("  --preset NAME     命名预设姿态，如 home / ready / park（默认: home）");
    println!("  --allow-motion    确认周边安全后真正执行预设姿态和笛卡尔位姿移动");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 08_cartesian_and_presets -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 08_cartesian_and_presets -- gateway.local --group right_arm --preset home --allow-motion");
    println!();
    println!("退出码: 0=成功/空跑/跳过，2=参数错误，1=使能失败或运行错误");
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
            "--preset" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--preset requires a preset name".to_string())?;
                args.preset = value.clone();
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

fn is_terminal_state(state: &str) -> bool {
    matches!(
        state,
        "SUCCEEDED" | "DONE" | "FAILED" | "CANCELED" | "CANCELLED" | "ABORTED"
    )
}

fn wait_for_action(robot: &Robot, action_id: &str, timeout_s: f64) {
    if action_id.is_empty() {
        thread::sleep(Duration::from_millis(500));
        return;
    }
    let deadline = Instant::now() + Duration::from_secs_f64(timeout_s);
    while Instant::now() < deadline {
        match robot.action_status(action_id) {
            Ok(res) => {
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
            Err(err) => {
                println!("Action status error: {err}");
                return;
            }
        }
        thread::sleep(Duration::from_millis(100));
    }
    println!("Action {action_id} wait timed out after {timeout_s:.1} s");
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
        if matches!(health, "ESTOP" | "FAULT" | "SAFE_STOP") || matches!(sys_mode, "ESTOP" | "FAULT") {
            println!("Skipped: robot health={health} system_mode={sys_mode}");
            return Ok(());
        }
        println!("Preflight: group={} preset={} health={health}", args.group, args.preset);
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to run preset and Cartesian move");
            return Ok(());
        }
        group_cap = Some(found);
        do_motion_cleanup = true;
        let arm = robot.arm(&args.group)?;
        // 显式检查 Result 与 CommandResult::ok，不依赖异常中断控制流。
        match arm.enable(None) {
            Ok(res) if res.ok => println!("Enable: ok=true"),
            Ok(res) => {
                eprintln!("Enable failed ({}): {}", res.code, res.message);
                return Err(Error::Sdk(res.message));
            }
            Err(err) => {
                eprintln!("Enable failed: {err}");
                return Err(err);
            }
        }
        // speed 为 0..1 的归一化速度比例；预设名称由机型模型文件定义。
        match arm.move_preset(&args.preset, 0.3) {
            Ok(res) => {
                println!(
                    "Preset {}: ok={} code={} action_id={}",
                    args.preset,
                    if res.ok { "true" } else { "false" },
                    res.code,
                    if res.action_id.is_empty() { "-" } else { &res.action_id }
                );
                if res.ok {
                    wait_for_action(&robot, &res.action_id, 5.0);
                }
            }
            Err(err) => println!("Preset {} error: {err}", args.preset),
        }
        // 笛卡尔位姿使用基座右手坐标系（单位: 米 m）：x 向前、y 向左、z 向上。
        let y_pos = if args.group == "left_arm" { 0.15 } else { -0.15 };
        let pose = Pose::xyz(0.35, y_pos, 0.45);
        let pose_opts = PoseMoveOptions {
            speed: 0.3,
            ..PoseMoveOptions::default()
        };
        match arm.move_pose(pose, &pose_opts) {
            Ok(res) => {
                println!(
                    "Move pose ({:.2}, {:.2}, {:.2}): ok={} code={} action_id={}",
                    pose.x,
                    pose.y,
                    pose.z,
                    if res.ok { "true" } else { "false" },
                    res.code,
                    if res.action_id.is_empty() { "-" } else { &res.action_id }
                );
                if res.ok {
                    wait_for_action(&robot, &res.action_id, 5.0);
                }
            }
            Err(err) => println!("Move pose error: {err}"),
        }
        Ok(())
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
