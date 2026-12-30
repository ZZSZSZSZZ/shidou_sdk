//! 09_gripper_lift_chassis — 控制夹爪、升降推杆与差速底盘子系统（高层 `Robot` 接口）。
//!
//! # 适用场景
//! 演示三个非臂类子系统的控制方法与各自的安全收尾差异：
//! - 夹爪（`grippers`）：支持 `left`/`right`/`both` 开合，支持阻尼时优先 `safe_disable()`；
//! - 升降推杆（`lift`）：高度单位为米（如 `0.10 m`），不支持 `DAMPING` / `ZERO_TORQUE`，直接 `disable()`；
//! - 差速底盘（`chassis`）：250 ms 安全看门狗，须以低于 `hold_ms` 的周期续喂速度，结束先 `stop()` 再 `disable()`。
//!
//! # 安全说明
//! - 默认空跑（dry run）：仅做只读预检，不运动。
//! - 传入 `--allow-motion` 后才会驱动所选子系统；运行底盘前请确保车辆周边宽敞、急停在手边。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 09_gripper_lift_chassis -- gateway.local --subsystem all --allow-motion
//! ```
//!
//! # 退出码
//! `0` = 成功 / 空跑 / 跳过；`2` = 参数错误；`1` = SDK/运行错误。

use std::thread;
use std::time::Duration;

use shidou_sdk::{
    system_health_name, system_mode_name, Error, GripperOptions, GroupCapability, Robot,
    RobotOptions,
};

struct Args {
    host: String,
    port: u16,
    subsystem: String,
    allow_motion: bool,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            subsystem: "all".to_string(),
            allow_motion: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 09_gripper_lift_chassis [HOST] [--port PORT] [--subsystem NAME] [--allow-motion]");
    println!();
    println!("演示夹爪（gripper）、升降推杆（lift）与差速底盘（chassis）的控制与安全收尾（默认空跑）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --subsystem NAME  要测试的子系统: all / gripper / lift / chassis（默认: all）");
    println!("  --allow-motion    确认周边安全后真正使能并驱动所选子系统");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 09_gripper_lift_chassis -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 09_gripper_lift_chassis -- gateway.local --subsystem gripper --allow-motion");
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
            "--port" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
            }
            "--subsystem" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--subsystem requires a name".to_string())?;
                if !matches!(value.as_str(), "all" | "gripper" | "lift" | "chassis") {
                    return Err("--subsystem must be all, gripper, lift or chassis".to_string());
                }
                args.subsystem = value.clone();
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
    let mut enabled: Vec<(String, GroupCapability)> = Vec::new();
    let outcome = (|| -> Result<(), Error> {
        let caps = robot.capabilities()?;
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
        // 根据当前机型变体过滤可用子系统（如无底盘变体自动跳过 chassis）。
        let wanted: Vec<&str> = match args.subsystem.as_str() {
            "all" => vec!["grippers", "lift", "chassis"],
            "gripper" => vec!["grippers"],
            other => vec![other],
        };
        let available: Vec<(String, GroupCapability)> = wanted
            .into_iter()
            .filter_map(|name| caps.group(name).map(|cap| (name.to_string(), cap)))
            .collect();
        if available.is_empty() {
            println!("Skipped: none of the requested subsystems reported by the robot");
            return Ok(());
        }
        let names: Vec<&str> = available.iter().map(|(n, _)| n.as_str()).collect();
        println!("Preflight: available={}", names.join(", "));
        if !args.allow_motion {
            println!("Dry run: pass --allow-motion to exercise subsystems");
            return Ok(());
        }
        for (name, cap) in available {
            match name.as_str() {
                "grippers" => {
                    // 夹爪支持 left / right / both。
                    println!("Gripper: enable -> open -> close");
                    robot.gripper().enable(None)?;
                    enabled.push((name, cap));
                    let gopts = GripperOptions {
                        side: "both".to_string(),
                        ..GripperOptions::default()
                    };
                    let open_res = robot.gripper().open(&gopts)?;
                    println!("  open: ok={}", if open_res.ok { "true" } else { "false" });
                    thread::sleep(Duration::from_millis(300));
                    let close_res = robot.gripper().close(&gopts)?;
                    println!("  close: ok={}", if close_res.ok { "true" } else { "false" });
                    thread::sleep(Duration::from_millis(300));
                }
                "lift" => {
                    // 升降推杆不支持 DAMPING / ZERO_TORQUE；基于当前位置仅做 0.02 m（2 cm）相对微动，
                    // 避免真机因绝对目标过低发生大幅下降。
                    let mut target_h = 0.10;
                    if let (Some(jcap), Some(motion)) = (cap.joints.first(), state.motion.as_ref()) {
                        if let Some(item) = motion.joints.iter().find(|j| j.joint_name == jcap.joint_name) {
                            target_h = item.position + 0.02;
                            if jcap.soft_upper > jcap.soft_lower {
                                if target_h > jcap.soft_upper {
                                    target_h = item.position - 0.02;
                                }
                                target_h = target_h.clamp(jcap.soft_lower, jcap.soft_upper);
                            }
                        }
                    }
                    println!("Lift: enable -> move_to({target_h:.3} m)");
                    robot.lift().enable(None)?;
                    enabled.push((name, cap));
                    let res = robot.lift().move_to(
                        target_h,
                        &shidou_sdk::LiftMoveOptions {
                            max_vel: 0.05,
                            ..Default::default()
                        },
                    )?;
                    println!("  move_to: ok={}", if res.ok { "true" } else { "false" });
                    thread::sleep(Duration::from_millis(300));
                }
                "chassis" => {
                    // 底盘内置 250 ms 安全看门狗：每 100 ms 续喂一次（hold_ms = 250），超时自动停车。
                    println!("Chassis: enable -> 500 ms velocity stream -> stop");
                    robot.chassis().enable(None)?;
                    enabled.push((name, cap));
                    for _ in 0..5 {
                        let _ = robot.chassis().stream_velocity(0.05, 0.0, 250);
                        thread::sleep(Duration::from_millis(100));
                    }
                    let stop_res = robot.chassis().stop()?;
                    println!("  stop: ok={}", if stop_res.ok { "true" } else { "false" });
                }
                _ => {}
            }
        }
        Ok(())
    })();
    // 按各子系统物理特性安全收尾：夹爪优先阻尼缓降；升降直接失能；底盘先 stop 再失能。
    for (name, cap) in enabled {
        match name.as_str() {
            "grippers" => {
                if cap.supported_modes.iter().any(|m| m == "DAMPING") {
                    if robot.gripper().safe_disable(0.3, 2.5).is_err() {
                        let _ = robot.gripper().disable(false);
                    }
                } else {
                    let _ = robot.gripper().disable(false);
                }
            }
            "lift" => {
                let _ = robot.lift().disable(false);
            }
            "chassis" => {
                let _ = robot.chassis().stop();
                let _ = robot.chassis().disable(false);
            }
            _ => {}
        }
    }
    robot.release_control(None);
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
