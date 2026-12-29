//! 03_capabilities — 查询机型变体、各执行器组支持模式与关节物理限位（只读示例）。
//!
//! # 适用场景
//! 不同机型、出厂变体或电机型号（如灵足 / EYOU）的支持模式、无扰切换集合、
//! 软限位、速度/力矩上限及 MIT 增益上限均可能不同。
//! 控制前应先调用 `capabilities()` 动态读取，避免硬编码参数。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读连接，不会抢占控制权或使能电机。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 03_capabilities -- gateway.local --group right_arm
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 命令行参数无效；`1` = SDK 或运行时错误。

use shidou_sdk::{Error, Robot, RobotOptions};

struct Args {
    host: String,
    port: u16,
    group: String,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            group: "left_arm".to_string(),
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 03_capabilities [HOST] [--port PORT] [--group GROUP]");
    println!();
    println!("打印机器人机型变体、各执行器组支持的控制模式与指定组的关节限位（只读）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --group GROUP     要展开打印关节限位的组名，如 left_arm / right_arm / grippers / lift / chassis（默认: left_arm）");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 03_capabilities -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 03_capabilities -- gateway.local --group right_arm");
    println!();
    println!("退出码: 0=成功，2=参数错误，1=SDK/运行错误");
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
            "--port" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
            }
            "--group" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--group requires a group name".to_string())?;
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
        .read_only(true);
    let robot = Robot::connect_with(options)?;
    // 始终以设备实时上报的 capabilities() 为准，避免硬编码软限位与模式集合。
    let caps = robot.capabilities()?;
    println!("Model: {} (variant: {})", caps.model_code, caps.variant);
    println!("Groups:");
    for group in &caps.groups {
        // default_mode: 默认使能模式；supported_modes: 支持模式；
        // bumpless_modes: 可在线无扰切换（无需先失能）的模式集合；
        // has_brake: 带抱闸手臂（如 H1 EYOU PHU）disable() 会自动抱闸锁止；
        //            无抱闸手臂（如 S1 灵足）建议使用 safe_disable() 先阻尼缓降。
        println!("  {}:", group.group_name);
        println!("    default_mode: {}", group.default_mode);
        println!("    supported_modes: {}", group.supported_modes.join(", "));
        println!("    bumpless_modes: {}", group.bumpless_modes.join(", "));
        println!(
            "    has_brake: {}",
            if group.has_brake { "true" } else { "false" }
        );
    }
    match caps.group(&args.group) {
        None => println!("{}: not reported", args.group),
        Some(selected) => {
            println!("{} joints:", args.group);
            for joint in &selected.joints {
                // 单位说明（已归一化至统一 URDF 正方向）：
                //   driver: 执行器驱动型号；brake: 是否带机械抱闸
                //   soft=[lower, upper]: 软限位（手臂 rad；夹爪 0..1；升降推杆 m）
                //   max_vel / max_torque: 最大速度（rad/s 或 m/s）与最大力矩（Nm）
                //   default_mit=[kp, kd]: 模型推荐默认 MIT 增益；mit_kp_max/mit_kd_max: 上限
                let driver_part = if joint.driver.is_empty() {
                    String::new()
                } else {
                    format!(" driver={}", joint.driver)
                };
                println!(
                    "  {}: motor_id={}{driver_part} brake={} soft=[{:.2}, {:.2}] max_vel={:.2} max_torque={:.2} default_mit=[{:.1}, {:.1}] mit_kp_max={:.1} mit_kd_max={:.1}",
                    joint.joint_name,
                    joint.motor_id,
                    if joint.has_brake { "true" } else { "false" },
                    joint.soft_lower,
                    joint.soft_upper,
                    joint.max_vel,
                    joint.max_torque,
                    joint.default_mit_kp,
                    joint.default_mit_kd,
                    joint.mit_kp_max,
                    joint.mit_kd_max
                );
            }
        }
    }
    robot.close();
    println!("Connection closed");
    Ok(())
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
