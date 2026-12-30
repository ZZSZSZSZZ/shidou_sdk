//! 02_query_state — 一次性查询机器人全局状态快照（只读示例）。
//!
//! # 适用场景
//! 发起运动指令前快速检查整机健康度、系统模式、就绪标志、急停锁存状态，
//! 以及各执行器组状态与当前生效控制模式。
//! 注：本例为一次性快照查询；高频持续监听请参考 `04_subscribe.rs`。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读连接，不会抢占控制权或使能电机。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 02_query_state -- gateway.local
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 命令行参数无效；`1` = SDK 或运行时错误。

use shidou_sdk::{
    control_mode_name, group_state_name, system_health_name, system_mode_name, Error, Robot,
    RobotOptions,
};

struct Args {
    host: String,
    port: u16,
    joints: bool,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            joints: false,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 02_query_state [HOST] [--port PORT] [--joints]");
    println!();
    println!("一次性查询机器人全局状态、就绪标志、急停状态与各执行器组状态（只读）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --joints          展开打印所有在线关节的当前位置/速度/力矩");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 02_query_state -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 02_query_state -- gateway.local --joints");
    println!("  cargo run -p shidou-sdk --example 02_query_state -- 127.0.0.1 --port 7443");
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
            "--joints" => args.joints = true,
            "--port" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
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

fn bool_text(value: bool) -> &'static str {
    if value { "true" } else { "false" }
}

fn run(args: &Args) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(true);
    let robot = Robot::connect_with(options)?;
    // state() 为一次性快照；持续监听状态变化请使用 04_subscribe.rs。
    let state = robot.state()?;
    // is_ready() 与 is_estopped() 是发起运动前最常用的快速就绪检查。
    let ready = robot.is_ready()?;
    let estopped = robot.is_estopped()?;
    // 使用 SDK 提供的 *_name() 转换枚举，避免业务代码硬编码数字枚举值。
    let sys_mode = state
        .motion
        .as_ref()
        .map(|motion| system_mode_name(motion.system_mode))
        .unwrap_or("UNSPECIFIED");
    println!("Machine: {}", state.sn);
    println!("  health: {}", system_health_name(state.system_health));
    println!("  system_mode: {sys_mode}");
    println!("  ready: {}", bool_text(ready));
    println!("  estop_latched: {}", bool_text(estopped));
    let groups = state.motion.as_ref().map(|m| m.groups.len()).unwrap_or(0);
    let joints = state.motion.as_ref().map(|m| m.joints.len()).unwrap_or(0);
    println!("  groups: {groups}");
    if let Some(motion) = state.motion.as_ref() {
        for group in &motion.groups {
            let fault_suffix = if group.active_fault_code != 0 {
                if group.active_fault_short.is_empty() {
                    format!(" fault=0x{:x}", group.active_fault_code)
                } else {
                    format!(" fault=0x{:x} ({})", group.active_fault_code, group.active_fault_short)
                }
            } else {
                String::new()
            };
            println!(
                "    {}: state={} active_mode={}{fault_suffix}",
                group.group_name,
                group_state_name(group.state),
                control_mode_name(group.active_mode)
            );
        }
    }
    println!("  joints: {joints}");
    if args.joints {
        if let Some(motion) = state.motion.as_ref() {
            // 过滤掉 COMM_LOST（枚举值 6）掉线关节，仅打印当前在线关节的实时反馈。
            let online: Vec<_> = motion
                .joints
                .iter()
                .filter(|item| item.state.value() != 6)
                .collect();
            if online.is_empty() {
                println!("    No online joints");
            } else {
                for item in online {
                    println!(
                        "    {}: pos={:.4} vel={:.4} torque={:.4}",
                        item.joint_name, item.position, item.velocity, item.torque
                    );
                }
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
