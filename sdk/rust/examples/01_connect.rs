//! 01_connect — 连接机器人网关并打印握手身份信息（只读入门示例）。
//!
//! # 适用场景
//! 第一次接入 Shidou 机器人时，用于验证网络可达性、TLS 1.3 信任校验，
//! 以及本机 SDK 与网关的协议契约（`protocol_major` / `schema_hash`）是否兼容。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读建连，不会抢占控制租约，
//! 也不会使能或驱动任何电机，可在真机上直接安全运行。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 01_connect -- gateway.local
//! cargo run -p shidou-sdk --example 01_connect -- gateway.local --port 7443
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 命令行参数无效；`1` = SDK 或运行时错误。

use shidou_sdk::{Error, Robot, RobotOptions};

struct Args {
    host: String,
    port: u16,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 01_connect [HOST] [--port PORT]");
    println!();
    println!("连接机器人网关并打印握手身份信息（只读，不获取控制权、不使能电机）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1，真机常用 gateway.local）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 01_connect -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 01_connect -- 127.0.0.1 --port 7443");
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
    // read_only(true) 以 viewer 角色只读建连，避免抢占他人控制权。
    // connect_with() 内部自动完成 TLS 1.3 信任链校验与 hello 协议握手。
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(true);
    let robot = Robot::connect_with(options)?;
    // 排查连不上或版本不匹配时，优先核对 sn / role / protocol_major / schema_hash。
    println!("Connected to {} as {}", robot.sn(), robot.role());
    println!("  protocol_major: {}", robot.protocol_major());
    println!("  schema_hash: {}", robot.schema_hash());
    println!("  spec_semver: {}", robot.spec_semver());
    // 显式关闭连接，释放 TLS 会话与后台线程资源。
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
