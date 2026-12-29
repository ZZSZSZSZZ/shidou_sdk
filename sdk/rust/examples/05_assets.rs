//! 05_assets — 拉取并缓存机器人模型资源（URDF / SRDF / 网格，只读示例）。
//!
//! # 适用场景
//! 可视化、规划或仿真程序需要本地 URDF/SRDF 和网格时使用。
//! 资源经网关 `:8443` HTTPS 资产面下载，并按 `assets_sha256` 校验落盘；
//! 机型摘要未变时二次调用直接命中缓存（`cache_hit = true`，零下载）。
//! 提示：不传 `--cache-dir` 时默认落在系统临时目录；正式业务建议指定持久化目录。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读连接，不会抢占控制权或使能电机。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 05_assets -- gateway.local --cache-dir /var/cache/shidou_assets
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 命令行参数无效；`1` = SDK 或运行时错误。

use std::path::PathBuf;

use shidou_sdk::{AssetSyncResult, Error, Robot, RobotOptions};

struct Args {
    host: String,
    port: u16,
    https_port: u16,
    cache_dir: Option<String>,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            https_port: 8443,
            cache_dir: None,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 05_assets [HOST] [--port PORT] [--https-port PORT] [--cache-dir DIR]");
    println!();
    println!("从网关 HTTPS 资产面拉取 URDF/SRDF/网格模型资源并演示本地缓存命中（只读）。");
    println!();
    println!("参数说明:");
    println!("  HOST                网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT         网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --https-port PORT   网关模型资源 HTTPS 端口，范围 1..65535（默认: 8443）");
    println!("  --cache-dir DIR     本地模型缓存目录（默认: <系统临时目录>/shidou-assets-example）");
    println!("  -h, --help          显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 05_assets -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 05_assets -- gateway.local --cache-dir /var/cache/shidou_assets");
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
            "--https-port" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--https-port requires a value".to_string())?;
                args.https_port = parse_port(value, "--https-port")?;
            }
            "--cache-dir" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--cache-dir requires a path".to_string())?;
                args.cache_dir = Some(value.clone());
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

fn print_result(result: &AssetSyncResult) {
    println!("  cache_hit: {}", if result.cache_hit { "true" } else { "false" });
    println!("  files_downloaded: {}", result.files_downloaded);
    println!("  cache_path: {}", result.cache_path.display());
}

fn run(args: &Args, cache_dir: PathBuf) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .https_port(args.https_port)
        .read_only(true)
        .cache_dir(cache_dir);
    let robot = Robot::connect_with(options)?;
    // 首次调用按 assets_sha256 校验并下载缺失资源。
    println!("First call (downloads if needed):");
    print_result(&robot.fetch_model_assets_cached(None, 20.0)?);
    // 第二次调用直接命中本地缓存（cache_hit=true, files_downloaded=0）。
    println!("Second call:");
    print_result(&robot.fetch_model_assets_cached(None, 20.0)?);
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
    // 未指定时回落到系统临时目录；正式业务应用建议配置持久化目录避免重复下载。
    let cache_dir = match &args.cache_dir {
        Some(dir) if dir.trim().is_empty() => {
            eprintln!("Error: --cache-dir must not be empty");
            std::process::exit(2);
        }
        Some(dir) => PathBuf::from(dir),
        None => std::env::temp_dir().join("shidou-assets-example"),
    };
    if let Err(err) = run(&args, cache_dir) {
        eprintln!("Error: {err}");
        std::process::exit(1);
    }
}
