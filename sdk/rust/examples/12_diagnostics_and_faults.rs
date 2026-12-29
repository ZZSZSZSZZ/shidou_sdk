//! 12_diagnostics_and_faults — 一键读取身份、控制归属、网关状态、传感器、控制器、故障历史与诊断（只读）。
//!
//! # 适用场景
//! 日常巡检、排查控制租约被谁占用、查看最近故障账本或确认网关/传感器在线状态时使用。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读连接，不会抢占控制权，也不会使能电机。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 12_diagnostics_and_faults -- gateway.local --fault-limit 20
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 参数错误；`1` = SDK/运行错误。

use shidou_sdk::json::Value;
use shidou_sdk::{Error, Robot, RobotOptions};

struct Args {
    host: String,
    port: u16,
    fault_limit: u32,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            fault_limit: 10,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 12_diagnostics_and_faults [HOST] [--port PORT] [--fault-limit N]");
    println!();
    println!("只读汇总机器人身份、控制权归属、网关状态、传感器、控制器、活跃动作、故障历史与诊断。");
    println!();
    println!("参数说明:");
    println!("  HOST               网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT        网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --fault-limit N    拉取最近故障历史的最大条数，范围 1..100（默认: 10）");
    println!("  -h, --help         显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 12_diagnostics_and_faults -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 12_diagnostics_and_faults -- gateway.local --fault-limit 20");
    println!();
    println!("退出码: 0=成功，2=参数错误，1=SDK/运行错误");
}

fn parse_uint_range(text: &str, name: &str, min_v: u32, max_v: u32) -> Result<u32, String> {
    let value: u32 = text.parse().map_err(|_| format!("invalid {name} value"))?;
    if value < min_v || value > max_v {
        return Err(format!("invalid {name} value (must be in {min_v}..{max_v})"));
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
            "--port" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_uint_range(value, "--port", 1, 65535)? as u16;
            }
            "--fault-limit" => {
                index += 1;
                let value = argv
                    .get(index)
                    .ok_or_else(|| "--fault-limit requires a value".to_string())?;
                args.fault_limit = parse_uint_range(value, "--fault-limit", 1, 100)?;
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

fn str_field<'a>(obj: &'a Value, key: &str, fallback: &'a str) -> &'a str {
    obj.get(key).and_then(Value::as_str).unwrap_or(fallback)
}

fn array_len(obj: &Value, key: &str) -> usize {
    obj.get(key)
        .and_then(Value::as_array)
        .map(|arr| arr.len())
        .unwrap_or(0)
}

fn format_item_names(obj: &Value, key: &str) -> String {
    let Some(items) = obj.get(key).and_then(Value::as_array) else {
        return String::new();
    };
    let mut names = Vec::new();
    for item in items {
        if item.is_object() {
            let name = str_field(item, "name", str_field(item, "id", ""));
            let state = str_field(item, "state", "");
            if !name.is_empty() && !state.is_empty() {
                names.push(format!("{name}({state})"));
            } else if !name.is_empty() {
                names.push(name.to_string());
            }
        } else if let Some(s) = item.as_str() {
            names.push(s.to_string());
        }
    }
    names.join(", ")
}

fn run(args: &Args) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(true);
    // 只读 viewer 角色建连，对运行中的机器人零干扰。
    let robot = Robot::connect_with(options)?;
    let client = robot.client();

    // 1. 设备身份
    let identity = client.get_identity(5.0)?;
    let default_sn = robot.sn();
    let sn = str_field(&identity, "sn", &default_sn);
    let alias = str_field(&identity, "alias", str_field(&identity, "model", "-"));
    let sku = str_field(&identity, "hardware_sku", str_field(&identity, "variant", "-"));
    println!("Identity: sn={sn} alias={alias} sku={sku}");

    // 2. 控制租约归属
    let ownership = client.get_ownership(5.0)?;
    let lease_count = array_len(&ownership, "leases");
    println!("Ownership: active_leases={lease_count}");
    if let Some(leases) = ownership.get("leases").and_then(Value::as_array) {
        for entry in leases {
            let owner = str_field(entry, "owner_id", str_field(entry, "display_name", "-"));
            let mask = entry.get("group_mask").and_then(Value::as_u64).unwrap_or(0);
            println!("  lease owner={owner} group_mask=0x{mask:x}");
        }
    }

    // 3. 网关状态
    let gw = client.get_gateway_status(5.0)?;
    let https_state = if gw.get("https").map(|v| v.is_object()).unwrap_or(false) {
        "enabled"
    } else {
        "n/a"
    };
    println!("Gateway: status={} https={https_state}", str_field(&gw, "status", "ok"));

    // 4. 传感器列表
    let sensors = client.list_sensors(5.0)?;
    let sensor_names = format_item_names(&sensors, "sensors");
    if sensor_names.is_empty() {
        println!("Sensors: {}", array_len(&sensors, "sensors"));
    } else {
        println!("Sensors: {} [{sensor_names}]", array_len(&sensors, "sensors"));
    }

    // 5. 控制器列表
    let controllers = client.list_controllers(5.0)?;
    let ctrl_names = format_item_names(&controllers, "controllers");
    if ctrl_names.is_empty() {
        println!("Controllers: {}", array_len(&controllers, "controllers"));
    } else {
        println!(
            "Controllers: {} [{ctrl_names}]",
            array_len(&controllers, "controllers")
        );
    }

    // 6. 活跃异步动作
    let active = client.list_active_actions(5.0)?;
    println!("Active actions: {}", array_len(&active, "actions"));

    // 7. 最近故障历史
    let faults = client.get_fault_history(args.fault_limit, 5.0)?;
    let fault_count = array_len(&faults, "faults");
    println!("Fault history (limit={}): {fault_count}", args.fault_limit);
    if let Some(items) = faults.get("faults").and_then(Value::as_array) {
        for entry in items.iter().take(5) {
            let code = str_field(entry, "code", str_field(entry, "fault_code", "-"));
            let summary = str_field(
                entry,
                "message",
                str_field(entry, "short_code", str_field(entry, "summary", "")),
            );
            if summary.is_empty() {
                println!("  fault code={code}");
            } else {
                println!("  fault code={code} {summary}");
            }
        }
    }

    // 8. 综合诊断
    let diag = client.get_diagnostics(5.0)?;
    println!(
        "Diagnostics: status={} checks={}",
        str_field(&diag, "status", "ok"),
        array_len(&diag, "checks")
    );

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
