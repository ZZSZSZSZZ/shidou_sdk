//! 04_subscribe — 实时订阅全局状态与关节反馈（回调 / 轮询双模式，只读示例）。
//!
//! # 适用场景
//! - 回调模式（默认）：后台分发线程收到消息即触发闭包，共享数据需 `Arc<Mutex<...>>`，勿做耗时阻塞；
//! - 轮询模式（`--poll`）：通过 `subscribe(..., None, 64)` 在自有主循环主动调用 `next_event()` 拉取，
//!   无回调线程竞争。
//!
//! # 重要提示
//! 切勿对同一个订阅对象同时混用回调和轮询；有界队列满时会自动丢弃最旧帧防阻塞。
//!
//! # 安全说明
//! 以 `read_only = true`（`viewer` 角色）只读连接，不会抢占控制权或使能电机。
//!
//! # 运行用法（复制即用）
//! ```bash
//! cargo run -p shidou-sdk --example 04_subscribe -- gateway.local
//! cargo run -p shidou-sdk --example 04_subscribe -- gateway.local --poll --duration 5
//! ```
//!
//! # 退出码
//! `0` = 成功；`2` = 命令行参数无效；`1` = SDK 或运行时错误。

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use shidou_sdk::{
    mapping, system_health_name, system_mode_name, Error, Robot, RobotOptions,
};
use shidou_spec::messages as M;

struct Args {
    host: String,
    port: u16,
    poll: bool,
    duration_s: f64,
    help: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            poll: false,
            duration_s: 2.0,
            help: false,
        }
    }
}

fn print_help() {
    println!("用法: 04_subscribe [HOST] [--port PORT] [--poll] [--duration SEC]");
    println!();
    println!("实时订阅全局状态与关节反馈，演示回调模式（默认）与无锁轮询模式（--poll）。");
    println!();
    println!("参数说明:");
    println!("  HOST              网关主机名或 IP（默认: 127.0.0.1）");
    println!("  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）");
    println!("  --poll            改用轮询模式（next_event）接收，适合自有控制主循环");
    println!("  --duration SEC    监听时长（秒），范围 (0, 30]（默认: 2.0）");
    println!("  -h, --help        显示本帮助信息");
    println!();
    println!("使用示例:");
    println!("  cargo run -p shidou-sdk --example 04_subscribe -- gateway.local");
    println!("  cargo run -p shidou-sdk --example 04_subscribe -- gateway.local --poll --duration 5");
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

fn parse_duration(text: &str) -> Result<f64, String> {
    let value: f64 = text.parse().map_err(|_| "invalid --duration value".to_string())?;
    if !(value > 0.0 && value <= 30.0) {
        return Err("--duration must be in (0, 30]".to_string());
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
            "--poll" => args.poll = true,
            "--port" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--port requires a value".to_string())?;
                args.port = parse_port(value, "--port")?;
            }
            "--duration" => {
                index += 1;
                let value = argv.get(index).ok_or_else(|| "--duration requires a value".to_string())?;
                args.duration_s = parse_duration(value)?;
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

fn print_summary(
    state_count: u64,
    feedback_count: u64,
    latest_state: Option<&M::RobotGlobalState>,
    latest_feedback: Option<&M::ActuatorFeedback>,
) {
    println!("Global state updates: {state_count}");
    println!("Motion feedback updates: {feedback_count}");
    match latest_state {
        None => println!("No global state received"),
        Some(state) => {
            let sys_mode = state
                .motion
                .as_ref()
                .map(|motion| system_mode_name(motion.system_mode))
                .unwrap_or("UNSPECIFIED");
            println!(
                "Latest state: health={} system_mode={sys_mode}",
                system_health_name(state.system_health)
            );
        }
    }
    match latest_feedback {
        None => println!("No motion feedback received"),
        Some(feedback) => {
            // 过滤掉 COMM_LOST（枚举值 6）掉线关节，仅打印在线关节反馈。
            let online_items: Vec<_> = feedback
                .items
                .iter()
                .filter(|item| item.state.value() != 6)
                .collect();
            println!(
                "Latest feedback: tick_seq={} items={} online={}",
                feedback.tick_seq,
                feedback.items.len(),
                online_items.len()
            );
            // pos/vel/torque 已归一化至 URDF 关节方向（旋转关节 rad、rad/s、Nm）。
            for item in &online_items {
                println!(
                    "  {}: pos={:.4} vel={:.4} torque={:.4}",
                    item.joint_name, item.position, item.velocity, item.torque
                );
            }
            if online_items.is_empty() {
                println!("  No online joints");
            }
        }
    }
}

struct StateInfo {
    count: u64,
    latest: Option<M::RobotGlobalState>,
}

struct FeedbackInfo {
    count: u64,
    latest: Option<M::ActuatorFeedback>,
}

fn run(args: &Args) -> Result<(), Error> {
    let options = RobotOptions::with_host(&args.host)
        .port(args.port)
        .read_only(true);
    let robot = Robot::connect_with(options)?;
    if args.poll {
        // 轮询模式：回调传 None，queue_size = 64（有界队列，满时丢弃最旧帧防阻塞）。
        // 切勿对同一订阅同时注册回调并调用 next_event()。
        let state_sub = robot
            .client()
            .subscribe("shidou/telemetry/snapshot", None, 64)?;
        let feedback_sub = robot
            .client()
            .subscribe("shidou/telemetry/motion", None, 64)?;
        println!("Polling for {:.1} seconds...", args.duration_s);
        let deadline = Instant::now() + Duration::from_secs_f64(args.duration_s);
        let mut state_count = 0u64;
        let mut feedback_count = 0u64;
        let mut latest_state: Option<M::RobotGlobalState> = None;
        let mut latest_feedback: Option<M::ActuatorFeedback> = None;
        while Instant::now() < deadline {
            if let Some(frame) = state_sub.next_event(Some(Duration::from_millis(50))) {
                let payload = frame.get("payload").unwrap_or(&frame);
                state_count += 1;
                latest_state = Some(mapping::global_state_from_payload(
                    payload,
                    None,
                    Some(&frame),
                ));
            }
            if let Some(frame) = feedback_sub.next_event(Some(Duration::from_millis(50))) {
                let payload = frame.get("payload").unwrap_or(&frame);
                feedback_count += 1;
                latest_feedback = Some(mapping::actuator_feedback_from_payload(
                    payload,
                    None,
                    Some(&frame),
                ));
            }
        }
        // 收尾顺序：先关闭所有订阅，再关闭连接。
        let state_dropped = state_sub.dropped();
        let feedback_dropped = feedback_sub.dropped();
        state_sub.close();
        feedback_sub.close();
        print_summary(
            state_count,
            feedback_count,
            latest_state.as_ref(),
            latest_feedback.as_ref(),
        );
        // 若 dropped > 0，说明业务消费速度跟不上推送频率，可增大 queue_size 或精简处理逻辑。
        println!("Queue stats: state_dropped={state_dropped} feedback_dropped={feedback_dropped}");
    } else {
        // 回调模式：回调在后台分发线程执行，通过 Arc<Mutex<_>> 安全共享数据，勿做耗时操作。
        let state_info = Arc::new(Mutex::new(StateInfo {
            count: 0,
            latest: None,
        }));
        let feedback_info = Arc::new(Mutex::new(FeedbackInfo {
            count: 0,
            latest: None,
        }));
        let state_target = Arc::clone(&state_info);
        let feedback_target = Arc::clone(&feedback_info);
        let state_sub = robot.on_global_state(
            move |state| {
                let mut info = state_target.lock().unwrap_or_else(|e| e.into_inner());
                info.count += 1;
                info.latest = Some(state.clone());
            },
            64,
        )?;
        let feedback_sub = robot.on_motion_feedback(
            move |feedback| {
                let mut info = feedback_target.lock().unwrap_or_else(|e| e.into_inner());
                info.count += 1;
                info.latest = Some(feedback.clone());
            },
            64,
        )?;
        println!("Listening for {:.1} seconds...", args.duration_s);
        thread::sleep(Duration::from_secs_f64(args.duration_s));
        // 先关闭订阅停止回调线程，再读取统计数据。
        let state_dropped = state_sub.dropped();
        let feedback_dropped = feedback_sub.dropped();
        state_sub.close();
        feedback_sub.close();
        let (state_count, latest_state) = {
            let info = state_info.lock().unwrap_or_else(|e| e.into_inner());
            (info.count, info.latest.clone())
        };
        let (feedback_count, latest_feedback) = {
            let info = feedback_info.lock().unwrap_or_else(|e| e.into_inner());
            (info.count, info.latest.clone())
        };
        print_summary(
            state_count,
            feedback_count,
            latest_state.as_ref(),
            latest_feedback.as_ref(),
        );
        // 若 dropped > 0，说明回调处理耗时偏长或队列偏小，请精简回调逻辑或增大 queue_size。
        println!("Queue stats: state_dropped={state_dropped} feedback_dropped={feedback_dropped}");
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
