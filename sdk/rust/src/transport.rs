//! Length-prefixed JSON control transport over TLS 1.3.
//!
//! A single I/O thread owns the TLS socket so reads and writes never race inside
//! rustls. Outbound frames are queued in a bounded outbox; inbound events fan out
//! into bounded per-subscription queues dispatched on dedicated worker threads so
//! slow user callbacks can never stall the I/O thread.

use std::collections::{HashMap, VecDeque};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU64, Ordering};
use std::sync::mpsc::{self, SyncSender};
use std::sync::{Arc, Condvar, Mutex, Weak};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use rustls::{ClientConnection, StreamOwned};

use crate::error::Error;
use crate::json::{self, Map, Number, Value};
use crate::tls::{self, TlsConfig, TlsStream};

/// 单帧最大长度上限（字节）。
pub const MAX_FRAME_BYTES: usize = 4 * 1024 * 1024;
/// 出站有界队列最大帧数上限。
pub const MAX_OUTBOX_FRAMES: usize = 4096;
/// 订阅建立前缓存的早到事件上限。
pub const EARLY_EVENT_LIMIT: usize = 64;
/// 协议主版本或契约哈希不匹配错误码。
pub const PROTOCOL_MISMATCH_CODE: i64 = 1005;

const IO_POLL_INTERVAL: Duration = Duration::from_millis(20);

/// 原始订阅回调函数签名：`(payload, event_frame)`。
pub type RawCallback = Box<dyn Fn(&Value, &Value) + Send + Sync + 'static>;

/// 网关返回的订阅元信息。
#[derive(Clone, Debug)]
pub struct SubscribeInfo {
    pub subscription_id: i64,
    pub key_expr: String,
    pub local_key_expr: String,
    pub topic: String,
}

fn encode_frame_value(frame: &Value) -> Result<Vec<u8>, Error> {
    let payload = json::to_string(frame)
        .map_err(|e| Error::Sdk(format!("cannot encode JSON frame: {e}")))?;
    let bytes = payload.into_bytes();
    if bytes.len() > MAX_FRAME_BYTES {
        return Err(Error::Sdk(format!(
            "frame payload of {} bytes exceeds {MAX_FRAME_BYTES}",
            bytes.len()
        )));
    }
    let mut out = Vec::with_capacity(4 + bytes.len());
    out.extend_from_slice(&(bytes.len() as u32).to_be_bytes());
    out.extend_from_slice(&bytes);
    Ok(out)
}

fn nack_error(frame: &Value, fallback: &str) -> Error {
    let status = frame.get("status").cloned().unwrap_or(Value::Null);
    let code = status.get("code").and_then(Value::as_i64).unwrap_or(-1);
    let name = status
        .get("name")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let message = status
        .get("message")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(fallback)
        .to_string();
    let expected_protocol_major = frame
        .get("expected_protocol_major")
        .and_then(Value::as_u64)
        .map(|v| v as u32);
    let expected_schema_hash = frame
        .get("expected_schema_hash")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    let frame_type = frame.get("type").and_then(Value::as_str);
    if frame_type == Some("hello_nack")
        && (code == PROTOCOL_MISMATCH_CODE || name == "RPC_ERR_PROTOCOL_MISMATCH")
    {
        Error::protocol_mismatch_parts(
            message,
            code,
            name,
            expected_protocol_major,
            expected_schema_hash,
        )
    } else {
        Error::handshake_parts(
            message,
            code,
            name,
            expected_protocol_major,
            expected_schema_hash,
        )
    }
}

fn read_exact_timeout(
    stream: &mut TlsStream,
    buf: &mut [u8],
    timeout: Duration,
) -> Result<(), Error> {
    stream
        .read_exact(buf)
        .map_err(|e| tls::map_stream_error(e, timeout, "gateway handshake"))
}

fn read_handshake_frame(stream: &mut TlsStream, timeout: Duration) -> Result<Value, Error> {
    let mut header = [0u8; 4];
    read_exact_timeout(stream, &mut header, timeout)?;
    let len = u32::from_be_bytes(header) as usize;
    if len == 0 || len > MAX_FRAME_BYTES {
        return Err(Error::handshake_parts(
            format!("gateway sent an invalid frame length {len}"),
            -1,
            "",
            None,
            "",
        ));
    }
    let mut payload = vec![0u8; len];
    read_exact_timeout(stream, &mut payload, timeout)?;
    let frame: Value = json::from_slice(&payload).map_err(|e| {
        Error::handshake_parts(
            format!("gateway handshake frame is not valid JSON: {e}"),
            -1,
            "",
            None,
            "",
        )
    })?;
    if !frame.is_object() {
        return Err(Error::handshake_parts(
            "gateway handshake frame must be a JSON object",
            -1,
            "",
            None,
            "",
        ));
    }
    Ok(frame)
}

fn perform_handshake(
    stream: &mut TlsStream,
    tls: &TlsConfig,
    mode: &str,
    timeout: Duration,
    protocol_major: Option<u32>,
    schema_hash: Option<String>,
) -> Result<Value, Error> {
    let expected_protocol = shidou_spec::PROTOCOL_MAJOR;
    let expected_schema = shidou_spec::SCHEMA_HASH.to_string();
    let hello_protocol = protocol_major.unwrap_or(expected_protocol);
    let hello_schema = schema_hash.unwrap_or_else(|| expected_schema.clone());
    let mut hello = Map::new();
    hello.insert("type".to_string(), Value::String("hello".to_string()));
    hello.insert(
        "protocol_major".to_string(),
        Value::from(hello_protocol as u64),
    );
    hello.insert(
        "schema_hash".to_string(),
        Value::String(hello_schema),
    );
    hello.insert("mode".to_string(), Value::String(mode.to_string()));
    let encoded = encode_frame_value(&Value::Object(hello))?;
    stream
        .write_all(&encoded)
        .and_then(|_| stream.flush())
        .map_err(|e| tls::map_stream_error(e, timeout, "send gateway handshake"))?;
    let _ = tls;
    let frame = read_handshake_frame(stream, timeout)?;
    match frame.get("type").and_then(Value::as_str) {
        Some("hello_ack") => {
            let ack_protocol = frame.get("protocol_major").and_then(Value::as_u64);
            let ack_schema = frame.get("schema_hash").and_then(Value::as_str);
            if ack_protocol != Some(expected_protocol as u64)
                || ack_schema != Some(expected_schema.as_str())
            {
                return Err(Error::protocol_mismatch_parts(
                    format!(
                        "gateway protocol identity does not match this SDK: protocol_major={:?} schema_hash={:?}, expected protocol_major={} schema_hash={}",
                        ack_protocol, ack_schema, expected_protocol, expected_schema
                    ),
                    PROTOCOL_MISMATCH_CODE,
                    "RPC_ERR_PROTOCOL_MISMATCH",
                    Some(expected_protocol),
                    expected_schema,
                ));
            }
            Ok(frame)
        }
        Some("hello_nack") => Err(nack_error(&frame, "handshake rejected")),
        Some("error") => Err(nack_error(&frame, "gateway rejected the handshake")),
        other => Err(Error::handshake_parts(
            format!("unexpected handshake frame type {other:?}"),
            -1,
            "",
            None,
            "",
        )),
    }
}

/// Opens a connection, performs the version/schema handshake and starts the I/O thread.
pub fn open_connection(
    host: &str,
    port: u16,
    tls_config: &TlsConfig,
    mode: &str,
    timeout_s: f64,
    protocol_major: Option<u32>,
    schema_hash: Option<String>,
) -> Result<(Arc<FrameConnection>, Value), Error> {
    let timeout = Duration::from_secs_f64(timeout_s.max(0.001));
    let mut stream = tls::connect_stream(host, port, timeout, tls_config)?;
    let hello_ack = perform_handshake(
        &mut stream,
        tls_config,
        mode,
        timeout,
        protocol_major,
        schema_hash,
    )?;
    tls_config.verify_handshake_identity(&stream.conn, &hello_ack)?;
    let _ = stream
        .sock
        .set_read_timeout(Some(IO_POLL_INTERVAL));
    let _ = stream
        .sock
        .set_write_timeout(Some(Duration::from_secs(5)));
    let shared = Arc::new(Shared::new());
    let io_shared = Arc::clone(&shared);
    let handle = thread::Builder::new()
        .name("shidou-sdk-io".to_string())
        .spawn(move || io_loop(stream, io_shared))
        .map_err(|e| Error::ConnectionClosed(format!("spawn I/O thread: {e}")))?;
    let connection = Arc::new(FrameConnection {
        shared,
        hello_ack: hello_ack.clone(),
        join: Mutex::new(Some(handle)),
    });
    Ok((connection, hello_ack))
}

struct SubsState {
    channels: HashMap<i64, Arc<Channel>>,
    early: HashMap<i64, VecDeque<Value>>,
}

struct Channel {
    info: SubscribeInfo,
    listeners: Mutex<Vec<Arc<SubscriptionInner>>>,
}

impl Channel {
    fn push(&self, frame: &Value) {
        let listeners: Vec<Arc<SubscriptionInner>> =
            self.listeners.lock().unwrap_or_else(|e| e.into_inner()).clone();
        for listener in listeners {
            listener.push(frame);
        }
    }
}

struct Shared {
    outbox: Mutex<VecDeque<Vec<u8>>>,
    closing: AtomicBool,
    closed: AtomicBool,
    last_error: Mutex<Option<String>>,
    pending: Mutex<HashMap<i64, SyncSender<Value>>>,
    next_id: AtomicI64,
    subs: Mutex<SubsState>,
}

impl Shared {
    fn new() -> Self {
        Self {
            outbox: Mutex::new(VecDeque::new()),
            closing: AtomicBool::new(false),
            closed: AtomicBool::new(false),
            last_error: Mutex::new(None),
            pending: Mutex::new(HashMap::new()),
            next_id: AtomicI64::new(1),
            subs: Mutex::new(SubsState {
                channels: HashMap::new(),
                early: HashMap::new(),
            }),
        }
    }

    fn closed(&self) -> bool {
        self.closed.load(Ordering::SeqCst)
    }

    fn set_error(&self, message: impl Into<String>) {
        let mut guard = self.last_error.lock().unwrap_or_else(|e| e.into_inner());
        if guard.is_none() {
            *guard = Some(message.into());
        }
    }

    fn shutdown(&self) {
        if self.closed.swap(true, Ordering::SeqCst) {
            return;
        }
        let channels: Vec<Arc<Channel>> = {
            let mut subs = self.subs.lock().unwrap_or_else(|e| e.into_inner());
            subs.early.clear();
            subs.channels.drain().map(|(_, channel)| channel).collect()
        };
        for channel in channels {
            let listeners: Vec<Arc<SubscriptionInner>> = channel
                .listeners
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .drain(..)
                .collect();
            for listener in listeners {
                listener.stop_inner(false);
            }
        }
        let pending = {
            let mut guard = self.pending.lock().unwrap_or_else(|e| e.into_inner());
            std::mem::take(&mut *guard)
        };
        drop(pending);
    }
}

fn parse_frames(buffer: &mut Vec<u8>, shared: &Arc<Shared>) -> Result<(), String> {
    let mut offset = 0usize;
    while buffer.len() >= offset + 4 {
        let len = u32::from_be_bytes([
            buffer[offset],
            buffer[offset + 1],
            buffer[offset + 2],
            buffer[offset + 3],
        ]) as usize;
        if len == 0 || len > MAX_FRAME_BYTES {
            return Err(format!("gateway sent an invalid frame length {len}"));
        }
        let total = 4 + len;
        if buffer.len() < offset + total {
            break;
        }
        let payload = &buffer[offset + 4..offset + total];
        let frame: Value = json::from_slice(payload)
            .map_err(|e| format!("gateway sent invalid JSON: {e}"))?;
        if !frame.is_object() {
            return Err("gateway frame must be a JSON object".to_string());
        }
        route_frame(&frame, shared);
        offset += total;
    }
    if offset > 0 {
        buffer.drain(..offset);
    }
    Ok(())
}

fn route_frame(frame: &Value, shared: &Arc<Shared>) {
    if frame.get("type").and_then(Value::as_str) == Some("event") {
        let Some(sub_id) = frame.get("subscription").and_then(Value::as_i64) else {
            return;
        };
        let channel = {
            let mut subs = shared.subs.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(channel) = subs.channels.get(&sub_id) {
                Some(Arc::clone(channel))
            } else {
                let early = subs.early.entry(sub_id).or_default();
                while early.len() >= EARLY_EVENT_LIMIT {
                    early.pop_front();
                }
                early.push_back(frame.clone());
                None
            }
        };
        if let Some(channel) = channel {
            channel.push(frame);
        }
        return;
    }
    if let Some(id) = frame.get("id").and_then(Value::as_i64) {
        let sender = {
            let mut pending = shared.pending.lock().unwrap_or_else(|e| e.into_inner());
            pending.remove(&id)
        };
        if let Some(sender) = sender {
            let _ = sender.send(frame.clone());
        }
    }
}

fn io_loop(mut stream: TlsStream, shared: Arc<Shared>) {
    let mut recv_buf: Vec<u8> = Vec::new();
    let mut read_buf = vec![0u8; 65536];
    loop {
        let closing = shared.closing.load(Ordering::SeqCst);
        {
            let outbox = shared.outbox.lock().unwrap_or_else(|e| e.into_inner());
            if closing && outbox.is_empty() {
                break;
            }
        }
        let frames: Vec<Vec<u8>> = {
            let mut outbox = shared.outbox.lock().unwrap_or_else(|e| e.into_inner());
            outbox.drain(..).collect()
        };
        let mut write_failed = false;
        for frame in frames {
            if let Err(err) = stream.write_all(&frame).and_then(|_| stream.flush()) {
                shared.set_error(format!("gateway write failed: {err}"));
                write_failed = true;
                break;
            }
        }
        if write_failed {
            break;
        }
        match stream.read(&mut read_buf) {
            Ok(0) => {
                shared.set_error("gateway closed the connection");
                break;
            }
            Ok(n) => {
                recv_buf.extend_from_slice(&read_buf[..n]);
                if let Err(message) = parse_frames(&mut recv_buf, &shared) {
                    shared.set_error(message);
                    break;
                }
            }
            Err(err) => {
                let kind = err.kind();
                if kind == std::io::ErrorKind::WouldBlock || kind == std::io::ErrorKind::TimedOut
                {
                    continue;
                }
                if kind == std::io::ErrorKind::Interrupted {
                    continue;
                }
                shared.set_error(format!("gateway read failed: {err}"));
                break;
            }
        }
    }
    shared.shutdown();
}

/// One framed TLS connection to `shidou_gateway`, safe to share across threads.
pub struct FrameConnection {
    shared: Arc<Shared>,
    hello_ack: Value,
    join: Mutex<Option<JoinHandle<()>>>,
}

impl FrameConnection {
    /// 返回底层 TLS 连接是否已关闭。
    pub fn closed(&self) -> bool {
        self.shared.closed()
    }

    /// 返回导致连接关闭的首条错误信息（若有）。
    pub fn last_error(&self) -> Option<String> {
        self.shared
            .last_error
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// 返回网关握手响应 `hello_ack` 原始 JSON。
    pub fn hello_ack(&self) -> &Value {
        &self.hello_ack
    }

    fn send_bytes(&self, bytes: Vec<u8>) -> Result<(), Error> {
        let mut outbox = self.shared.outbox.lock().unwrap_or_else(|e| e.into_inner());
        if self.shared.closed() || self.shared.closing.load(Ordering::SeqCst) {
            return Err(Error::ConnectionClosed(
                "gateway connection is closed".to_string(),
            ));
        }
        if outbox.len() >= MAX_OUTBOX_FRAMES {
            return Err(Error::Sdk(
                "outbound frame queue is full; gateway is not draining".to_string(),
            ));
        }
        outbox.push_back(bytes);
        Ok(())
    }

    fn send_frame(&self, frame: &Value) -> Result<(), Error> {
        let bytes = encode_frame_value(frame)?;
        self.send_bytes(bytes)
    }

    /// Sends a request frame (assigning its `id`) and waits for the reply frame.
    pub fn request(&self, frame: Value, timeout_s: f64) -> Result<Value, Error> {
        let id = self.shared.next_id.fetch_add(1, Ordering::SeqCst);
        let mut outgoing = match frame {
            Value::Object(map) => map,
            _ => return Err(Error::Sdk("frame must be a JSON object".to_string())),
        };
        outgoing.insert("id".to_string(), Value::from(id));
        let (tx, rx) = mpsc::sync_channel::<Value>(1);
        {
            let mut pending = self.shared.pending.lock().unwrap_or_else(|e| e.into_inner());
            if self.shared.closed() {
                return Err(Error::ConnectionClosed(
                    "gateway connection is closed".to_string(),
                ));
            }
            pending.insert(id, tx);
        }
        if let Err(err) = self.send_frame(&Value::Object(outgoing)) {
            let mut pending = self.shared.pending.lock().unwrap_or_else(|e| e.into_inner());
            pending.remove(&id);
            return Err(err);
        }
        let timeout = Duration::from_secs_f64(timeout_s.max(0.001));
        match rx.recv_timeout(timeout) {
            Ok(frame) => Ok(frame),
            Err(mpsc::RecvTimeoutError::Timeout) => {
                let mut pending = self.shared.pending.lock().unwrap_or_else(|e| e.into_inner());
                pending.remove(&id);
                Err(Error::Timeout(format!(
                    "gateway request timed out after {timeout_s}s"
                )))
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => Err(Error::ConnectionClosed(
                "gateway connection closed before a reply arrived".to_string(),
            )),
        }
    }

    /// 以 `no_ack: true` 非阻塞发送 `publish` 帧，不等待网关回执。
    pub fn publish_frame_nowait(
        &self,
        key_expr: &str,
        payload: Value,
        lease: Option<&Value>,
    ) -> Result<(), Error> {
        let id = self.shared.next_id.fetch_add(1, Ordering::SeqCst);
        let mut frame = Map::new();
        frame.insert("type".to_string(), Value::String("publish".to_string()));
        frame.insert("id".to_string(), Value::from(id));
        frame.insert("key_expr".to_string(), Value::String(key_expr.to_string()));
        frame.insert("no_ack".to_string(), Value::Bool(true));
        frame.insert(
            "payload".to_string(),
            if payload.is_object() {
                payload
            } else {
                Value::Object(Map::new())
            },
        );
        if let Some(token) = lease {
            frame.insert("lease".to_string(), token.clone());
        }
        self.send_frame(&Value::Object(frame))
    }

    /// 发送心跳探测帧并等待响应。
    pub fn ping(&self, timeout_s: f64) -> Result<Value, Error> {
        let mut frame = Map::new();
        frame.insert("type".to_string(), Value::String("ping".to_string()));
        self.request(Value::Object(frame), timeout_s)
    }

    /// Subscribes to a key expression and returns a bounded event handle.
    pub fn subscribe(
        self: &Arc<Self>,
        key_expr: &str,
        callback: Option<RawCallback>,
        queue_size: usize,
    ) -> Result<Subscription, Error> {
        if queue_size < 1 {
            return Err(Error::Sdk("queue_size must be >= 1".to_string()));
        }
        let mut frame = Map::new();
        frame.insert("type".to_string(), Value::String("subscribe".to_string()));
        frame.insert(
            "key_expr".to_string(),
            Value::String(key_expr.to_string()),
        );
        let result = self.request(Value::Object(frame), 5.0)?;
        let result_type = result.get("type").and_then(Value::as_str);
        if result_type == Some("error") {
            let status = result.get("status").cloned().unwrap_or(Value::Null);
            let payload = result.get("payload").cloned().unwrap_or(Value::Null);
            return Err(Error::status_from(
                &status,
                &payload,
                &format!("subscribe {key_expr}"),
            ));
        }
        if result_type != Some("subscribe_result") {
            return Err(Error::Sdk(format!(
                "unexpected subscribe reply type {result_type:?}"
            )));
        }
        let status = result.get("status").cloned().unwrap_or(Value::Null);
        if status.get("code").and_then(Value::as_i64).unwrap_or(-1) != 0 {
            let payload = result.get("payload").cloned().unwrap_or(Value::Null);
            return Err(Error::status_from(
                &status,
                &payload,
                &format!("subscribe {key_expr}"),
            ));
        }
        let sub_id = result
            .get("subscription")
            .and_then(Value::as_i64)
            .ok_or_else(|| {
                Error::Sdk("gateway subscribe_result is missing a numeric subscription id".into())
            })?;
        let key = result
            .get("key_expr")
            .and_then(Value::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or(key_expr)
            .to_string();
        let local_key = result
            .get("local_key_expr")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let topic = result
            .get("topic")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();

        let mut subs = self.shared.subs.lock().unwrap_or_else(|e| e.into_inner());
        let channel = subs
            .channels
            .entry(sub_id)
            .or_insert_with(|| {
                Arc::new(Channel {
                    info: SubscribeInfo {
                        subscription_id: sub_id,
                        key_expr: key,
                        local_key_expr: local_key,
                        topic,
                    },
                    listeners: Mutex::new(Vec::new()),
                })
            })
            .clone();
        let info = channel.info.clone();
        let inner = SubscriptionInner::new(Arc::downgrade(self), &info, queue_size, callback);
        channel
            .listeners
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(Arc::clone(&inner));
        if let Some(early) = subs.early.remove(&sub_id) {
            for event in early {
                inner.push(&event);
            }
        }
        drop(subs);
        let weak = Arc::downgrade(&inner);
        let _ = weak;
        Ok(Subscription { inner })
    }

    fn unsubscribe_listener(&self, inner: &Arc<SubscriptionInner>) {
        let mut send_unsubscribe = false;
        {
            let mut subs = self.shared.subs.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(channel) = subs.channels.get(&inner.id) {
                let mut listeners = channel.listeners.lock().unwrap_or_else(|e| e.into_inner());
                listeners.retain(|listener| !Arc::ptr_eq(listener, inner));
                if listeners.is_empty() {
                    drop(listeners);
                    subs.channels.remove(&inner.id);
                    send_unsubscribe = true;
                }
            }
        }
        inner.stop_inner(true);
        if send_unsubscribe && !self.closed() {
            let mut frame = Map::new();
            frame.insert("type".to_string(), Value::String("unsubscribe".to_string()));
            frame.insert("subscription".to_string(), Value::from(inner.id));
            let _ = self.request(Value::Object(frame), 2.0);
        }
    }

    /// 有序发送 `bye` 并关闭连接与后台 I/O 线程（可重复调用）。
    pub fn close(&self, _timeout_s: f64) {
        if self.shared.closed() {
            return;
        }
        {
            let mut outbox = self.shared.outbox.lock().unwrap_or_else(|e| e.into_inner());
            if !self.shared.closing.swap(true, Ordering::SeqCst) && outbox.len() < MAX_OUTBOX_FRAMES {
                let mut bye = Map::new();
                bye.insert("type".to_string(), Value::String("bye".to_string()));
                bye.insert("id".to_string(), Value::from(0u64));
                if let Ok(bytes) = encode_frame_value(&Value::Object(bye)) {
                    outbox.push_back(bytes);
                }
            }
        }
        let handle = {
            let mut guard = self.join.lock().unwrap_or_else(|e| e.into_inner());
            guard.take()
        };
        if let Some(handle) = handle {
            if handle.thread().id() != thread::current().id() {
                let _ = handle.join();
            }
        }
        self.shared.shutdown();
    }
}

impl Drop for FrameConnection {
    fn drop(&mut self) {
        self.close(1.5);
    }
}

/// A bounded event subscription. Callbacks run on a dedicated dispatcher thread.
pub struct Subscription {
    pub(crate) inner: Arc<SubscriptionInner>,
}

impl Subscription {
    /// 返回网关分配的订阅 ID。
    pub fn id(&self) -> i64 {
        self.inner.id
    }

    /// 返回订阅的主题键表达式。
    pub fn key_expr(&self) -> &str {
        &self.inner.key_expr
    }

    /// 返回本地映射后的主题键表达式。
    pub fn local_key_expr(&self) -> &str {
        &self.inner.local_key_expr
    }

    /// 返回网关返回的规范化主题名。
    pub fn topic(&self) -> &str {
        &self.inner.topic
    }

    /// 返回订阅是否已关闭。
    pub fn is_closed(&self) -> bool {
        self.inner.stopped.load(Ordering::SeqCst)
    }

    /// 返回当前队列中待消费的事件数。
    pub fn queue_depth(&self) -> usize {
        self.inner
            .queue
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .len()
    }

    /// 返回因队列满而丢弃的旧事件总数。
    pub fn dropped(&self) -> u64 {
        self.inner.dropped.load(Ordering::SeqCst)
    }

    /// 返回累计接收到的事件总数。
    pub fn received(&self) -> u64 {
        self.inner.received.load(Ordering::SeqCst)
    }

    /// 返回运行期间观测到的队列最大深度。
    pub fn max_queue_depth(&self) -> u64 {
        self.inner.max_queue_depth.load(Ordering::SeqCst)
    }

    /// 返回回调执行过程中捕获到的异常次数。
    pub fn callback_errors(&self) -> u64 {
        self.inner.callback_errors.load(Ordering::SeqCst)
    }

    /// 返回最近一次回调异常描述（若有）。
    pub fn last_callback_error(&self) -> Option<String> {
        self.inner
            .last_callback_error
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    /// 轮询拉取下一条原始事件帧（队列为空时最多等待 `timeout`）。
    pub fn next_event(&self, timeout: Option<Duration>) -> Option<Value> {
        self.inner.next_event(timeout)
    }

    /// 一次性取出队列中全部待消费原始事件帧。
    pub fn drain(&self) -> Vec<Value> {
        self.inner.drain()
    }

    /// 取消订阅并停止后台分发线程（析构时也会自动调用）。
    pub fn close(&self) {
        if let Some(connection) = self.inner.connection.upgrade() {
            connection.unsubscribe_listener(&self.inner);
        } else {
            self.inner.stop_inner(true);
        }
    }
}

impl Drop for Subscription {
    fn drop(&mut self) {
        self.close();
    }
}

/// 强类型轮询订阅句柄：在底层 [`Subscription`] 之上自动将原始事件帧映射为目标类型 `T`。
pub struct TypedSubscription<T> {
    sub: Subscription,
    mapper: Arc<dyn Fn(&Value, &Value) -> T + Send + Sync + 'static>,
}

impl<T> TypedSubscription<T> {
    /// 使用底层 [`Subscription`] 与映射闭包构造强类型订阅句柄。
    pub fn new<F>(sub: Subscription, mapper: F) -> Self
    where
        F: Fn(&Value, &Value) -> T + Send + Sync + 'static,
    {
        Self {
            sub,
            mapper: Arc::new(mapper),
        }
    }

    /// 轮询等待下一条映射后的强类型消息（超时或队列关闭时返回 `Ok(None)`）。
    pub fn next_message(&self, timeout: Duration) -> Result<Option<T>, Error> {
        match self.sub.next_event(Some(timeout)) {
            Some(frame) => {
                let empty = Value::Object(Map::new());
                let payload = frame.get("payload").unwrap_or(&empty);
                Ok(Some((self.mapper)(payload, &frame)))
            }
            None => Ok(None),
        }
    }

    /// 一次性取出队列中全部待消费消息并映射为 `Vec<T>`。
    pub fn drain_messages(&self) -> Vec<T> {
        let empty = Value::Object(Map::new());
        self.sub
            .drain()
            .into_iter()
            .map(|frame| {
                let payload = frame.get("payload").unwrap_or(&empty);
                (self.mapper)(payload, &frame)
            })
            .collect()
    }

    /// 返回累计接收到的事件总数。
    pub fn received(&self) -> u64 {
        self.sub.received()
    }

    /// 返回因队列满而丢弃的旧事件总数。
    pub fn dropped(&self) -> u64 {
        self.sub.dropped()
    }

    /// 返回当前队列深度。
    pub fn queue_depth(&self) -> usize {
        self.sub.queue_depth()
    }

    /// 返回订阅是否已关闭。
    pub fn is_closed(&self) -> bool {
        self.sub.is_closed()
    }

    /// 关闭底层订阅并停止接收新事件。
    pub fn close(&self) {
        self.sub.close();
    }
}

pub(crate) struct SubscriptionInner {
    connection: Weak<FrameConnection>,
    id: i64,
    key_expr: String,
    local_key_expr: String,
    topic: String,
    maxlen: usize,
    queue: Mutex<VecDeque<Value>>,
    cond: Condvar,
    stopped: AtomicBool,
    callback: Option<RawCallback>,
    dropped: AtomicU64,
    received: AtomicU64,
    max_queue_depth: AtomicU64,
    callback_errors: AtomicU64,
    last_callback_error: Mutex<Option<String>>,
    dispatcher: Mutex<Option<JoinHandle<()>>>,
}

impl SubscriptionInner {
    fn new(
        connection: Weak<FrameConnection>,
        info: &SubscribeInfo,
        queue_size: usize,
        callback: Option<RawCallback>,
    ) -> Arc<Self> {
        let inner = Arc::new(Self {
            connection,
            id: info.subscription_id,
            key_expr: info.key_expr.clone(),
            local_key_expr: info.local_key_expr.clone(),
            topic: info.topic.clone(),
            maxlen: queue_size,
            queue: Mutex::new(VecDeque::new()),
            cond: Condvar::new(),
            stopped: AtomicBool::new(false),
            callback,
            dropped: AtomicU64::new(0),
            received: AtomicU64::new(0),
            max_queue_depth: AtomicU64::new(0),
            callback_errors: AtomicU64::new(0),
            last_callback_error: Mutex::new(None),
            dispatcher: Mutex::new(None),
        });
        if inner.callback.is_some() {
            inner.start_dispatcher();
        }
        inner
    }

    fn start_dispatcher(self: &Arc<Self>) {
        let weak = Arc::downgrade(self);
        let name = format!("shidou-sdk-sub-{}", self.id);
        let handle = thread::Builder::new().name(name).spawn(move || loop {
            let Some(inner) = weak.upgrade() else {
                return;
            };
            let frame = {
                let mut queue = inner.queue.lock().unwrap_or_else(|e| e.into_inner());
                while queue.is_empty() && !inner.stopped.load(Ordering::SeqCst) {
                    let (guard, _) = inner
                        .cond
                        .wait_timeout(queue, Duration::from_millis(100))
                        .unwrap_or_else(|e| e.into_inner());
                    queue = guard;
                }
                if inner.stopped.load(Ordering::SeqCst) {
                    return;
                }
                queue.pop_front()
            };
            if let Some(frame) = frame {
                inner.deliver(&frame);
            }
        });
        if let Ok(handle) = handle {
            let mut dispatcher = self.dispatcher.lock().unwrap_or_else(|e| e.into_inner());
            *dispatcher = Some(handle);
        }
    }

    fn deliver(&self, frame: &Value) {
        let Some(callback) = &self.callback else {
            return;
        };
        let payload = frame
            .get("payload")
            .cloned()
            .unwrap_or_else(|| Value::Object(Map::new()));
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            callback(&payload, frame);
        }));
        if let Err(payload) = result {
            self.callback_errors.fetch_add(1, Ordering::SeqCst);
            let message = if let Some(text) = payload.downcast_ref::<&str>() {
                (*text).to_string()
            } else if let Some(text) = payload.downcast_ref::<String>() {
                text.clone()
            } else {
                "subscription callback panicked".to_string()
            };
            let mut guard = self
                .last_callback_error
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            *guard = Some(message);
        }
    }

    fn push(&self, frame: &Value) {
        let mut queue = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        if self.stopped.load(Ordering::SeqCst) {
            return;
        }
        if queue.len() >= self.maxlen {
            queue.pop_front();
            self.dropped.fetch_add(1, Ordering::SeqCst);
        }
        queue.push_back(frame.clone());
        let depth = queue.len() as u64;
        self.max_queue_depth.fetch_max(depth, Ordering::SeqCst);
        self.received.fetch_add(1, Ordering::SeqCst);
        drop(queue);
        self.cond.notify_one();
    }

    fn next_event(&self, timeout: Option<Duration>) -> Option<Value> {
        let mut queue = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        if queue.is_empty() && !self.stopped.load(Ordering::SeqCst) {
            match timeout {
                Some(duration) => {
                    let (guard, _) = self
                        .cond
                        .wait_timeout(queue, duration)
                        .unwrap_or_else(|e| e.into_inner());
                    queue = guard;
                }
                None => {
                    queue = self.cond.wait(queue).unwrap_or_else(|e| e.into_inner());
                }
            }
        }
        queue.pop_front()
    }

    fn drain(&self) -> Vec<Value> {
        let mut queue = self.queue.lock().unwrap_or_else(|e| e.into_inner());
        queue.drain(..).collect()
    }

    fn stop_inner(&self, join: bool) {
        self.stopped.store(true, Ordering::SeqCst);
        self.cond.notify_all();
        let handle = {
            let mut dispatcher = self.dispatcher.lock().unwrap_or_else(|e| e.into_inner());
            dispatcher.take()
        };
        if join {
            if let Some(handle) = handle {
                if handle.thread().id() != thread::current().id() {
                    let _ = handle.join();
                }
            }
        }
    }
}

impl Drop for SubscriptionInner {
    fn drop(&mut self) {
        self.stop_inner(false);
    }
}

/// Creates an object `Value` from key/value pairs.
pub fn object(pairs: Vec<(&str, Value)>) -> Value {
    let mut map = Map::new();
    for (key, value) in pairs {
        map.insert(key.to_string(), value);
    }
    Value::Object(map)
}

/// Converts a float to a JSON number value.
pub fn number_f64(value: f64) -> Value {
    if value.is_finite() {
        Value::Number(Number::Float(value))
    } else {
        Value::Number(Number::Float(0.0))
    }
}

/// Converts an unsigned integer to a JSON number value.
pub fn number_u64(value: u64) -> Value {
    Value::Number(Number::PosInt(value))
}

/// Legacy alias used by internal helpers.
#[allow(dead_code)]
pub(crate) type TlsOwnedStream = StreamOwned<ClientConnection, TcpStream>;
