"""Length-prefixed JSON control transport over TLS 1.3.

A single I/O thread owns the TLS socket so reads and writes never race inside OpenSSL.
Outbound frames are queued on a bounded outbox and woken through a socketpair; inbound
events are fanned out into bounded per-subscription queues dispatched on worker threads so
slow user callbacks can never block the I/O thread.
"""

from __future__ import annotations

import collections
import json
import select
import socket
import ssl
import struct
import threading
from typing import Any, Callable

from . import _spec, errors as _errors
from .tls import TlsConfig, open_pinned_socket, verify_handshake_identity

MAX_FRAME_BYTES = 4 * 1024 * 1024
MAX_OUTBOX_FRAMES = 4096
EARLY_EVENT_LIMIT = 64
PROTOCOL_MISMATCH_CODE = 1005


def encode_frame_object(obj: dict[str, Any]) -> bytes:
    try:
        payload = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    except (TypeError, ValueError) as exc:
        raise _errors.SdkError(f"cannot encode JSON frame: {exc}") from exc
    if len(payload) > MAX_FRAME_BYTES:
        raise _errors.SdkError(f"frame payload of {len(payload)} bytes exceeds {MAX_FRAME_BYTES}")
    return struct.pack(">I", len(payload)) + payload


def _recv_exact_blocking(conn: socket.socket, count: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < count:
        piece = conn.recv(count - len(chunks))
        if not piece:
            raise _errors.ConnectionClosedError("gateway closed the connection during the handshake")
        chunks.extend(piece)
    return bytes(chunks)


def read_blocking_frame(conn: socket.socket) -> dict[str, Any]:
    header = _recv_exact_blocking(conn, 4)
    length = struct.unpack(">I", header)[0]
    if length == 0 or length > MAX_FRAME_BYTES:
        raise _errors.HandshakeError(f"gateway sent an invalid frame length {length}")
    payload = _recv_exact_blocking(conn, length)
    try:
        frame = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise _errors.HandshakeError(f"gateway handshake frame is not valid JSON: {exc}") from exc
    if not isinstance(frame, dict):
        raise _errors.HandshakeError("gateway handshake frame must be a JSON object")
    return frame


def _nack_error(frame: dict[str, Any], *, status_fallback: str = "handshake rejected") -> _errors.HandshakeError:
    status = frame.get("status")
    status = status if isinstance(status, dict) else {}
    try:
        code = int(status.get("code", -1))
    except (TypeError, ValueError):
        code = -1
    name = str(status.get("name", "") or "")
    message = str(status.get("message", "") or status_fallback)
    expected_proto = frame.get("expected_protocol_major")
    try:
        expected_proto = int(expected_proto) if expected_proto is not None else None
    except (TypeError, ValueError):
        expected_proto = None
    expected_schema = str(frame.get("expected_schema_hash", "") or "")
    kwargs = {
        "code": code,
        "name": name,
        "expected_protocol_major": expected_proto,
        "expected_schema_hash": expected_schema,
    }
    if frame.get("type") == "hello_nack" and (
        code == PROTOCOL_MISMATCH_CODE or name == "RPC_ERR_PROTOCOL_MISMATCH"
    ):
        return _errors.ProtocolMismatchError(message, **kwargs)
    return _errors.HandshakeError(message, **kwargs)


def perform_handshake(
    conn: socket.socket,
    *,
    mode: str,
    protocol_major: int,
    schema_hash: str,
    timeout_s: float,
    expected_protocol_major: int = _spec.PROTOCOL_MAJOR,
    expected_schema_hash: str = _spec.SCHEMA_HASH,
) -> dict[str, Any]:
    hello = {
        "type": "hello",
        "protocol_major": int(protocol_major),
        "schema_hash": str(schema_hash),
        "mode": mode,
    }
    conn.settimeout(timeout_s)
    try:
        conn.sendall(encode_frame_object(hello))
        frame = read_blocking_frame(conn)
    except socket.timeout as exc:
        raise _errors.TimeoutError(f"timed out waiting for gateway handshake reply ({timeout_s}s)") from exc
    except _errors.SdkError:
        raise
    except OSError as exc:
        raise _errors.ConnectionClosedError(f"handshake transport failed: {exc}") from exc

    frame_type = frame.get("type")
    if frame_type == "hello_nack":
        raise _nack_error(frame)
    if frame_type != "hello_ack":
        if frame_type == "error":
            raise _nack_error(frame, status_fallback="gateway rejected the handshake")
        raise _errors.HandshakeError(f"unexpected handshake frame type {frame_type!r}")
    ack_protocol = frame.get("protocol_major")
    ack_schema = frame.get("schema_hash")
    if ack_protocol != expected_protocol_major or ack_schema != expected_schema_hash:
        raise _errors.ProtocolMismatchError(
            "gateway protocol identity does not match this SDK: "
            f"protocol_major={ack_protocol!r} schema_hash={ack_schema!r}, expected "
            f"protocol_major={expected_protocol_major} schema_hash={expected_schema_hash}",
            code=PROTOCOL_MISMATCH_CODE,
            name="RPC_ERR_PROTOCOL_MISMATCH",
            expected_protocol_major=expected_protocol_major,
            expected_schema_hash=expected_schema_hash,
        )
    return frame


def open_connection(
    host: str,
    port: int,
    tls: TlsConfig,
    *,
    mode: str,
    timeout_s: float,
    protocol_major: int | None = None,
    schema_hash: str | None = None,
) -> tuple["FrameConnection", dict[str, Any]]:
    sock = open_pinned_socket(host, port, tls, timeout_s)
    try:
        hello_ack = perform_handshake(
            sock,
            mode=mode,
            protocol_major=_spec.PROTOCOL_MAJOR if protocol_major is None else protocol_major,
            schema_hash=_spec.SCHEMA_HASH if schema_hash is None else schema_hash,
            timeout_s=timeout_s,
        )
        verify_handshake_identity(sock, hello_ack)
    except BaseException:
        try:
            sock.close()
        except OSError:
            pass
        raise
    connection = FrameConnection(sock, hello_ack)
    return connection, hello_ack


class _Pending:
    __slots__ = ("event", "frame")

    def __init__(self) -> None:
        self.event = threading.Event()
        self.frame: dict[str, Any] | None = None


class Subscription:
    """A bounded event subscription. Callbacks run on a dedicated dispatcher thread."""

    def __init__(
        self,
        connection: "FrameConnection",
        sub_id: int,
        *,
        key_expr: str,
        local_key_expr: str,
        topic: str,
        queue_size: int,
        callback: Callable[[Any], None] | None = None,
        mapper: Callable[[Any, dict[str, Any]], Any] | None = None,
    ) -> None:
        if queue_size < 1:
            raise ValueError("queue_size must be >= 1")
        self._connection = connection
        self.id = int(sub_id)
        self.key_expr = key_expr
        self.local_key_expr = local_key_expr
        self.topic = topic
        self._maxlen = int(queue_size)
        self._queue: collections.deque[dict[str, Any]] = collections.deque()
        self._cond = threading.Condition()
        self._callback = callback
        self._mapper = mapper
        self._stopped = False
        self._thread: threading.Thread | None = None
        self.dropped = 0
        self.received = 0
        self.max_queue_depth = 0
        self.callback_errors = 0
        self.last_callback_error: BaseException | None = None
        if callback is not None:
            self._start_dispatcher()

    def _start_dispatcher(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._dispatch_loop,
            name=f"shidou-sdk-sub-{self.id}",
            daemon=True,
        )
        self._thread.start()

    def set_callback(
        self,
        callback: Callable[[Any], None] | None,
        mapper: Callable[[Any, dict[str, Any]], Any] | None = None,
    ) -> None:
        """设置或替换异步回调函数及可选映射函数（设置后自动启动分发线程）。"""
        with self._cond:
            self._callback = callback
            if mapper is not None or callback is None:
                self._mapper = mapper
        if callback is not None:
            self._start_dispatcher()

    @property
    def is_closed(self) -> bool:
        """返回订阅是否已关闭。"""
        return self._stopped

    @property
    def queue_depth(self) -> int:
        """返回当前队列中待消费的消息数量。"""
        with self._cond:
            return len(self._queue)

    def _push(self, frame: dict[str, Any]) -> None:
        with self._cond:
            if self._stopped:
                return
            if len(self._queue) >= self._maxlen:
                self._queue.popleft()
                self.dropped += 1
            self._queue.append(frame)
            if len(self._queue) > self.max_queue_depth:
                self.max_queue_depth = len(self._queue)
            self.received += 1
            self._cond.notify()

    def _deliver(self, frame: dict[str, Any]) -> None:
        payload = frame.get("payload")
        if payload is None:
            payload = {}
        mapper = self._mapper
        value = mapper(payload, frame) if mapper is not None else payload
        callback = self._callback
        if callback is not None:
            callback(value)

    def _dispatch_loop(self) -> None:
        while True:
            with self._cond:
                while not self._queue and not self._stopped:
                    self._cond.wait(0.1)
                if self._stopped:
                    return
                frame = self._queue.popleft()
            try:
                self._deliver(frame)
            except BaseException as exc:  # user callback failures stay isolated
                self.callback_errors += 1
                self.last_callback_error = exc

    def next_event(
        self,
        timeout: float | None = None,
        *,
        timeout_s: float | None = None,
    ) -> dict[str, Any] | None:
        """轮询拉取下一条原始事件帧（兼容 ``timeout`` 与 ``timeout_s`` 参数；超时返回 ``None``）。"""
        if timeout is not None and timeout_s is not None:
            raise TypeError("pass either timeout or timeout_s, not both")
        wait_s = timeout if timeout is not None else timeout_s
        with self._cond:
            if not self._queue and not self._stopped:
                self._cond.wait(wait_s)
            if self._queue:
                return self._queue.popleft()
        return None

    def next_message(
        self,
        timeout: float | None = None,
        *,
        timeout_s: float | None = None,
    ) -> Any:
        """轮询拉取并映射下一条消息对象（请勿与回调模式混用；兼容 ``timeout`` / ``timeout_s``）。"""
        frame = self.next_event(timeout, timeout_s=timeout_s)
        if frame is None:
            return None
        payload = frame.get("payload")
        if payload is None:
            payload = {}
        mapper = self._mapper
        if mapper is not None:
            return mapper(payload, frame)
        return payload

    def drain(self) -> list[dict[str, Any]]:
        """一次性取出并清空队列中全部待消费原始事件帧。"""
        with self._cond:
            items = list(self._queue)
            self._queue.clear()
        return items

    def _stop(self) -> None:
        with self._cond:
            self._stopped = True
            self._cond.notify_all()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def close(self) -> None:
        """取消订阅并停止后台回调分发线程（上下文管理器退出时会自动调用）。"""
        self._connection.unsubscribe_listener(self)

    def __enter__(self) -> "Subscription":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


class _Channel:
    """One gateway subscription id, fanned out to one or more SDK listeners."""

    def __init__(self, sub_id: int, key_expr: str, local_key_expr: str, topic: str) -> None:
        self.sub_id = sub_id
        self.key_expr = key_expr
        self.local_key_expr = local_key_expr
        self.topic = topic
        self.listeners: list[Subscription] = []

    def push(self, frame: dict[str, Any]) -> None:
        for listener in list(self.listeners):
            listener._push(frame)

    def stop(self) -> None:
        for listener in list(self.listeners):
            listener._stop()
        self.listeners.clear()


class FrameConnection:
    def __init__(self, sock: ssl.SSLSocket, hello_ack: dict[str, Any]) -> None:
        self.hello_ack = hello_ack
        self._sock = sock
        self._send_lock = threading.Lock()
        self._pending_lock = threading.Lock()
        self._pending: dict[int, _Pending] = {}
        self._next_id = 1
        self._subs_lock = threading.Lock()
        self._channels: dict[int, _Channel] = {}
        self._early_events: dict[int, collections.deque[dict[str, Any]]] = {}
        self._out_lock = threading.Lock()
        self._outbox: collections.deque[bytes] = collections.deque()
        self._current_out: bytes | None = None
        self._current_out_offset = 0
        self._closing = False
        self._closed = threading.Event()
        self._shutdown_lock = threading.Lock()
        self._shutdown_done = False
        self._io_broken = False
        self._io_error: BaseException | None = None
        self._recv_buf = bytearray()
        self._wake_lock = threading.Lock()
        self._wake_r, self._wake_w = socket.socketpair()
        self._wake_r.setblocking(False)
        self._wake_w.setblocking(False)
        self._sock.setblocking(False)
        self._io_thread = threading.Thread(target=self._io_loop, name="shidou-sdk-io", daemon=True)
        self._io_thread.start()

    @property
    def closed(self) -> bool:
        return self._closed.is_set()

    @property
    def last_io_error(self) -> BaseException | None:
        return self._io_error

    def _alloc_id(self) -> int:
        with self._send_lock:
            value = self._next_id
            self._next_id += 1
            return value

    def _wake(self) -> None:
        with self._wake_lock:
            try:
                self._wake_w.send(b"\x01")
            except OSError:
                pass

    def send_frame(self, frame: dict[str, Any]) -> None:
        data = encode_frame_object(frame)
        with self._out_lock:
            if self._closed.is_set() or self._closing:
                raise _errors.ConnectionClosedError("gateway connection is closed")
            if len(self._outbox) >= MAX_OUTBOX_FRAMES:
                raise _errors.SdkError("outbound frame queue is full; gateway is not draining")
            self._outbox.append(data)
        self._wake()

    def request(self, frame: dict[str, Any], timeout_s: float = 5.0) -> dict[str, Any]:
        fid = self._alloc_id()
        outgoing = dict(frame)
        outgoing["id"] = fid
        pending = _Pending()
        with self._pending_lock:
            if self._closed.is_set():
                raise _errors.ConnectionClosedError("gateway connection is closed")
            self._pending[fid] = pending
        try:
            self.send_frame(outgoing)
        except BaseException:
            with self._pending_lock:
                self._pending.pop(fid, None)
            raise
        if not pending.event.wait(timeout_s):
            with self._pending_lock:
                self._pending.pop(fid, None)
            raise _errors.TimeoutError(f"gateway request timed out after {timeout_s}s")
        result = pending.frame
        if result is None:
            raise _errors.ConnectionClosedError("gateway connection closed before a reply arrived")
        return result

    def rpc_frame(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        lease: dict[str, Any] | None = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        frame: dict[str, Any] = {"type": "rpc", "method": method, "params": dict(params or {})}
        if lease is not None:
            frame["lease"] = lease
        return self.request(frame, timeout_s=timeout_s)

    def publish_frame_nowait(
        self,
        key_expr: str,
        payload: dict[str, Any],
        *,
        lease: dict[str, Any] | None = None,
    ) -> None:
        """单向无回包发送控制流帧（``no_ack=True``，消除高频 RTT 阻塞）。"""
        with self._pending_lock:
            if self._closed.is_set():
                raise _errors.ConnectionClosedError("gateway connection is closed")
            fid = self._next_id
            self._next_id += 1
        frame: dict[str, Any] = {
            "type": "publish",
            "id": fid,
            "key_expr": key_expr,
            "payload": dict(payload or {}),
            "no_ack": True,
        }
        if lease is not None:
            frame["lease"] = lease
        self.send_frame(frame)

    def publish_frame(
        self,
        key_expr: str,
        payload: dict[str, Any],
        *,
        lease: dict[str, Any] | None = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        frame: dict[str, Any] = {"type": "publish", "key_expr": key_expr, "payload": dict(payload or {})}
        if lease is not None:
            frame["lease"] = lease
        return self.request(frame, timeout_s=timeout_s)

    def subscribe(
        self,
        key_expr: str,
        *,
        callback: Callable[[Any], None] | None = None,
        mapper: Callable[[Any, dict[str, Any]], Any] | None = None,
        queue_size: int = 1024,
    ) -> Subscription:
        result = self.request({"type": "subscribe", "key_expr": key_expr}, timeout_s=5.0)
        if result.get("type") == "error":
            status = result.get("status") or {}
            raise _errors.StatusError.from_status(status, payload=result, method=f"subscribe {key_expr}")
        if result.get("type") != "subscribe_result":
            raise _errors.SdkError(f"unexpected subscribe reply type {result.get('type')!r}")
        status = result.get("status") or {}
        if int(status.get("code", -1)) != 0:
            raise _errors.StatusError.from_status(status, payload=result, method=f"subscribe {key_expr}")
        sub_id = result.get("subscription")
        if not isinstance(sub_id, int):
            raise _errors.SdkError("gateway subscribe_result is missing a numeric subscription id")
        with self._subs_lock:
            channel = self._channels.get(sub_id)
            if channel is None:
                channel = _Channel(
                    sub_id,
                    str(result.get("key_expr", key_expr) or key_expr),
                    str(result.get("local_key_expr", "") or ""),
                    str(result.get("topic", "") or ""),
                )
                self._channels[sub_id] = channel
            sub = Subscription(
                self,
                sub_id,
                key_expr=channel.key_expr,
                local_key_expr=channel.local_key_expr,
                topic=channel.topic,
                queue_size=queue_size,
                callback=callback,
                mapper=mapper,
            )
            channel.listeners.append(sub)
            early = self._early_events.pop(sub_id, None)
            if early:
                for frame in early:
                    sub._push(frame)
        return sub

    def unsubscribe_listener(self, sub: Subscription) -> None:
        send_unsubscribe = False
        with self._subs_lock:
            channel = self._channels.get(sub.id)
            if channel is not None:
                if sub in channel.listeners:
                    channel.listeners.remove(sub)
                if not channel.listeners:
                    del self._channels[sub.id]
                    send_unsubscribe = True
        sub._stop()
        if send_unsubscribe and not self._closed.is_set():
            try:
                self.request({"type": "unsubscribe", "subscription": sub.id}, timeout_s=2.0)
            except _errors.SdkError:
                pass

    def ping(self, timeout_s: float = 5.0) -> dict[str, Any]:
        return self.request({"type": "ping"}, timeout_s=timeout_s)

    def close(self, timeout_s: float = 1.5) -> None:
        if self._closed.is_set():
            return
        with self._out_lock:
            if not self._closing:
                self._closing = True
                if len(self._outbox) < MAX_OUTBOX_FRAMES:
                    self._outbox.append(encode_frame_object({"type": "bye", "id": 0}))
        self._wake()
        if threading.current_thread() is not self._io_thread:
            self._io_thread.join(timeout=timeout_s)
        if self._io_thread.is_alive():
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._io_thread.join(timeout=0.5)
        if not self._closed.is_set():
            self._shutdown_io()

    def _ssl_pending(self) -> int:
        try:
            pending = self._sock.pending()
        except (AttributeError, OSError, ValueError):
            return 0
        return int(pending) if pending else 0

    def _io_loop(self) -> None:
        try:
            while True:
                with self._out_lock:
                    closing = self._closing
                    has_out = self._current_out is not None or bool(self._outbox)
                if closing and not has_out:
                    break
                rlist = [self._sock, self._wake_r]
                wlist = [self._sock] if has_out else []
                try:
                    readable, writable, _ = select.select(rlist, wlist, [], 0.5)
                except (OSError, ValueError) as exc:
                    self._io_error = exc
                    break
                if self._wake_r in readable:
                    try:
                        while self._wake_r.recv(4096):
                            pass
                    except (BlockingIOError, InterruptedError, OSError):
                        pass
                if self._sock in readable or self._ssl_pending() > 0:
                    self._read_available()
                    if self._io_broken:
                        break
                if self._sock in writable or (has_out and self._sock in readable and not self._io_broken):
                    self._write_available()
                    if self._io_broken:
                        break
        except BaseException as exc:  # pragma: no cover - defensive transport failure path
            self._io_error = exc
        finally:
            self._shutdown_io()

    def _read_available(self) -> None:
        while True:
            try:
                data = self._sock.recv(65536)
            except (ssl.SSLWantReadError, ssl.SSLWantWriteError, BlockingIOError):
                return
            except OSError as exc:
                self._io_error = exc
                self._io_broken = True
                return
            if not data:
                self._io_error = _errors.ConnectionClosedError("gateway closed the connection")
                self._io_broken = True
                return
            self._recv_buf.extend(data)
            self._parse_frames()
            if self._io_broken:
                return

    def _write_available(self) -> None:
        while True:
            with self._out_lock:
                if self._current_out is None:
                    if not self._outbox:
                        return
                    self._current_out = self._outbox.popleft()
                    self._current_out_offset = 0
                current = self._current_out
                offset = self._current_out_offset
            if current is None:
                return
            try:
                sent = self._sock.send(memoryview(current)[offset:])
            except (ssl.SSLWantWriteError, ssl.SSLWantReadError, BlockingIOError):
                return
            except OSError as exc:
                self._io_error = exc
                self._io_broken = True
                return
            if sent <= 0:
                return
            offset += sent
            with self._out_lock:
                if offset >= len(current):
                    self._current_out = None
                    self._current_out_offset = 0
                else:
                    self._current_out_offset = offset

    def _parse_frames(self) -> None:
        while True:
            if len(self._recv_buf) < 4:
                return
            length = struct.unpack(">I", self._recv_buf[:4])[0]
            if length == 0 or length > MAX_FRAME_BYTES:
                self._io_error = _errors.SdkError(f"gateway sent an invalid frame length {length}")
                self._io_broken = True
                return
            total = 4 + length
            if len(self._recv_buf) < total:
                return
            payload = bytes(self._recv_buf[4:total])
            del self._recv_buf[:total]
            try:
                frame = json.loads(payload.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                self._io_error = _errors.SdkError(f"gateway sent invalid JSON: {exc}")
                self._io_broken = True
                return
            if not isinstance(frame, dict):
                self._io_error = _errors.SdkError("gateway frame must be a JSON object")
                self._io_broken = True
                return
            self._route_frame(frame)

    def _route_frame(self, frame: dict[str, Any]) -> None:
        frame_type = frame.get("type")
        if frame_type == "event":
            sub_id = frame.get("subscription")
            if not isinstance(sub_id, int):
                return
            with self._subs_lock:
                channel = self._channels.get(sub_id)
                if channel is None:
                    early = self._early_events.get(sub_id)
                    if early is None:
                        early = collections.deque(maxlen=EARLY_EVENT_LIMIT)
                        self._early_events[sub_id] = early
                    early.append(frame)
                    return
            channel.push(frame)
            return
        fid = frame.get("id")
        if isinstance(fid, int) and not isinstance(fid, bool):
            with self._pending_lock:
                pending = self._pending.pop(fid, None)
            if pending is not None:
                pending.frame = frame
                pending.event.set()

    def _shutdown_io(self) -> None:
        with self._shutdown_lock:
            if self._shutdown_done:
                return
            self._shutdown_done = True
        self._closed.set()
        with self._subs_lock:
            channels = list(self._channels.values())
            self._channels.clear()
            self._early_events.clear()
        for channel in channels:
            channel.stop()
        with self._pending_lock:
            pendings = list(self._pending.values())
            self._pending.clear()
        for pending in pendings:
            pending.frame = None
            pending.event.set()
        try:
            self._sock.close()
        except OSError:
            pass
        for sock in (self._wake_r, self._wake_w):
            try:
                sock.close()
            except OSError:
                pass
