//! Control lease with automatic RAII renewal and release-on-drop.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, Weak};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::client::ClientInner;
use crate::error::{Error, INVALID_STATE_CODE, LEASE_DENIED_CODE, LEASE_EXPIRED_CODE};
use crate::json::{Map, Value};
use crate::mapping;

/// Options for acquiring a control lease. The renewal worker starts automatically.
#[derive(Clone, Debug)]
pub struct LeaseOptions {
    pub group_mask: Option<u32>,
    pub groups: Vec<String>,
    pub mode: String,
    pub delegated: bool,
    pub delegate_to: Option<String>,
    pub ttl_ms: u64,
    pub display_name: Option<String>,
    pub stop_before_release: bool,
    pub renew_interval_s: f64,
}

impl Default for LeaseOptions {
    fn default() -> Self {
        Self {
            group_mask: None,
            groups: Vec::new(),
            mode: "CSP".to_string(),
            delegated: true,
            delegate_to: None,
            ttl_ms: 1000,
            display_name: None,
            stop_before_release: false,
            renew_interval_s: 0.3,
        }
    }
}

type StopSignal = Arc<(Mutex<bool>, Condvar)>;

pub(crate) struct LeaseState {
    client: Arc<ClientInner>,
    stop: StopSignal,
    token: Mutex<Map>,
    group_mask: u32,
    requested_ttl_ms: u64,
    granted_ttl_ms: AtomicU64,
    acquire_params: Map,
    stop_before_release: bool,
    renew_interval_s: f64,
    released: AtomicBool,
    renewals: AtomicU64,
    renew_errors: AtomicU64,
    reacquisitions: AtomicU64,
    last_remaining_ms: AtomicU64,
    last_renew_error: Mutex<String>,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl LeaseState {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        client: Arc<ClientInner>,
        token: Map,
        group_mask: u32,
        requested_ttl_ms: u64,
        granted_ttl_ms: u64,
        acquire_params: Map,
        stop_before_release: bool,
        renew_interval_s: f64,
    ) -> Arc<Self> {
        Arc::new(Self {
            client,
            stop: Arc::new((Mutex::new(false), Condvar::new())),
            token: Mutex::new(token),
            group_mask,
            requested_ttl_ms,
            granted_ttl_ms: AtomicU64::new(granted_ttl_ms),
            acquire_params,
            stop_before_release,
            renew_interval_s,
            released: AtomicBool::new(false),
            renewals: AtomicU64::new(0),
            renew_errors: AtomicU64::new(0),
            reacquisitions: AtomicU64::new(0),
            last_remaining_ms: AtomicU64::new(0),
            last_renew_error: Mutex::new(String::new()),
            thread: Mutex::new(None),
        })
    }

    pub(crate) fn start(self: &Arc<Self>) {
        let weak: Weak<LeaseState> = Arc::downgrade(self);
        let stop = Arc::clone(&self.stop);
        let interval = Duration::from_secs_f64(self.renew_interval_s.max(0.001));
        let handle = thread::Builder::new()
            .name("shidou-sdk-lease".to_string())
            .spawn(move || loop {
                {
                    let (lock, cv) = &*stop;
                    let guard = lock.lock().unwrap_or_else(|e| e.into_inner());
                    if *guard {
                        return;
                    }
                    let (guard, _) = cv
                        .wait_timeout_while(guard, interval, |stopped| !*stopped)
                        .unwrap_or_else(|e| e.into_inner());
                    if *guard {
                        return;
                    }
                }
                let Some(state) = weak.upgrade() else {
                    return;
                };
                if let Err(err) = state.renew_once_inner(true) {
                    if !state.released.load(Ordering::SeqCst) {
                        state.renew_errors.fetch_add(1, Ordering::SeqCst);
                        let mut slot = state
                            .last_renew_error
                            .lock()
                            .unwrap_or_else(|e| e.into_inner());
                        *slot = err.to_string();
                    }
                }
            });
        if let Ok(handle) = handle {
            let mut slot = self.thread.lock().unwrap_or_else(|e| e.into_inner());
            *slot = Some(handle);
        }
    }

    pub(crate) fn group_mask(&self) -> u32 {
        self.group_mask
    }

    pub(crate) fn requested_ttl_ms(&self) -> u64 {
        self.requested_ttl_ms
    }

    pub(crate) fn granted_ttl_ms(&self) -> u64 {
        self.granted_ttl_ms.load(Ordering::SeqCst)
    }

    pub(crate) fn released(&self) -> bool {
        self.released.load(Ordering::SeqCst)
    }

    pub(crate) fn active(&self) -> bool {
        !self.released() && self.client.connected()
    }

    pub(crate) fn token_value(&self) -> Value {
        Value::Object(self.token.lock().unwrap_or_else(|e| e.into_inner()).clone())
    }

    pub(crate) fn token_any(&self) -> Result<Map, Error> {
        if self.released() {
            return Err(Error::Sdk("lease has been released".to_string()));
        }
        Ok(self.token.lock().unwrap_or_else(|e| e.into_inner()).clone())
    }

    pub(crate) fn token_for_mask(&self, required_mask: u32) -> Result<Map, Error> {
        if self.released() {
            return Err(Error::Sdk("lease has been released".to_string()));
        }
        if required_mask != 0 && (self.group_mask & required_mask) != required_mask {
            return Err(Error::Sdk(format!(
                "lease group_mask {} does not cover required group mask {}",
                self.group_mask, required_mask
            )));
        }
        Ok(self.token.lock().unwrap_or_else(|e| e.into_inner()).clone())
    }

    pub(crate) fn lease_id(&self) -> String {
        let token = self.token.lock().unwrap_or_else(|e| e.into_inner());
        token
            .get("lease_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string()
    }

    pub(crate) fn epoch(&self) -> u64 {
        let token = self.token.lock().unwrap_or_else(|e| e.into_inner());
        match token.get("epoch").and_then(Value::as_i64) {
            Some(value) if value >= 0 => value as u64,
            _ => 0,
        }
    }

    pub(crate) fn renewals(&self) -> u64 {
        self.renewals.load(Ordering::SeqCst)
    }

    pub(crate) fn renew_errors(&self) -> u64 {
        self.renew_errors.load(Ordering::SeqCst)
    }

    pub(crate) fn reacquisitions(&self) -> u64 {
        self.reacquisitions.load(Ordering::SeqCst)
    }

    pub(crate) fn last_remaining_ms(&self) -> u64 {
        self.last_remaining_ms.load(Ordering::SeqCst)
    }

    pub(crate) fn last_renew_error(&self) -> String {
        self.last_renew_error
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }

    pub(crate) fn renew_once(&self) -> Result<(), Error> {
        self.renew_once_inner(false)
    }

    fn renew_once_inner(&self, background: bool) -> Result<(), Error> {
        let token = {
            if self.released() {
                return Ok(());
            }
            self.token.lock().unwrap_or_else(|e| e.into_inner()).clone()
        };
        if !self.client.connected() {
            return Err(Error::ConnectionClosed("connection closed".to_string()));
        }
        let mut params = Map::new();
        params.insert("ttl_ms".to_string(), Value::from(self.requested_ttl_ms));
        let reply = self.client.rpc_payload(
            "shidou/rpc/lease/renew_lease",
            Value::Object(params),
            Some(&token),
            2.0,
        );
        let payload = match reply {
            Ok(payload) => payload,
            Err(Error::Status(status))
                if status.code == LEASE_DENIED_CODE || status.code == LEASE_EXPIRED_CODE =>
            {
                return self.reacquire_inner(background);
            }
            Err(err) => return Err(err),
        };
        if self.released() {
            return Ok(());
        }
        self.renewals.fetch_add(1, Ordering::SeqCst);
        let remaining = payload
            .get("remaining_ms")
            .and_then(Value::as_i64)
            .unwrap_or(0)
            .max(0) as u64;
        self.last_remaining_ms.store(remaining, Ordering::SeqCst);
        *self
            .last_renew_error
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = String::new();
        Ok(())
    }

    fn wait_stop_timeout(&self, duration: Duration) -> bool {
        let (lock, cv) = &*self.stop;
        let guard = lock.lock().unwrap_or_else(|e| e.into_inner());
        if *guard {
            return true;
        }
        let (guard, _) = cv
            .wait_timeout_while(guard, duration, |stopped| !*stopped)
            .unwrap_or_else(|e| e.into_inner());
        *guard
    }

    fn reacquire_inner(&self, allow_transient_invalid_state: bool) -> Result<(), Error> {
        let attempts = if allow_transient_invalid_state { 2 } else { 1 };
        let mut response: Option<Value> = None;
        for attempt in 0..attempts {
            if self.released() {
                return Ok(());
            }
            if !self.client.connected() {
                return Err(Error::ConnectionClosed("connection closed".to_string()));
            }
            let params = self.acquire_params.clone();
            match self.client.rpc_payload(
                "shidou/rpc/lease/acquire_lease",
                Value::Object(params),
                None,
                2.0,
            ) {
                Ok(val) => {
                    response = Some(val);
                    break;
                }
                Err(Error::Status(status))
                    if allow_transient_invalid_state && status.code == INVALID_STATE_CODE =>
                {
                    if attempt == 0 {
                        if self.wait_stop_timeout(Duration::from_millis(100)) {
                            return Ok(());
                        }
                        continue;
                    }
                    return Ok(());
                }
                Err(err) => return Err(err),
            }
        }
        let Some(response) = response else {
            return Ok(());
        };
        let token = response
            .get("token")
            .and_then(Value::as_object)
            .cloned()
            .ok_or_else(|| Error::Sdk("acquire_lease reply is missing token".to_string()))?;
        if self.released() {
            return Ok(());
        }
        *self.token.lock().unwrap_or_else(|e| e.into_inner()) = token;
        if let Some(granted) = response
            .get("granted_ttl_ms")
            .and_then(Value::as_i64)
            .filter(|value| *value > 0)
        {
            self.granted_ttl_ms.store(granted as u64, Ordering::SeqCst);
        }
        self.reacquisitions.fetch_add(1, Ordering::SeqCst);
        *self
            .last_renew_error
            .lock()
            .unwrap_or_else(|e| e.into_inner()) = String::new();
        Ok(())
    }

    pub(crate) fn refresh(&self) -> Result<u64, Error> {
        self.renew_once()?;
        Ok(self.last_remaining_ms())
    }

    fn stop_groups_for_lease(&self, token: &Map, mask: u32) -> Result<(), Error> {
        for group in mapping::group_names_from_mask(mask) {
            let mut params = Map::new();
            params.insert("planning_group".to_string(), Value::String(group.clone()));
            if self
                .client
                .rpc_payload(
                    "shidou/rpc/control/stop",
                    Value::Object(params),
                    Some(token),
                    1.0,
                )
                .is_err()
            {
                return Err(Error::Sdk(format!(
                    "soft stop failed for group {group}"
                )));
            }
        }
        Ok(())
    }

    pub(crate) fn release(&self) {
        if self.released.swap(true, Ordering::SeqCst) {
            return;
        }
        {
            let (lock, cv) = &*self.stop;
            *lock.lock().unwrap_or_else(|e| e.into_inner()) = true;
            cv.notify_all();
        }
        let handle = {
            let mut slot = self.thread.lock().unwrap_or_else(|e| e.into_inner());
            slot.take()
        };
        if let Some(handle) = handle {
            if handle.thread().id() != thread::current().id() {
                let _ = handle.join();
            }
        }
        let token = self.token.lock().unwrap_or_else(|e| e.into_inner()).clone();
        if self.client.connected() {
            if self.stop_before_release {
                let _ = self.stop_groups_for_lease(&token, self.group_mask);
            }
            let _ = self.client.rpc_payload(
                "shidou/rpc/lease/release_lease",
                Value::Object(Map::new()),
                Some(&token),
                2.0,
            );
        }
        self.client.forget_lease_state(self);
    }
}

/// RAII guard for an acquired control lease.
///
/// The renewal worker renews the lease every `renew_interval_s` (300 ms by default).
/// Dropping or calling [`LeaseGuard::release`] stops renewal and releases the lease
/// on the gateway.
pub struct LeaseGuard {
    state: Arc<LeaseState>,
}

impl LeaseGuard {
    pub(crate) fn new(state: Arc<LeaseState>) -> Self {
        Self { state }
    }

    pub fn lease_id(&self) -> String {
        self.state.lease_id()
    }

    pub fn epoch(&self) -> u64 {
        self.state.epoch()
    }

    pub fn group_mask(&self) -> u32 {
        self.state.group_mask()
    }

    pub fn requested_ttl_ms(&self) -> u64 {
        self.state.requested_ttl_ms()
    }

    pub fn granted_ttl_ms(&self) -> u64 {
        self.state.granted_ttl_ms()
    }

    pub fn released(&self) -> bool {
        self.state.released()
    }

    pub fn active(&self) -> bool {
        self.state.active()
    }

    pub fn token(&self) -> Value {
        self.state.token_value()
    }

    pub fn renewals(&self) -> u64 {
        self.state.renewals()
    }

    pub fn renew_errors(&self) -> u64 {
        self.state.renew_errors()
    }

    pub fn reacquisitions(&self) -> u64 {
        self.state.reacquisitions()
    }

    pub fn last_remaining_ms(&self) -> u64 {
        self.state.last_remaining_ms()
    }

    pub fn last_renew_error(&self) -> String {
        self.state.last_renew_error()
    }

    pub fn refresh(&self) -> Result<u64, Error> {
        self.state.refresh()
    }

    pub fn release(&self) {
        self.state.release();
    }

    pub(crate) fn token_any(&self) -> Result<Map, Error> {
        self.state.token_any()
    }

    pub(crate) fn token_for_mask(&self, required_mask: u32) -> Result<Map, Error> {
        self.state.token_for_mask(required_mask)
    }
}

impl Drop for LeaseGuard {
    fn drop(&mut self) {
        self.state.release();
    }
}
