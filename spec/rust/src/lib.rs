//! Single-source contract bindings for `shidou.v1`.
//!
//! The Rust modules are generated at build time from `spec/` into `OUT_DIR`
//! by `spec/scripts/gen_contracts.py --lang rust`.

pub mod fault_codes {
    include!(concat!(env!("OUT_DIR"), "/rust/fault_codes.rs"));
}

pub mod messages {
    include!(concat!(env!("OUT_DIR"), "/rust/messages.rs"));
}

pub mod registry {
    include!(concat!(env!("OUT_DIR"), "/rust/registry.rs"));
}

pub mod schema_hash {
    include!(concat!(env!("OUT_DIR"), "/rust/schema_hash.rs"));
}

pub mod wire {
    include!(concat!(env!("OUT_DIR"), "/rust/wire.rs"));
}

pub use fault_codes::*;
pub use messages::*;
pub use registry::*;
pub use schema_hash::*;
pub use wire::*;
