//! Telemetry: deciding what to send ([`TelemetryPlanner`]) and framing it for
//! the radio ([`rf`]).

mod planner;
pub mod rf;

pub use planner::{TelemetryConfig, TelemetryPlanner};
