//! Hardware-independent onboard logic.
//!
//! Everything here builds for both the STM32 and the host, so the whole
//! flight pipeline can be tested with `cargo test`. The firmware crate only
//! feeds in [`sensors::SensorSample`]s and implements the [`hal`] traits;
//! [`flight::FlightComputer`] does the rest:
//!
//! ```text
//! SensorSample → Estimator → Estimate ─┬→ EventDetector → FlightEvent ─┐
//!                                      └───────────────────────────────┴→ Fsm
//! state changes → OutputScheduler → hal::Outputs       (pyro, buzzer, …)
//! samples, estimate, state → TelemetryPlanner → hal::TelemetrySink → radio task
//! ```
#![no_std]

pub mod estimation;
pub mod flight;
pub mod hal;
pub mod mission;
pub mod outputs;
pub mod sensors;
pub mod telemetry;
mod time;

#[cfg(feature = "f64")]
pub type Real = f64;
#[cfg(not(feature = "f64"))]
pub type Real = f32;
