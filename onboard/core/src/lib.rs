//! Hardware-independent onboard logic.
//!
//! Everything here must build for both the STM32 and the host, so it can be
//! unit-tested with `cargo test`. Board-specific code (Embassy, HAL drivers,
//! pin assignments, defmt) lives in `onboard/firmware` and reaches this crate
//! through traits such as [`rf::Radio`].
//!
//! Sensor processing and the mission finite-state-machine belong here.
#![no_std]

pub mod rf;
