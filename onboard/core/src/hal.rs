//! What the firmware provides. Each trait has a hardware implementation in
//! `onboard/firmware` and a recording one in tests.

use proto::board::OutputId;
use proto::rf::Message;

/// Physical outputs from `board.yaml` (pyro channels, buzzer, ...).
pub trait Outputs {
    /// Drive `output` on or off. Only called when the level changes.
    fn set(&mut self, output: OutputId, on: bool);
}

/// Hands telemetry to the radio side. Called from the control loop, so it
/// must never block.
pub trait TelemetrySink {
    /// Queues `message`. Returns `false` if it was dropped (queue full).
    fn push(&mut self, message: Message) -> bool;
}

/// What the telemetry code needs from a radio chip.
#[allow(async_fn_in_trait)] // only used with concrete types, never `dyn` / `Send`-bounded
pub trait Radio {
    type Error: core::fmt::Debug;

    /// Send one packet and return once it is on air.
    async fn transmit(&mut self, payload: &[u8]) -> Result<(), Self::Error>;
}
