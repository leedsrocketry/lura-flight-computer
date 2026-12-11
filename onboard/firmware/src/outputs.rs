//! GPIO for the mission's outputs, implementing [`onboard_core::hal::Outputs`].
//!
//! `OutputId` is the output's position in `board.yaml` `outputs:`; this table
//! must match it until a board build script generates it.

use defmt::{info, warn};
use embassy_stm32::gpio::{Level, Output};
use onboard_core::hal::Outputs;
use proto::board::OutputId;

pub struct BoardOutputs {
    /// `drogue`: PC6.
    pub drogue: Output<'static>,
    /// `main`: PC7.
    pub main: Output<'static>,
    /// `buzzer`: PB6.
    pub buzzer: Output<'static>,
}

impl Outputs for BoardOutputs {
    fn set(&mut self, output: OutputId, on: bool) {
        let level = if on { Level::High } else { Level::Low };
        match output.0 {
            0 => self.drogue.set_level(level),
            1 => self.main.set_level(level),
            2 => self.buzzer.set_level(level),
            // `mock1`: no pin, just log it.
            3 => info!("mock1 -> {}", on),
            other => warn!("no pin for output {}", other),
        }
    }
}
