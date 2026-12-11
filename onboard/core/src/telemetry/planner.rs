//! Decides which telemetry messages to queue each tick.
//!
//! A `Flight` status message (state + estimate) is always sent, periodically
//! and immediately on every state change. Raw sensor streams are sent only
//! while the current state lists them in `transmit`, each at its own rate.
//! The radio is far slower than the control loop, so rates are deliberately
//! low; anything the sink can't take is dropped and counted.

use crate::estimation::Estimate;
use crate::hal::TelemetrySink;
use crate::mission::{StateId, Stream};
use crate::sensors::{Reading, SensorSample};
use crate::time::{held_for, wire_ms};
use proto::rf::Message;

#[derive(Clone, Copy, Debug)]
pub struct TelemetryConfig {
    pub flight_period_ms: u32,
    pub imu_period_ms: u32,
    pub baro_period_ms: u32,
    pub gps_period_ms: u32,
}

impl TelemetryConfig {
    pub const DEFAULT: Self = Self {
        flight_period_ms: 500,
        imu_period_ms: 1_000,
        baro_period_ms: 1_000,
        gps_period_ms: 1_000,
    };
}

impl Default for TelemetryConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Periodic {
    last_sent_us: Option<u64>,
}

impl Periodic {
    /// Whether it's time to send again; if so, records that it was sent now.
    fn due(&mut self, now_us: u64, period_ms: u32) -> bool {
        let due = self
            .last_sent_us
            .is_none_or(|last| held_for(now_us, last, period_ms));
        if due {
            self.last_sent_us = Some(now_us);
        }
        due
    }
}

pub struct TelemetryPlanner {
    config: TelemetryConfig,
    flight: Periodic,
    imu: Periodic,
    baro: Periodic,
    gps: Periodic,
    latest_imu: Option<SensorSample>,
    latest_baro: Option<SensorSample>,
    latest_gnss: Option<SensorSample>,
    dropped: u32,
}

impl TelemetryPlanner {
    pub const fn new(config: TelemetryConfig) -> Self {
        Self {
            config,
            flight: Periodic { last_sent_us: None },
            imu: Periodic { last_sent_us: None },
            baro: Periodic { last_sent_us: None },
            gps: Periodic { last_sent_us: None },
            latest_imu: None,
            latest_baro: None,
            latest_gnss: None,
            dropped: 0,
        }
    }

    /// Messages the sink refused since boot.
    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Remembers the newest sample of each kind for the raw streams.
    pub fn record(&mut self, sample: &SensorSample) {
        let slot = match sample.reading {
            Reading::Imu { .. } => &mut self.latest_imu,
            Reading::Baro { .. } => &mut self.latest_baro,
            Reading::Gnss { .. } => &mut self.latest_gnss,
        };
        *slot = Some(sample.clone());
    }

    pub fn tick(
        &mut self,
        now_us: u64,
        state: StateId,
        transmit: &[Stream],
        estimate: &Estimate,
        state_changed: bool,
        sink: &mut impl TelemetrySink,
    ) {
        let flight_due = self.flight.due(now_us, self.config.flight_period_ms);
        if state_changed && !flight_due {
            self.flight.last_sent_us = Some(now_us);
        }
        if flight_due || state_changed {
            self.send(
                sink,
                Message::Flight {
                    time_ms: wire_ms(now_us),
                    state: state.0,
                    alt_m: estimate.alt_m,
                    vel_ms: estimate.vel_ms,
                },
            );
        }

        for stream in transmit {
            let message = match stream {
                Stream::Imu if self.imu.due(now_us, self.config.imu_period_ms) => {
                    self.latest_imu.as_ref().map(to_message)
                }
                Stream::Baro if self.baro.due(now_us, self.config.baro_period_ms) => {
                    self.latest_baro.as_ref().map(to_message)
                }
                Stream::Gps if self.gps.due(now_us, self.config.gps_period_ms) => {
                    self.latest_gnss.as_ref().map(to_message)
                }
                // Not due, or no source yet (battery, configuration).
                _ => None,
            };
            if let Some(message) = message {
                self.send(sink, message);
            }
        }
    }

    fn send(&mut self, sink: &mut impl TelemetrySink, message: Message) {
        if !sink.push(message) {
            self.dropped = self.dropped.saturating_add(1);
        }
    }
}

/// Converts a sample to its wire form (see [`Message`] for units).
fn to_message(sample: &SensorSample) -> Message {
    let time_ms = wire_ms(sample.time_us);
    match sample.reading {
        Reading::Imu { accel, gyro } => Message::Imu {
            time_ms,
            accel: accel.map(|a| saturate_i16(a * 100.0)),
            gyro: gyro.map(|g| saturate_i16(g * 1000.0)),
        },
        Reading::Baro {
            pressure_pa,
            temp_c,
        } => Message::Baro {
            time_ms,
            pressure_pa: saturate_u32(pressure_pa),
            temp_cc: saturate_i16(temp_c * 100.0),
        },
        Reading::Gnss {
            lat,
            lon,
            alt_m,
            sats,
        } => Message::Gps {
            time_ms,
            lat_e7: lat,
            lon_e7: lon,
            alt_m: saturate_i32(alt_m),
            sats,
        },
    }
}

#[expect(clippy::cast_possible_truncation, reason = "float-to-int `as` saturates, which is the intent")]
fn saturate_i16(x: f32) -> i16 {
    x as i16
}

#[expect(clippy::cast_possible_truncation, reason = "float-to-int `as` saturates, which is the intent")]
fn saturate_i32(x: f32) -> i32 {
    x as i32
}

#[expect(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "float-to-int `as` saturates (negatives to 0), which is the intent"
)]
fn saturate_u32(x: f32) -> u32 {
    x as u32
}

#[cfg(test)]
#[allow(clippy::arithmetic_side_effects, clippy::panic, reason = "test code")]
mod tests {
    extern crate std;

    use super::*;
    use std::vec::Vec;

    #[derive(Default)]
    struct Capture(Vec<Message>);

    impl TelemetrySink for Capture {
        fn push(&mut self, message: Message) -> bool {
            self.0.push(message);
            true
        }
    }

    fn imu(time_us: u64) -> SensorSample {
        SensorSample {
            time_us,
            reading: Reading::Imu {
                accel: [0.0, 0.0, 9.81],
                gyro: [0.1, 0.0, 0.0],
            },
        }
    }

    #[test]
    fn flight_status_is_periodic_and_sent_on_state_change() {
        let mut planner = TelemetryPlanner::new(TelemetryConfig::DEFAULT);
        let mut sink = Capture::default();
        let est = Estimate::at_rest(0);

        planner.tick(0, StateId(0), &[], &est, false, &mut sink);
        planner.tick(100_000, StateId(0), &[], &est, false, &mut sink);
        planner.tick(200_000, StateId(1), &[], &est, true, &mut sink);
        planner.tick(500_000, StateId(1), &[], &est, false, &mut sink);
        planner.tick(700_000, StateId(1), &[], &est, false, &mut sink);

        let states: Vec<u8> = sink
            .0
            .iter()
            .filter_map(|m| match m {
                Message::Flight { state, .. } => Some(*state),
                _ => None,
            })
            .collect();
        // t=0, the change at t=200ms, then 500ms after that.
        assert_eq!(states, [0, 1, 1]);
    }

    #[test]
    fn raw_streams_only_when_listed() {
        let mut planner = TelemetryPlanner::new(TelemetryConfig::DEFAULT);
        let mut sink = Capture::default();
        let est = Estimate::at_rest(0);
        planner.record(&imu(0));

        planner.tick(0, StateId(0), &[], &est, false, &mut sink);
        assert!(!sink.0.iter().any(|m| matches!(m, Message::Imu { .. })));

        planner.tick(10, StateId(0), &[Stream::Imu], &est, false, &mut sink);
        let Some(Message::Imu { accel, gyro, .. }) =
            sink.0.iter().find(|m| matches!(m, Message::Imu { .. }))
        else {
            panic!("no IMU message");
        };
        assert_eq!(*accel, [0, 0, 981]);
        assert_eq!(*gyro, [100, 0, 0]);
    }
}
