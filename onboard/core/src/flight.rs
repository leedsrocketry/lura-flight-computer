//! [`FlightComputer`]: wires estimation, the mission FSM, outputs and
//! telemetry into one synchronous step function.
//!
//! The firmware's control task feeds in every sensor sample with
//! [`on_sample`](FlightComputer::on_sample) and calls
//! [`tick`](FlightComputer::tick) at a fixed rate. Nothing here blocks or
//! touches hardware directly, so the whole pipeline runs the same in tests.

use crate::estimation::{
    Estimate, Estimator, EstimatorConfig, EventDetector, EventDetectorConfig,
};
use crate::hal::{Outputs, TelemetrySink};
use crate::mission::{Fsm, Mission, StateChange, StateId};
use crate::outputs::OutputScheduler;
use crate::sensors::SensorSample;
use crate::telemetry::{TelemetryConfig, TelemetryPlanner};

#[derive(Clone, Copy, Debug)]
pub struct FlightConfig {
    pub estimator: EstimatorConfig,
    pub events: EventDetectorConfig,
    pub telemetry: TelemetryConfig,
}

impl FlightConfig {
    pub const DEFAULT: Self = Self {
        estimator: EstimatorConfig::DEFAULT,
        events: EventDetectorConfig::DEFAULT,
        telemetry: TelemetryConfig::DEFAULT,
    };
}

impl Default for FlightConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

pub struct FlightComputer<'m> {
    mission: &'m Mission<'m>,
    estimator: Estimator,
    detector: EventDetector,
    fsm: Fsm<'m>,
    scheduler: OutputScheduler<'m>,
    telemetry: TelemetryPlanner,
}

impl<'m> FlightComputer<'m> {
    /// Starts in the mission's initial state, whose `on_enter` actions and
    /// `hold` channels take effect on the first [`tick`](Self::tick).
    pub fn new(mission: &'m Mission<'m>, config: FlightConfig, now_us: u64) -> Self {
        let mut scheduler = OutputScheduler::new(mission);
        let initial = mission.state(mission.initial_state);
        scheduler.set_held(initial.hold);
        scheduler.schedule(initial.on_enter, now_us);

        Self {
            mission,
            estimator: Estimator::new(config.estimator),
            detector: EventDetector::new(config.events),
            fsm: Fsm::new(mission, now_us),
            scheduler,
            telemetry: TelemetryPlanner::new(config.telemetry),
        }
    }

    pub fn on_sample(&mut self, sample: &SensorSample) {
        self.estimator.on_sensor(sample);
        self.telemetry.record(sample);
    }

    /// One control step at `now_us`: detect events, advance the FSM, run any
    /// state-change actions, update outputs and queue telemetry.
    pub fn tick(
        &mut self,
        now_us: u64,
        outputs: &mut impl Outputs,
        sink: &mut impl TelemetrySink,
    ) -> Option<StateChange> {
        let estimate = self.estimator.estimate();
        if let Some(event) = self.detector.update(&estimate) {
            self.fsm.on_event(event);
        }

        let change = self.fsm.update(now_us, &estimate);
        if let Some(StateChange { from, to }) = change {
            let from = self.mission.state(from);
            let to = self.mission.state(to);
            self.scheduler.schedule(from.on_leave, now_us);
            self.scheduler.set_held(to.hold);
            self.scheduler.schedule(to.on_enter, now_us);
        }
        self.scheduler.update(now_us, outputs);

        self.telemetry.tick(
            now_us,
            self.fsm.current_state_id(),
            self.fsm.current_state().transmit,
            &estimate,
            change.is_some(),
            sink,
        );
        change
    }

    pub fn state_id(&self) -> StateId {
        self.fsm.current_state_id()
    }

    pub fn estimate(&self) -> Estimate {
        self.estimator.estimate()
    }

    /// Delayed fires that didn't fit the scheduler's queue.
    pub fn dropped_fires(&self) -> u16 {
        self.scheduler.dropped_fires()
    }

    /// Telemetry messages the sink refused.
    pub fn dropped_telemetry(&self) -> u32 {
        self.telemetry.dropped()
    }
}

#[cfg(test)]
#[allow(clippy::arithmetic_side_effects, reason = "test timestamps cannot overflow")]
mod tests {
    extern crate std;

    use super::*;
    use crate::estimation::Signal;
    use crate::mission::fixtures::{G, state, when};
    use crate::mission::{Action, Channel, ChannelId, Comparator, Drive, State, Stream, Transition};
    use crate::sensors::Reading;
    use proto::board::OutputId;
    use proto::rf::Message;
    use std::vec::Vec;

    #[derive(Default)]
    struct Pins(Vec<(u8, bool)>);

    impl Outputs for Pins {
        fn set(&mut self, output: OutputId, on: bool) {
            self.0.push((output.0, on));
        }
    }

    #[derive(Default)]
    struct Queue(Vec<Message>);

    impl TelemetrySink for Queue {
        fn push(&mut self, message: Message) -> bool {
            self.0.push(message);
            true
        }
    }

    /// Buzzer held on the pad; drogue fired when axial accel passes 3 g.
    static MISSION: Mission<'static> = Mission {
        initial_state: StateId(0),
        channels: &[
            Channel {
                output: OutputId(0),
                drive: Drive::Pulse { ms: 1_000 },
            },
            Channel {
                output: OutputId(2),
                drive: Drive::Hold,
            },
        ],
        states: &[
            State {
                hold: &[ChannelId(1)],
                transmit: &[Stream::Imu],
                ..state(&[Transition {
                    to_state: StateId(1),
                    when: &[when(Signal::AxialAccel, Comparator::Above(3.0 * G), 100)],
                }])
            },
            State {
                on_enter: &[Action::Fire {
                    channel: ChannelId(0),
                    delay_ms: 0,
                }],
                ..state(&[])
            },
        ],
    };

    fn imu(time_us: u64, axial_g: f32) -> SensorSample {
        SensorSample {
            time_us,
            reading: Reading::Imu {
                accel: [0.0, 0.0, axial_g * G],
                gyro: [0.0; 3],
            },
        }
    }

    #[test]
    fn samples_drive_state_outputs_and_telemetry() {
        let mut fc = FlightComputer::new(&MISSION, FlightConfig::DEFAULT, 0);
        let mut pins = Pins::default();
        let mut queue = Queue::default();

        // On the pad: buzzer on, drogue off.
        fc.on_sample(&imu(0, 1.0));
        assert_eq!(fc.tick(0, &mut pins, &mut queue), None);
        assert_eq!(pins.0, [(0, false), (2, true)]);
        pins.0.clear();

        // Boost for 100 ms at 10 ms ticks.
        let mut change = None;
        for t in (10..=110).step_by(10) {
            let now = t * 1000;
            fc.on_sample(&imu(now, 5.0));
            change = change.or(fc.tick(now, &mut pins, &mut queue));
        }
        assert_eq!(
            change,
            Some(StateChange {
                from: StateId(0),
                to: StateId(1)
            })
        );
        assert_eq!(fc.state_id(), StateId(1));
        // Buzzer released, drogue fired.
        assert_eq!(pins.0, [(0, true), (2, false)]);

        // Pulse ends after 1 s.
        fc.tick(1_110_000, &mut pins, &mut queue);
        assert_eq!(pins.0, [(0, true), (2, false), (0, false)]);

        // Telemetry: IMU while on the pad, flight status including the change.
        assert!(queue.0.iter().any(|m| matches!(m, Message::Imu { .. })));
        assert!(
            queue.0
                .iter()
                .any(|m| matches!(m, Message::Flight { state: 1, .. }))
        );
        assert_eq!(fc.dropped_fires(), 0);
    }
}
