//! Mission data model, its compile-time validation, and the generated
//! [`MISSION`].

use crate::estimation::{Estimate, FlightEvent, Signal};
use proto::board::OutputId;

type Identifier = u8;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct StateId(pub Identifier);

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub struct ChannelId(pub Identifier);

#[derive(Debug)]
pub struct Mission<'m> {
    pub initial_state: StateId,
    /// Indexed by `ChannelId`.
    pub channels: &'m [Channel],
    /// Indexed by `StateId`.
    pub states: &'m [State<'m>],
}

/// A mission-level name for a physical output, and how to drive it.
#[derive(Clone, Debug)]
pub struct Channel {
    pub output: OutputId,
    pub drive: Drive,
}

#[derive(Clone, Copy, Debug)]
pub enum Drive {
    /// `fire` turns the output on for `ms`.
    Pulse { ms: u32 },
    /// On while a state lists the channel in `hold`.
    Hold,
}

#[derive(Clone, Debug)]
pub struct State<'m> {
    pub on_enter: &'m [Action],
    pub on_leave: &'m [Action],
    /// Channels driven for as long as this state is active.
    pub hold: &'m [ChannelId],
    /// Telemetry streams sent while this state is active.
    pub transmit: &'m [Stream],
    /// Outgoing transitions, in priority order: the first to fire wins.
    pub transitions: &'m [Transition<'m>],
    pub rf_strategy: RfStrategy,
}

#[derive(Clone, Copy, Debug)]
pub enum Action {
    Fire { channel: ChannelId, delay_ms: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stream {
    Imu,
    Baro,
    Gps,
    /// No source yet; accepted so missions can already list it.
    Battery,
    /// No source yet; accepted so missions can already list it.
    Configuration,
}

#[derive(Clone, Copy, Debug)]
pub enum RfStrategy {
    RoundRobin,
    Up,
}

/// Fires when *all* of `when` are satisfied.
#[derive(Clone, Debug)]
pub struct Transition<'m> {
    pub to_state: StateId,
    pub when: &'m [MonoTrigger],
}

#[derive(Clone, Debug)]
pub enum MonoTrigger {
    /// `condition` has held continuously for at least `time_to_be_true_ms`.
    ConditionBecomesTrue {
        condition: Condition,
        time_to_be_true_ms: u32,
    },
    /// The event has been detected at some point since boot.
    EventTriggered(FlightEvent),
    /// The FSM has been in the current state for at least `ms`.
    TimeInState { ms: u32 },
}

#[derive(Clone, Debug)]
pub struct Condition {
    pub signal: Signal,
    pub comp: Comparator,
}

#[derive(Clone, Debug)]
pub enum Comparator {
    Above(f32),
    Below(f32),
    /// Inclusive on both ends.
    Between(f32, f32),
}

impl Condition {
    pub(crate) fn is_true(&self, estimate: &Estimate) -> bool {
        let value = estimate.signal(self.signal);
        match self.comp {
            Comparator::Above(rhs) => value > rhs,
            Comparator::Below(rhs) => value < rhs,
            Comparator::Between(min, max) => value >= min && value <= max,
        }
    }
}

/// Most `ConditionBecomesTrue` triggers any one state may have. Each needs a
/// timer slot in the [`Fsm`](super::Fsm).
pub const MAX_TIMED_TRIGGERS_PER_STATE: usize = 8;

/// Most channels a mission may define. Each needs a slot in the
/// [`OutputScheduler`](crate::outputs::OutputScheduler).
pub const MAX_CHANNELS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissionError {
    TooManyStates,
    TooManyChannels,
    InitialStateOutOfRange,
    ChannelOutOfRange { state: StateId },
    TransitionTargetOutOfRange { from: StateId },
    TooManyTimedTriggers { state: StateId },
}

impl<'m> Mission<'m> {
    /// Checks every `StateId` and `ChannelId` is in range and the mission fits
    /// the runtime's fixed-size tables. Runs at compile time for [`MISSION`].
    pub const fn validate(&self) -> Result<(), MissionError> {
        if self.states.len() > Identifier::MAX as usize {
            return Err(MissionError::TooManyStates);
        }
        if self.channels.len() > MAX_CHANNELS {
            return Err(MissionError::TooManyChannels);
        }
        if !self.contains(self.initial_state) {
            return Err(MissionError::InitialStateOutOfRange);
        }

        let mut id: Identifier = 0;
        let mut states = self.states;
        while let Some((state, rest)) = states.split_first() {
            let from = StateId(id);
            let mut timed: usize = 0;

            if !self.actions_in_range(state.on_enter)
                || !self.actions_in_range(state.on_leave)
                || !self.channels_in_range(state.hold)
            {
                return Err(MissionError::ChannelOutOfRange { state: from });
            }

            let mut transitions = state.transitions;
            while let Some((transition, rest)) = transitions.split_first() {
                if !self.contains(transition.to_state) {
                    return Err(MissionError::TransitionTargetOutOfRange { from });
                }
                let mut triggers = transition.when;
                while let Some((trigger, rest)) = triggers.split_first() {
                    if let MonoTrigger::ConditionBecomesTrue { .. } = trigger {
                        timed = timed.saturating_add(1);
                    }
                    triggers = rest;
                }
                transitions = rest;
            }

            if timed > MAX_TIMED_TRIGGERS_PER_STATE {
                return Err(MissionError::TooManyTimedTriggers { state: from });
            }
            id = id.saturating_add(1);
            states = rest;
        }
        Ok(())
    }

    const fn contains(&self, id: StateId) -> bool {
        (id.0 as usize) < self.states.len()
    }

    const fn has_channel(&self, id: ChannelId) -> bool {
        (id.0 as usize) < self.channels.len()
    }

    const fn channels_in_range(&self, mut ids: &[ChannelId]) -> bool {
        while let Some((id, rest)) = ids.split_first() {
            if !self.has_channel(*id) {
                return false;
            }
            ids = rest;
        }
        true
    }

    const fn actions_in_range(&self, mut actions: &[Action]) -> bool {
        while let Some((action, rest)) = actions.split_first() {
            let Action::Fire { channel, .. } = action;
            if !self.has_channel(*channel) {
                return false;
            }
            actions = rest;
        }
        true
    }

    /// Looks up a state. Only call with IDs from a validated mission.
    #[expect(
        clippy::indexing_slicing,
        reason = "StateIds come from a mission checked by `validate`"
    )]
    pub fn state(&self, id: StateId) -> &'m State<'m> {
        &self.states[usize::from(id.0)]
    }
}

// `MISSION`, `STATE_NAMES` and `CHANNEL_NAMES`, generated by build.rs from mission.yaml.
include!(concat!(env!("OUT_DIR"), "/mission.rs"));

const _: () = assert!(
    !matches!(MISSION.validate(), Err(MissionError::TooManyTimedTriggers { .. })),
    "a state in mission.yaml has more `for:` conditions than MAX_TIMED_TRIGGERS_PER_STATE"
);
const _: () = assert!(
    !matches!(MISSION.validate(), Err(MissionError::TooManyChannels)),
    "mission.yaml defines more channels than MAX_CHANNELS"
);
const _: () = assert!(MISSION.validate().is_ok(), "mission.yaml failed validation");

/// Building blocks for test missions.
#[cfg(test)]
pub(crate) mod fixtures {
    use super::*;

    pub const G: f32 = 9.806_65;
    pub const PAD: StateId = StateId(0);
    pub const ASCENT: StateId = StateId(1);
    pub const DROGUE: StateId = StateId(2);
    pub const MAIN: StateId = StateId(3);
    pub const LANDED: StateId = StateId(4);

    pub const fn state<'m>(transitions: &'m [Transition<'m>]) -> State<'m> {
        State {
            on_enter: &[],
            on_leave: &[],
            hold: &[],
            transmit: &[],
            transitions,
            rf_strategy: RfStrategy::RoundRobin,
        }
    }

    pub const fn when(signal: Signal, comp: Comparator, ms: u32) -> MonoTrigger {
        MonoTrigger::ConditionBecomesTrue {
            condition: Condition { signal, comp },
            time_to_be_true_ms: ms,
        }
    }

    /// Mirrors `mission.yaml`, minus channels.
    pub static TEST_MISSION: Mission<'static> = Mission {
        initial_state: PAD,
        channels: &[],
        states: &[
            state(&[Transition {
                to_state: ASCENT,
                when: &[when(Signal::AxialAccel, Comparator::Above(3.0 * G), 100)],
            }]),
            state(&[
                Transition {
                    to_state: DROGUE,
                    when: &[MonoTrigger::EventTriggered(FlightEvent::Apogee)],
                },
                Transition {
                    to_state: DROGUE,
                    when: &[MonoTrigger::TimeInState { ms: 120_000 }],
                },
            ]),
            state(&[Transition {
                to_state: MAIN,
                when: &[when(Signal::AltitudeAgl, Comparator::Below(300.0), 250)],
            }]),
            state(&[Transition {
                to_state: LANDED,
                when: &[when(
                    Signal::VerticalSpeed,
                    Comparator::Between(-1.0, 1.0),
                    5_000,
                )],
            }]),
            state(&[]),
        ],
    };

    const _: () = assert!(TEST_MISSION.validate().is_ok());
}

#[cfg(test)]
mod tests {
    use super::fixtures::state;
    use super::*;

    #[test]
    fn validate_rejects_bad_target() {
        static BAD: Mission<'static> = Mission {
            initial_state: StateId(0),
            channels: &[],
            states: &[state(&[Transition {
                to_state: StateId(7),
                when: &[],
            }])],
        };
        assert_eq!(
            BAD.validate(),
            Err(MissionError::TransitionTargetOutOfRange { from: StateId(0) })
        );
    }

    #[test]
    fn validate_rejects_bad_channel() {
        static BAD: Mission<'static> = Mission {
            initial_state: StateId(0),
            channels: &[],
            states: &[State {
                hold: &[ChannelId(0)],
                ..state(&[])
            }],
        };
        assert_eq!(
            BAD.validate(),
            Err(MissionError::ChannelOutOfRange { state: StateId(0) })
        );
    }
}
