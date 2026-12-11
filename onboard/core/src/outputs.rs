//! Drives mission channels: pulses from `fire` actions (optionally delayed),
//! and levels held while a state lists the channel in `hold`.

use crate::hal::Outputs;
use crate::mission::{Action, ChannelId, Drive, MAX_CHANNELS, Mission};

/// Most delayed `fire`s that can be waiting at once. Fires beyond this are
/// dropped and counted in [`OutputScheduler::dropped_fires`].
pub const MAX_PENDING_FIRES: usize = 16;

#[derive(Clone, Copy, Debug, Default)]
struct ChannelRuntime {
    pulse_until_us: Option<u64>,
    /// A `fire` on a `Hold` channel latches it on for good.
    latched: bool,
    /// Last level written, so outputs are only touched on change.
    written: Option<bool>,
}

#[derive(Clone, Copy, Debug)]
struct PendingFire {
    at_us: u64,
    channel: ChannelId,
}

pub struct OutputScheduler<'m> {
    mission: &'m Mission<'m>,
    channels: [ChannelRuntime; MAX_CHANNELS],
    pending: [Option<PendingFire>; MAX_PENDING_FIRES],
    held: &'m [ChannelId],
    dropped_fires: u16,
}

impl<'m> OutputScheduler<'m> {
    pub fn new(mission: &'m Mission<'m>) -> Self {
        Self {
            mission,
            channels: [ChannelRuntime::default(); MAX_CHANNELS],
            pending: [None; MAX_PENDING_FIRES],
            held: &[],
            dropped_fires: 0,
        }
    }

    /// Queues `actions`; due ones start on the next [`update`](Self::update).
    pub fn schedule(&mut self, actions: &[Action], now_us: u64) {
        for action in actions {
            let Action::Fire { channel, delay_ms } = *action;
            let at_us = now_us.saturating_add(u64::from(delay_ms).saturating_mul(1000));
            match self.pending.iter_mut().find(|slot| slot.is_none()) {
                Some(slot) => *slot = Some(PendingFire { at_us, channel }),
                None => self.dropped_fires = self.dropped_fires.saturating_add(1),
            }
        }
    }

    /// Channels to hold on from now on (the current state's `hold`).
    pub fn set_held(&mut self, held: &'m [ChannelId]) {
        self.held = held;
    }

    pub fn dropped_fires(&self) -> u16 {
        self.dropped_fires
    }

    /// Starts due fires, ends finished pulses and writes any level changes.
    pub fn update(&mut self, now_us: u64, outputs: &mut impl Outputs) {
        for slot in &mut self.pending {
            let Some(fire) = *slot else { continue };
            if fire.at_us > now_us {
                continue;
            }
            *slot = None;
            let index = usize::from(fire.channel.0);
            let (Some(channel), Some(runtime)) =
                (self.mission.channels.get(index), self.channels.get_mut(index))
            else {
                continue;
            };
            match channel.drive {
                Drive::Pulse { ms } => {
                    // Timed from now, so a late tick never shortens the pulse.
                    let until = now_us.saturating_add(u64::from(ms).saturating_mul(1000));
                    runtime.pulse_until_us = Some(runtime.pulse_until_us.map_or(until, |u| u.max(until)));
                }
                Drive::Hold => runtime.latched = true,
            }
        }

        let channels = self.mission.channels.iter().zip(self.channels.iter_mut());
        for (index, (channel, runtime)) in channels.enumerate() {
            if runtime.pulse_until_us.is_some_and(|until| now_us >= until) {
                runtime.pulse_until_us = None;
            }
            let held = self.held.iter().any(|id| usize::from(id.0) == index);
            let on = runtime.pulse_until_us.is_some() || runtime.latched || held;
            if runtime.written != Some(on) {
                outputs.set(channel.output, on);
                runtime.written = Some(on);
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::arithmetic_side_effects, reason = "test timestamps cannot overflow")]
mod tests {
    extern crate std;

    use super::*;
    use crate::mission::fixtures::state;
    use crate::mission::{Channel, StateId};
    use proto::board::OutputId;
    use std::vec::Vec;

    #[derive(Default)]
    struct Recorder(Vec<(u8, bool)>);

    impl Outputs for Recorder {
        fn set(&mut self, output: OutputId, on: bool) {
            self.0.push((output.0, on));
        }
    }

    static MISSION: Mission<'static> = Mission {
        initial_state: StateId(0),
        channels: &[
            Channel {
                output: OutputId(4),
                drive: Drive::Pulse { ms: 1_000 },
            },
            Channel {
                output: OutputId(5),
                drive: Drive::Hold,
            },
        ],
        states: &[state(&[])],
    };

    #[test]
    fn writes_initial_levels_then_only_changes() {
        let mut sched = OutputScheduler::new(&MISSION);
        let mut out = Recorder::default();
        sched.update(0, &mut out);
        sched.update(10, &mut out);
        assert_eq!(out.0, [(4, false), (5, false)]);
    }

    #[test]
    fn delayed_pulse_runs_for_its_duration() {
        let mut sched = OutputScheduler::new(&MISSION);
        let mut out = Recorder::default();
        sched.update(0, &mut out);
        out.0.clear();

        sched.schedule(
            &[Action::Fire {
                channel: ChannelId(0),
                delay_ms: 500,
            }],
            0,
        );
        sched.update(499_000, &mut out);
        assert!(out.0.is_empty());
        sched.update(500_000, &mut out);
        assert_eq!(out.0, [(4, true)]);
        sched.update(1_499_000, &mut out);
        assert_eq!(out.0, [(4, true)]);
        sched.update(1_500_000, &mut out);
        assert_eq!(out.0, [(4, true), (4, false)]);
    }

    #[test]
    fn hold_follows_state() {
        static HOLD: [ChannelId; 1] = [ChannelId(1)];
        let mut sched = OutputScheduler::new(&MISSION);
        let mut out = Recorder::default();
        sched.set_held(&HOLD);
        sched.update(0, &mut out);
        assert_eq!(out.0, [(4, false), (5, true)]);
        sched.set_held(&[]);
        sched.update(10, &mut out);
        assert_eq!(out.0, [(4, false), (5, true), (5, false)]);
    }
}
