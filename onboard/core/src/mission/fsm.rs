//! Runtime state machine over a [`Mission`].

use super::model::{MAX_TIMED_TRIGGERS_PER_STATE, Mission, MonoTrigger, State, StateId};
use crate::estimation::{Estimate, FlightEvent};
use crate::time::held_for;

/// Every [`FlightEvent`] seen since boot. Events latch so a transition can't
/// miss one that arrived on an earlier tick.
#[derive(Clone, Copy, Debug, Default)]
struct EventLog {
    apogee: bool,
}

impl EventLog {
    fn record(&mut self, event: FlightEvent) {
        match event {
            FlightEvent::Apogee => self.apogee = true,
        }
    }

    fn contains(&self, event: FlightEvent) -> bool {
        match event {
            FlightEvent::Apogee => self.apogee,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StateChange {
    pub from: StateId,
    pub to: StateId,
}

pub struct Fsm<'m> {
    mission: &'m Mission<'m>,
    current_state_id: StateId,
    entered_at_us: u64,
    /// When each `ConditionBecomesTrue` trigger of the current state became
    /// true, in declaration order. Cleared on every state change.
    true_since_us: [Option<u64>; MAX_TIMED_TRIGGERS_PER_STATE],
    events: EventLog,
}

impl<'m> Fsm<'m> {
    pub const fn new(mission: &'m Mission<'m>, now_us: u64) -> Self {
        Self {
            mission,
            current_state_id: mission.initial_state,
            entered_at_us: now_us,
            true_since_us: [None; MAX_TIMED_TRIGGERS_PER_STATE],
            events: EventLog { apogee: false },
        }
    }

    pub fn current_state_id(&self) -> StateId {
        self.current_state_id
    }

    pub fn current_state(&self) -> &'m State<'m> {
        self.mission.state(self.current_state_id)
    }

    pub fn on_event(&mut self, event: FlightEvent) {
        self.events.record(event);
    }

    /// Evaluates the current state's transitions at `now_us` and takes the
    /// first that fires. Running the states' actions is up to the caller.
    pub fn update(&mut self, now_us: u64, estimate: &Estimate) -> Option<StateChange> {
        let state = self.current_state();
        let mut timers = self.true_since_us.iter_mut();
        let mut fired = None;

        for transition in state.transitions {
            // Evaluate every trigger, even after one fails, so all timers
            // stay up to date.
            let mut satisfied = true;
            for trigger in transition.when {
                let ok = match trigger {
                    MonoTrigger::ConditionBecomesTrue {
                        condition,
                        time_to_be_true_ms,
                    } => match timers.next() {
                        Some(since) if condition.is_true(estimate) => {
                            held_for(now_us, *since.get_or_insert(now_us), *time_to_be_true_ms)
                        }
                        Some(since) => {
                            *since = None;
                            false
                        }
                        // Only reachable for a mission that failed `validate`.
                        None => false,
                    },
                    MonoTrigger::EventTriggered(event) => self.events.contains(*event),
                    MonoTrigger::TimeInState { ms } => held_for(now_us, self.entered_at_us, *ms),
                };
                satisfied = satisfied && ok;
            }
            if satisfied && fired.is_none() {
                fired = Some(transition.to_state);
            }
        }

        let to = fired?;
        let from = self.current_state_id;
        self.current_state_id = to;
        self.entered_at_us = now_us;
        self.true_since_us = [None; MAX_TIMED_TRIGGERS_PER_STATE];
        Some(StateChange { from, to })
    }
}

#[cfg(test)]
#[allow(clippy::arithmetic_side_effects, reason = "test timestamps cannot overflow")]
mod tests {
    use super::*;
    use crate::estimation::Signal;
    use crate::mission::fixtures::*;
    use crate::mission::{Comparator, Transition};

    fn est(time_ms: u64) -> (u64, Estimate) {
        (time_ms * 1000, Estimate::at_rest(time_ms * 1000))
    }

    fn step(fsm: &mut Fsm<'_>, (now_us, estimate): (u64, Estimate)) -> Option<StateId> {
        fsm.update(now_us, &estimate).map(|c| c.to)
    }

    fn with(time_ms: u64, f: impl FnOnce(&mut Estimate)) -> (u64, Estimate) {
        let (now, mut e) = est(time_ms);
        f(&mut e);
        (now, e)
    }

    #[test]
    fn liftoff_needs_condition_held() {
        let mut fsm = Fsm::new(&TEST_MISSION, 0);
        let boost = |t| with(t, |e| e.axial_accel_ms2 = 5.0 * G);

        assert_eq!(step(&mut fsm, boost(0)), None);
        assert_eq!(step(&mut fsm, boost(50)), None);
        // Dropout resets the timer.
        assert_eq!(step(&mut fsm, est(60)), None);
        assert_eq!(step(&mut fsm, boost(70)), None);
        assert_eq!(step(&mut fsm, boost(160)), None);
        let (now, e) = boost(170);
        assert_eq!(
            fsm.update(now, &e),
            Some(StateChange {
                from: PAD,
                to: ASCENT
            })
        );
    }

    #[test]
    fn apogee_event_and_timeout_both_deploy_drogue() {
        let mut fsm = Fsm::new(&TEST_MISSION, 0);
        fsm.current_state_id = ASCENT;
        assert_eq!(step(&mut fsm, est(1_000)), None);
        fsm.on_event(FlightEvent::Apogee);
        assert_eq!(step(&mut fsm, est(1_010)), Some(DROGUE));

        let mut fsm = Fsm::new(&TEST_MISSION, 0);
        fsm.current_state_id = ASCENT;
        assert_eq!(step(&mut fsm, est(119_999)), None);
        assert_eq!(step(&mut fsm, est(120_000)), Some(DROGUE));
    }

    #[test]
    fn timers_reset_on_state_change() {
        let mut fsm = Fsm::new(&TEST_MISSION, 0);
        fsm.current_state_id = DROGUE;
        let low = |t| with(t, |e| e.alt_m = 200.0);
        assert_eq!(step(&mut fsm, low(0)), None);
        assert_eq!(step(&mut fsm, low(250)), Some(MAIN));
        // MAIN reuses timer slot 0. It must start fresh at t=300, not carry
        // DROGUE's start of t=0 (which would fire at t=5000).
        assert_eq!(step(&mut fsm, low(300)), None);
        assert_eq!(step(&mut fsm, low(5_000)), None);
        assert_eq!(step(&mut fsm, low(5_299)), None);
        assert_eq!(step(&mut fsm, low(5_300)), Some(LANDED));
    }

    #[test]
    fn runs_a_mission_built_at_runtime() {
        // Thresholds and structure chosen at runtime, borrowed from locals.
        let threshold = 50.0;
        let triggers = [when(Signal::AltitudeAgl, Comparator::Above(threshold), 0)];
        let transitions = [Transition {
            to_state: StateId(1),
            when: &triggers,
        }];
        let states = [state(&transitions), state(&[])];
        let mission = Mission {
            initial_state: StateId(0),
            channels: &[],
            states: &states,
        };
        assert_eq!(mission.validate(), Ok(()));

        let mut fsm = Fsm::new(&mission, 0);
        assert_eq!(step(&mut fsm, with(0, |e| e.alt_m = 40.0)), None);
        assert_eq!(step(&mut fsm, with(10, |e| e.alt_m = 60.0)), Some(StateId(1)));
    }
}
