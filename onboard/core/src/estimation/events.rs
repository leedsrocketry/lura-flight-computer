//! Flight events that need more than a single threshold to detect.

use super::Estimate;
use crate::time::held_for;

/// Anything that is just "signal above/below X for T" belongs in a mission
/// condition instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightEvent {
    Apogee,
}

#[derive(Clone, Copy, Debug)]
pub struct EventDetectorConfig {
    /// Vertical speed that must be exceeded before apogee can be detected, m/s.
    pub apogee_arm_speed_ms: f32,
    /// How long vertical speed must stay negative before declaring apogee.
    pub apogee_hold_ms: u32,
}

impl EventDetectorConfig {
    pub const DEFAULT: Self = Self {
        apogee_arm_speed_ms: 20.0,
        apogee_hold_ms: 200,
    };
}

impl Default for EventDetectorConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Derives [`FlightEvent`]s from successive estimates. Knows nothing about the
/// mission's states, so it works for any flight profile.
pub struct EventDetector {
    config: EventDetectorConfig,
    apogee_armed: bool,
    descending_since_us: Option<u64>,
}

impl EventDetector {
    pub const fn new(config: EventDetectorConfig) -> Self {
        Self {
            config,
            apogee_armed: false,
            descending_since_us: None,
        }
    }

    pub fn update(&mut self, est: &Estimate) -> Option<FlightEvent> {
        // Arm once we're clearly climbing; fire once velocity has stayed
        // negative long enough. Baro must be trusted so a transonic
        // accel-only estimate can't trigger it.
        if est.vel_ms > self.config.apogee_arm_speed_ms {
            self.apogee_armed = true;
            self.descending_since_us = None;
            return None;
        }
        if !self.apogee_armed || !est.baro_trusted || est.vel_ms >= 0.0 {
            self.descending_since_us = None;
            return None;
        }
        let since = *self.descending_since_us.get_or_insert(est.time_us);
        if held_for(est.time_us, since, self.config.apogee_hold_ms) {
            self.apogee_armed = false;
            self.descending_since_us = None;
            return Some(FlightEvent::Apogee);
        }
        None
    }
}

#[cfg(test)]
#[allow(clippy::arithmetic_side_effects, reason = "test timestamps cannot overflow")]
mod tests {
    use super::*;

    fn at(time_ms: u64, vel_ms: f32, baro_trusted: bool) -> Estimate {
        Estimate {
            vel_ms,
            baro_trusted,
            ..Estimate::at_rest(time_ms * 1000)
        }
    }

    #[test]
    fn apogee_detected_once_after_climb() {
        let mut det = EventDetector::new(EventDetectorConfig::DEFAULT);

        // Never climbed fast enough: no apogee.
        assert_eq!(det.update(&at(0, -5.0, true)), None);
        assert_eq!(det.update(&at(500, -5.0, true)), None);

        assert_eq!(det.update(&at(1_000, 100.0, true)), None);
        assert_eq!(det.update(&at(2_000, -1.0, true)), None);
        assert_eq!(det.update(&at(2_199, -1.0, true)), None);
        assert_eq!(det.update(&at(2_200, -1.0, true)), Some(FlightEvent::Apogee));
        assert_eq!(det.update(&at(3_000, -10.0, true)), None);
    }

    #[test]
    fn apogee_ignored_while_baro_locked_out() {
        let mut det = EventDetector::new(EventDetectorConfig::DEFAULT);
        assert_eq!(det.update(&at(0, 300.0, false)), None);
        assert_eq!(det.update(&at(100, -1.0, false)), None);
        assert_eq!(det.update(&at(1_000, -1.0, false)), None);
    }
}
