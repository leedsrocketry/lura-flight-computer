//! Turning raw sensor samples into a flight-state [`Estimate`], and spotting
//! [`FlightEvent`]s in successive estimates.

mod events;
mod kalman;

pub use events::{EventDetector, EventDetectorConfig, FlightEvent};
pub use kalman::{Estimate, Estimator, EstimatorConfig, Signal};
