//! The mission: an immutable description of states, transitions and output
//! channels (generated from `mission.yaml` by build.rs), and the [`Fsm`] that
//! steps through it.
//!
//! States are opaque [`StateId`]s: what they mean comes entirely from the
//! mission definition, so the same code serves single-stage, multi-stage or
//! any other flight profile.

mod fsm;
mod model;

pub use fsm::{Fsm, StateChange};
pub use model::*;
