//! Reads `mission.yaml` (plus `board.yaml` for output names), validates it and
//! writes `$OUT_DIR/mission.rs`, which `src/fsm.rs` includes. It defines
//! `MISSION` plus `STATE_NAMES` / `CHANNEL_NAMES` for logs and telemetry.
//!
//! Both files default to the repository root; override with the
//! `MISSION_YAML` / `BOARD_YAML` environment variables.
//!
//! Every problem found is reported at once, with the transition or state it
//! came from, and fails the build. `Mission::validate` re-checks the result
//! at compile time.

use indexmap::IndexMap;
use serde::Deserialize;
use serde_yaml::Value;
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::{env, fmt, fs};

const STANDARD_GRAVITY: f64 = 9.806_65;

// ---------------------------------------------------------------- schema --

#[derive(Deserialize)]
struct MissionFile {
    mission: MissionSection,
}

/// Only `primary` is consumed here; tracking/telemetry keys are ignored.
#[derive(Deserialize)]
struct MissionSection {
    primary: Primary,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Primary {
    channels: IndexMap<String, ChannelDef>,
    states: IndexMap<String, StateDef>,
    initial_state: String,
    transitions: Vec<TransitionDef>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ChannelDef {
    #[serde(rename = "use")]
    output: String,
    pulse: Option<Value>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StateDef {
    #[serde(default)]
    hold: Vec<String>,
    #[serde(default)]
    on_enter: Vec<ActionDef>,
    #[serde(default)]
    on_leave: Vec<ActionDef>,
    rf_strategy: Option<String>,
    #[serde(default)]
    transmit: Vec<String>,
    // On-board logging: accepted but not consumed yet.
    #[serde(default)]
    #[expect(dead_code, reason = "no on-board storage yet")]
    store: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ActionDef {
    fire: String,
    delay: Option<Value>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TransitionDef {
    from: String,
    to: String,
    /// One predicate or a list of predicates, all of which must hold.
    when: Value,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PredicateDef {
    signal: Option<String>,
    above: Option<Value>,
    below: Option<Value>,
    between: Option<[Value; 2]>,
    #[serde(rename = "for")]
    hold_for: Option<Value>,
    event: Option<String>,
    time_in_state: Option<Value>,
}

#[derive(Deserialize)]
struct BoardFile {
    board: BoardSection,
}

/// Only output names are needed, for `channels.*.use`.
#[derive(Deserialize)]
struct BoardSection {
    outputs: IndexMap<String, Value>,
}

// ----------------------------------------------------------------- entry --

/// Prints its message verbatim when the build script fails.
struct BuildError(String);

impl fmt::Debug for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

fn main() -> Result<(), BuildError> {
    let manifest_dir = PathBuf::from(env_var("CARGO_MANIFEST_DIR")?);
    let out_dir = PathBuf::from(env_var("OUT_DIR")?);
    let root = manifest_dir.join("..").join("..");
    let mission_path = path_from_env("MISSION_YAML", root.join("mission.yaml"));
    let board_path = path_from_env("BOARD_YAML", root.join("board.yaml"));

    println!("cargo::rerun-if-env-changed=MISSION_YAML");
    println!("cargo::rerun-if-env-changed=BOARD_YAML");
    println!("cargo::rerun-if-changed={}", mission_path.display());
    println!("cargo::rerun-if-changed={}", board_path.display());

    let mission: MissionFile = read_yaml(&mission_path)?;
    let board: BoardFile = read_yaml(&board_path)?;

    let mut generator = Generator {
        outputs: &board.board.outputs,
        primary: &mission.mission.primary,
        errors: Vec::new(),
    };
    let code = generator.generate();

    if !generator.errors.is_empty() {
        return Err(BuildError(format!(
            "{} has {} error(s):\n  - {}",
            mission_path.display(),
            generator.errors.len(),
            generator.errors.join("\n  - ")
        )));
    }

    for warning in reachability_warnings(&mission.mission.primary) {
        println!("cargo::warning={warning}");
    }

    let out = out_dir.join("mission.rs");
    fs::write(&out, code).map_err(|e| BuildError(format!("writing {}: {e}", out.display())))
}

fn env_var(name: &str) -> Result<String, BuildError> {
    env::var(name).map_err(|e| BuildError(format!("{name}: {e}")))
}

fn path_from_env(name: &str, default: PathBuf) -> PathBuf {
    env::var_os(name).map_or(default, PathBuf::from)
}

fn read_yaml<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<T, BuildError> {
    let text = fs::read_to_string(path)
        .map_err(|e| BuildError(format!("reading {}: {e}", path.display())))?;
    serde_yaml::from_str(&text).map_err(|e| BuildError(format!("{}: {e}", path.display())))
}

// ------------------------------------------------------------- generator --

struct Generator<'a> {
    outputs: &'a IndexMap<String, Value>,
    primary: &'a Primary,
    errors: Vec<String>,
}

impl Generator<'_> {
    fn generate(&mut self) -> String {
        let primary = self.primary;

        for name in primary.states.keys() {
            self.check_name("state", name);
        }
        for name in primary.channels.keys() {
            self.check_name("channel", name);
        }
        if u8::try_from(primary.states.len()).is_err() {
            self.errors.push(format!("{} states; at most 255 allowed", primary.states.len()));
        }
        if u8::try_from(primary.channels.len()).is_err() {
            self.errors.push(format!("{} channels; at most 255 allowed", primary.channels.len()));
        }

        let initial = self.state_id(&primary.initial_state, "initial_state");
        let channels = self.channels();
        let transitions = self.transitions();
        let states = self.states(&transitions);

        let state_names = names_literal(primary.states.keys());
        let channel_names = names_literal(primary.channels.keys());

        format!(
            "// @generated by onboard/core/build.rs from mission.yaml. Do not edit.\n\
             \n\
             pub static MISSION: crate::mission::Mission<'static> = crate::mission::Mission {{\n\
             \x20   initial_state: crate::mission::StateId({initial}),\n\
             \x20   channels: &[\n{channels}    ],\n\
             \x20   states: &[\n{states}    ],\n\
             }};\n\
             \n\
             /// State names, indexed by `StateId`.\n\
             pub static STATE_NAMES: &[&str] = &[{state_names}];\n\
             \n\
             /// Channel names, indexed by `ChannelId`.\n\
             pub static CHANNEL_NAMES: &[&str] = &[{channel_names}];\n"
        )
    }

    fn channels(&mut self) -> String {
        let mut code = String::new();
        let mut used_by: IndexMap<&str, &str> = IndexMap::new();
        for (name, channel) in &self.primary.channels {
            let ctx = format!("channel `{name}`");
            if let Some(other) = used_by.insert(&channel.output, name) {
                self.errors.push(format!(
                    "{ctx}: output `{}` is already used by channel `{other}`",
                    channel.output
                ));
            }
            let output = match self.outputs.get_index_of(&channel.output).map(u8::try_from) {
                Some(Ok(id)) => id,
                _ => {
                    let known: Vec<_> = self.outputs.keys().map(String::as_str).collect();
                    self.errors.push(format!(
                        "{ctx}: unknown output `{}` (board.yaml has: {})",
                        channel.output,
                        known.join(", ")
                    ));
                    0
                }
            };
            let drive = match &channel.pulse {
                Some(pulse) => match parse_duration_ms(pulse) {
                    Ok(ms) => format!("crate::mission::Drive::Pulse {{ ms: {ms} }}"),
                    Err(e) => {
                        self.errors.push(format!("{ctx}: pulse: {e}"));
                        "crate::mission::Drive::Hold".into()
                    }
                },
                None => "crate::mission::Drive::Hold".into(),
            };
            code.push_str(&format!(
                "        // {name}\n        crate::mission::Channel {{ output: proto::board::OutputId({output}), drive: {drive} }},\n"
            ));
        }
        code
    }

    /// Generated `Transition` expressions, grouped by source state index.
    fn transitions(&mut self) -> Vec<Vec<String>> {
        let primary = self.primary;
        let mut by_state = vec![Vec::new(); primary.states.len()];

        for (index, transition) in primary.transitions.iter().enumerate() {
            let ctx = format!(
                "transition {} ({} -> {})",
                index.saturating_add(1),
                transition.from,
                transition.to
            );
            let from = primary.states.get_index_of(&transition.from);
            if from.is_none() {
                self.errors.push(format!("{ctx}: unknown state `{}`", transition.from));
            }
            let to = self.state_id(&transition.to, &ctx);

            let predicates: Vec<&Value> = match &transition.when {
                Value::Sequence(items) => items.iter().collect(),
                other => vec![other],
            };
            if predicates.is_empty() {
                self.errors.push(format!("{ctx}: `when` is empty"));
            }

            let mut triggers = String::new();
            for predicate in predicates {
                match serde_yaml::from_value::<PredicateDef>(predicate.clone())
                    .map_err(|e| e.to_string())
                    .and_then(|def| trigger(&def))
                {
                    Ok(code) => triggers.push_str(&format!("                        {code},\n")),
                    Err(e) => self.errors.push(format!("{ctx}: {e}")),
                }
            }

            if let Some(list) = from.and_then(|i| by_state.get_mut(i)) {
                list.push(format!(
                    "                crate::mission::Transition {{\n\
                     \x20                   to_state: crate::mission::StateId({to}), // {}\n\
                     \x20                   when: &[\n{triggers}                    ],\n\
                     \x20               }},\n",
                    transition.to
                ));
            }
        }
        by_state
    }

    fn states(&mut self, transitions: &[Vec<String>]) -> String {
        let primary = self.primary;
        let mut code = String::new();

        for ((name, state), outgoing) in primary.states.iter().zip(transitions) {
            let ctx = format!("state `{name}`");

            let mut hold = Vec::new();
            for channel in &state.hold {
                if let Some(id) = self.channel_id(channel, &ctx, Drive::Hold) {
                    hold.push(format!("crate::mission::ChannelId({id})"));
                }
            }
            let on_enter = self.actions(&state.on_enter, &format!("{ctx} on_enter"));
            let on_leave = self.actions(&state.on_leave, &format!("{ctx} on_leave"));

            let mut transmit = Vec::new();
            for stream in &state.transmit {
                match stream_of(stream) {
                    Ok(variant) => transmit.push(format!("crate::mission::Stream::{variant}")),
                    Err(e) => self.errors.push(format!("{ctx} transmit: {e}")),
                }
            }

            let rf_strategy = match state.rf_strategy.as_deref() {
                None | Some("round_robin") => "RoundRobin",
                Some("up") => "Up",
                Some(other) => {
                    self.errors.push(format!(
                        "{ctx}: unknown rf_strategy `{other}` (expected round_robin or up)"
                    ));
                    "RoundRobin"
                }
            };

            code.push_str(&format!(
                "        // {name}\n\
                 \x20       crate::mission::State {{\n\
                 \x20           on_enter: &[{on_enter}],\n\
                 \x20           on_leave: &[{on_leave}],\n\
                 \x20           hold: &[{hold}],\n\
                 \x20           transmit: &[{transmit}],\n\
                 \x20           transitions: &[\n{transitions}            ],\n\
                 \x20           rf_strategy: crate::mission::RfStrategy::{rf_strategy},\n\
                 \x20       }},\n",
                hold = hold.join(", "),
                transmit = transmit.join(", "),
                transitions = outgoing.concat(),
            ));
        }
        code
    }

    fn actions(&mut self, actions: &[ActionDef], ctx: &str) -> String {
        let mut code = Vec::new();
        for action in actions {
            let Some(channel) = self.channel_id(&action.fire, ctx, Drive::Pulse) else {
                continue;
            };
            let delay_ms = match action.delay.as_ref().map(parse_duration_ms) {
                None => 0,
                Some(Ok(ms)) => ms,
                Some(Err(e)) => {
                    self.errors.push(format!("{ctx}: delay: {e}"));
                    0
                }
            };
            code.push(format!(
                "crate::mission::Action::Fire {{ channel: crate::mission::ChannelId({channel}), delay_ms: {delay_ms} }}"
            ));
        }
        code.join(", ")
    }

    fn state_id(&mut self, name: &str, ctx: &str) -> u8 {
        match self.primary.states.get_index_of(name).map(u8::try_from) {
            Some(Ok(id)) => id,
            _ => {
                self.errors.push(format!("{ctx}: unknown state `{name}`"));
                0
            }
        }
    }

    /// Resolves a channel name and checks it is driven the way `use_as` needs.
    fn channel_id(&mut self, name: &str, ctx: &str, use_as: Drive) -> Option<u8> {
        let Some((index, _, channel)) = self.primary.channels.get_full(name) else {
            self.errors.push(format!("{ctx}: unknown channel `{name}`"));
            return None;
        };
        match (use_as, channel.pulse.is_some()) {
            (Drive::Pulse, false) => self.errors.push(format!(
                "{ctx}: `fire: {name}` needs a pulse channel; give `{name}` a `pulse:` duration"
            )),
            (Drive::Hold, true) => self.errors.push(format!(
                "{ctx}: `hold: [{name}]` needs a hold channel; `{name}` has a `pulse:`"
            )),
            _ => {}
        }
        u8::try_from(index).ok()
    }

    fn check_name(&mut self, kind: &str, name: &str) {
        let mut chars = name.chars();
        let valid = chars.next().is_some_and(|c| c.is_ascii_lowercase())
            && chars.all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_');
        if !valid {
            self.errors.push(format!(
                "{kind} name `{name}` must be snake_case (a-z, 0-9, _), starting with a letter"
            ));
        }
    }
}

#[derive(Clone, Copy)]
enum Drive {
    Pulse,
    Hold,
}

/// Generates one `MonoTrigger` expression.
fn trigger(def: &PredicateDef) -> Result<String, String> {
    let has_comparator = def.above.is_some() || def.below.is_some() || def.between.is_some();

    match (&def.signal, &def.event, &def.time_in_state) {
        (Some(signal), None, None) => {
            let (variant, dimension) = signal_of(signal)?;
            let comp = match (&def.above, &def.below, &def.between) {
                (Some(v), None, None) => {
                    format!("Above({:?})", parse_quantity(v, dimension)?)
                }
                (None, Some(v), None) => {
                    format!("Below({:?})", parse_quantity(v, dimension)?)
                }
                (None, None, Some([lo, hi])) => {
                    let lo = parse_quantity(lo, dimension)?;
                    let hi = parse_quantity(hi, dimension)?;
                    if lo > hi {
                        return Err(format!("between: lower bound {lo} is above upper bound {hi}"));
                    }
                    format!("Between({lo:?}, {hi:?})")
                }
                _ => {
                    return Err(format!(
                        "signal `{signal}` needs exactly one of `above`, `below`, `between`"
                    ));
                }
            };
            let ms = def.hold_for.as_ref().map_or(Ok(0), parse_duration_ms)?;
            Ok(format!(
                "crate::mission::MonoTrigger::ConditionBecomesTrue {{ condition: crate::mission::Condition {{ \
                 signal: crate::estimation::Signal::{variant}, comp: crate::mission::Comparator::{comp} }}, \
                 time_to_be_true_ms: {ms} }}"
            ))
        }
        (None, Some(event), None) if !has_comparator && def.hold_for.is_none() => {
            let variant = match event.as_str() {
                "apogee" => "Apogee",
                other => return Err(format!("unknown event `{other}` (expected: apogee)")),
            };
            Ok(format!(
                "crate::mission::MonoTrigger::EventTriggered(crate::estimation::FlightEvent::{variant})"
            ))
        }
        (None, None, Some(duration)) if !has_comparator && def.hold_for.is_none() => {
            let ms = parse_duration_ms(duration)?;
            Ok(format!("crate::mission::MonoTrigger::TimeInState {{ ms: {ms} }}"))
        }
        (None, Some(_), None) | (None, None, Some(_)) => Err(
            "`above`/`below`/`between`/`for` only apply to `signal` predicates".into(),
        ),
        _ => Err("each predicate needs exactly one of `signal`, `event`, `time_in_state`".into()),
    }
}

fn stream_of(name: &str) -> Result<&'static str, String> {
    Ok(match name {
        "imu" => "Imu",
        "baro" => "Baro",
        "gps" => "Gps",
        "battery" => "Battery",
        "configuration" => "Configuration",
        other => {
            return Err(format!(
                "unknown stream `{other}` (expected: imu, baro, gps, battery, configuration)"
            ));
        }
    })
}

// ----------------------------------------------------------------- units --

#[derive(Clone, Copy, Debug)]
enum Dimension {
    Length,
    Speed,
    Accel,
    Angle,
    Duration,
}

fn signal_of(name: &str) -> Result<(&'static str, Dimension), String> {
    Ok(match name {
        "altitude_agl" => ("AltitudeAgl", Dimension::Length),
        "vertical_speed" => ("VerticalSpeed", Dimension::Speed),
        "vertical_accel" => ("VerticalAccel", Dimension::Accel),
        "axial_accel" | "accel_z" => ("AxialAccel", Dimension::Accel),
        "tilt" => ("Tilt", Dimension::Angle),
        other => {
            return Err(format!(
                "unknown signal `{other}` (expected: altitude_agl, vertical_speed, \
                 vertical_accel, axial_accel/accel_z, tilt)"
            ));
        }
    })
}

/// SI multiplier for `unit` in `dimension`. An empty unit means SI, except for
/// durations, which must always say ms/s/min.
fn unit_factor(dimension: Dimension, unit: &str) -> Option<f64> {
    Some(match (dimension, unit) {
        (Dimension::Length, "" | "m") => 1.0,
        (Dimension::Length, "ft") => 0.3048,
        (Dimension::Length, "km") => 1000.0,
        (Dimension::Speed, "" | "m/s") => 1.0,
        (Dimension::Speed, "ft/s") => 0.3048,
        (Dimension::Speed, "km/h") => 1.0 / 3.6,
        (Dimension::Accel, "" | "m/s2" | "m/s^2" | "m/s²") => 1.0,
        (Dimension::Accel, "g") => STANDARD_GRAVITY,
        (Dimension::Angle, "" | "deg" | "°") => 1.0,
        (Dimension::Duration, "ms") => 1.0,
        (Dimension::Duration, "s") => 1000.0,
        (Dimension::Duration, "min") => 60_000.0,
        _ => return None,
    })
}

fn units_for(dimension: Dimension) -> &'static str {
    match dimension {
        Dimension::Length => "m, ft, km",
        Dimension::Speed => "m/s, ft/s, km/h",
        Dimension::Accel => "g, m/s2",
        Dimension::Angle => "deg",
        Dimension::Duration => "ms, s, min",
    }
}

/// Parses `3g`, `300m`, `-1`, `1.5s` etc. into SI units (ms for durations).
fn parse_si(value: &Value, dimension: Dimension) -> Result<f64, String> {
    let (number, unit) = match value {
        Value::Number(n) => (n.to_string(), String::new()),
        Value::String(s) => {
            let s = s.trim();
            let split = s
                .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | '_')))
                .unwrap_or(s.len());
            let (number, unit) = s.split_at_checked(split).unwrap_or((s, ""));
            (number.replace('_', ""), unit.trim().to_owned())
        }
        other => return Err(format!("expected a quantity like `3g` or `300m`, got {other:?}")),
    };
    let number: f64 = number
        .parse()
        .map_err(|_| format!("`{number}{unit}` does not start with a number"))?;
    let factor = unit_factor(dimension, &unit).ok_or_else(|| {
        if unit.is_empty() {
            format!("`{number}` needs a unit ({})", units_for(dimension))
        } else {
            format!("unknown unit `{unit}`; expected {}", units_for(dimension))
        }
    })?;
    let si = number * factor;
    if si.is_finite() {
        Ok(si)
    } else {
        Err(format!("`{number}{unit}` is not a finite number"))
    }
}

fn parse_quantity(value: &Value, dimension: Dimension) -> Result<f32, String> {
    let si = parse_si(value, dimension)?;
    #[expect(clippy::cast_possible_truncation, reason = "f32 is the FSM's working precision")]
    Ok(si as f32)
}

fn parse_duration_ms(value: &Value) -> Result<u32, String> {
    let ms = parse_si(value, Dimension::Duration)?;
    if ms < 0.0 || ms > f64::from(u32::MAX) || ms.fract() != 0.0 {
        return Err(format!("{ms} ms must be a whole number of ms in 0..=4294967295"));
    }
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "range and integrality checked above"
    )]
    Ok(ms as u32)
}

// ------------------------------------------------------------------ misc --

fn names_literal<'a>(names: impl Iterator<Item = &'a String>) -> String {
    names.map(|n| format!("{n:?}")).collect::<Vec<_>>().join(", ")
}

/// States no transition chain from `initial_state` can reach.
fn reachability_warnings(primary: &Primary) -> Vec<String> {
    let mut reached = vec![false; primary.states.len()];
    let mut queue = VecDeque::new();
    if let Some(i) = primary.states.get_index_of(&primary.initial_state) {
        queue.push_back(i);
    }
    while let Some(i) = queue.pop_front() {
        match reached.get_mut(i) {
            Some(seen) if !*seen => *seen = true,
            _ => continue,
        }
        let Some(from) = primary.states.get_index(i).map(|(name, _)| name) else {
            continue;
        };
        for t in primary.transitions.iter().filter(|t| &t.from == from) {
            if let Some(to) = primary.states.get_index_of(&t.to) {
                queue.push_back(to);
            }
        }
    }
    primary
        .states
        .keys()
        .zip(&reached)
        .filter(|(_, reached)| !**reached)
        .map(|(name, _)| {
            format!(
                "mission.yaml: state `{name}` is unreachable from `{}`",
                primary.initial_state
            )
        })
        .collect()
}
