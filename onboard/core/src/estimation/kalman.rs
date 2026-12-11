//! Vertical state estimator.
//!
//! A 3-state linear Kalman filter over `[altitude, vertical velocity, accel bias]`:
//!
//! - **Predict** at IMU rate. The accelerometer's specific force is projected
//!   onto the tracked "up" vector and gravity removed, giving vertical
//!   acceleration as the control input.
//! - **Update** on each barometer sample with altitude relative to the pad.
//!   Barometer updates are skipped while |velocity| is in the transonic
//!   lockout band, where shock waves corrupt static pressure.
//!
//! Attitude is tracked only as the world "up" vector in the body frame:
//! initialised from gravity on the pad, propagated with the gyro, and pulled
//! back towards the accelerometer whenever the vehicle looks stationary.
//!
//! Units: accel in m/s², gyro in rad/s, pressure in Pa, time in µs.

use crate::sensors::{Reading, SensorSample};
use libm::{acosf, fabsf, powf, sqrtf};

/// Standard gravity, m/s².
const G: f32 = 9.806_65;

type Vec3 = [f32; 3];
type Mat3 = [[f32; 3]; 3];

#[derive(Clone, Copy, Debug)]
pub struct Estimate {
    pub time_us: u64,
    pub alt_m: f32,
    pub vel_ms: f32,
    /// Vertical (world-frame) acceleration with gravity removed, m/s².
    pub accel_ms2: f32,
    /// Raw specific force along the rocket's long axis, m/s². Includes gravity
    /// (≈ +1 g on the pad) and is valid even before calibration completes.
    pub axial_accel_ms2: f32,
    pub tilt_deg: f32,
    pub baro_trusted: bool,        // false during transonic lockout
    pub up_body: Option<[f32; 3]>, // unit vector, body frame
}

/// A scalar read from an [`Estimate`], as referenced by mission conditions.
#[derive(Clone, Copy, Debug)]
pub enum Signal {
    /// Altitude above the pad, m.
    AltitudeAgl,
    /// Vertical velocity, m/s, positive up.
    VerticalSpeed,
    /// Vertical acceleration with gravity removed, m/s².
    VerticalAccel,
    /// Raw accelerometer reading along the rocket's long axis, m/s² (≈ +1 g on the pad).
    AxialAccel,
    /// Angle between the rocket's long axis and vertical, degrees.
    Tilt,
}

impl Estimate {
    pub fn signal(&self, s: Signal) -> f32 {
        match s {
            Signal::AltitudeAgl => self.alt_m,
            Signal::VerticalSpeed => self.vel_ms,
            Signal::VerticalAccel => self.accel_ms2,
            Signal::AxialAccel => self.axial_accel_ms2,
            Signal::Tilt => self.tilt_deg,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EstimatorConfig {
    /// Accelerometer white noise, m/s² (1σ).
    pub accel_noise: f32,
    /// Accelerometer bias random walk, m/s²/√s.
    pub accel_bias_walk: f32,
    /// Barometric altitude noise, m (1σ).
    pub baro_noise_m: f32,
    /// Enter baro lockout above this |velocity|, m/s.
    pub baro_lockout_enter_ms: f32,
    /// Leave baro lockout below this |velocity|, m/s. Must be < enter.
    pub baro_lockout_exit_ms: f32,
    /// IMU gaps longer than this are not integrated, s.
    pub max_dt_s: f32,
    /// Samples of each sensor averaged on the pad before the filter starts.
    pub calibration_samples: u16,
    /// Rocket's long axis (nose direction) in the IMU body frame, unit vector.
    pub rocket_axis_body: Vec3,
    /// Gain pulling `up_body` towards the accelerometer when stationary, 1/s.
    pub stationary_correction_gain: f32,
    /// |‖accel‖ − g| below this counts as stationary, m/s².
    pub stationary_accel_tolerance: f32,
    /// ‖gyro‖ below this counts as stationary, rad/s.
    pub stationary_gyro_tolerance: f32,
}

impl EstimatorConfig {
    pub const DEFAULT: Self = Self {
        accel_noise: 0.5,
        accel_bias_walk: 0.05,
        baro_noise_m: 1.0,
        baro_lockout_enter_ms: 220.0,
        baro_lockout_exit_ms: 180.0,
        max_dt_s: 0.1,
        calibration_samples: 100,
        rocket_axis_body: [0.0, 0.0, 1.0],
        stationary_correction_gain: 1.0,
        stationary_accel_tolerance: 0.5,
        stationary_gyro_tolerance: 0.05,
    };
}

impl Default for EstimatorConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Running sums used to establish the pad reference.
#[derive(Clone, Copy, Debug)]
struct Calibration {
    pressure_sum: f32,
    pressure_count: u16,
    accel_sum: Vec3,
    accel_count: u16,
}

#[derive(Clone, Copy, Debug)]
enum Phase {
    Calibrating(Calibration),
    Running {
        ground_pressure_pa: f32,
        up_body: Vec3,
    },
}

pub struct Estimator {
    config: EstimatorConfig,
    phase: Phase,
    /// `[altitude m, velocity m/s, accel bias m/s²]`
    x: Vec3,
    p: Mat3,
    last_imu_us: Option<u64>,
    last_time_us: u64,
    last_accel_ms2: f32,
    last_axial_accel_ms2: f32,
    baro_trusted: bool,
}

impl Estimator {
    pub const fn new(config: EstimatorConfig) -> Self {
        Self {
            config,
            phase: Phase::Calibrating(Calibration {
                pressure_sum: 0.0,
                pressure_count: 0,
                accel_sum: [0.0; 3],
                accel_count: 0,
            }),
            x: [0.0; 3],
            p: [[1.0, 0.0, 0.0], [0.0, 0.25, 0.0], [0.0, 0.0, 0.25]],
            last_imu_us: None,
            last_time_us: 0,
            last_accel_ms2: 0.0,
            last_axial_accel_ms2: 0.0,
            baro_trusted: true,
        }
    }

    pub fn on_sensor(&mut self, sensor: &SensorSample) {
        self.last_time_us = sensor.time_us;
        match sensor.reading {
            Reading::Imu { accel, gyro } => self.on_imu(sensor.time_us, accel, gyro),
            Reading::Baro { pressure_pa, .. } => self.on_baro(pressure_pa),
            // GNSS altitude is too coarse/laggy to help the vertical channel.
            Reading::Gnss { .. } => {}
        }
    }

    pub fn estimate(&self) -> Estimate {
        let [alt_m, vel_ms, _] = self.x;
        let up_body = match self.phase {
            Phase::Running { up_body, .. } => Some(up_body),
            Phase::Calibrating(_) => None,
        };
        let tilt_deg = up_body.map_or(0.0, |up| {
            acosf(dot(up, self.config.rocket_axis_body).clamp(-1.0, 1.0)).to_degrees()
        });
        Estimate {
            time_us: self.last_time_us,
            alt_m,
            vel_ms,
            accel_ms2: self.last_accel_ms2,
            axial_accel_ms2: self.last_axial_accel_ms2,
            tilt_deg,
            baro_trusted: self.baro_trusted,
            up_body,
        }
    }

    fn on_imu(&mut self, time_us: u64, accel: Vec3, gyro: Vec3) {
        let dt = self.imu_dt(time_us);
        let config = self.config;
        self.last_axial_accel_ms2 = dot(accel, config.rocket_axis_body);

        match &mut self.phase {
            Phase::Calibrating(cal) => {
                cal.accel_sum = add(cal.accel_sum, accel);
                cal.accel_count = cal.accel_count.saturating_add(1);
                self.try_finish_calibration();
            }
            Phase::Running { up_body, .. } => {
                let Some(dt) = dt else { return };

                // The world up vector, seen from a body rotating at ω, turns at -ω × up.
                let mut up = add(*up_body, scale(cross(*up_body, gyro), dt));

                let accel_norm = norm(accel);
                let stationary = fabsf(accel_norm - G) < config.stationary_accel_tolerance
                    && norm(gyro) < config.stationary_gyro_tolerance;
                if stationary && let Some(measured_up) = normalize(accel) {
                    let k = (config.stationary_correction_gain * dt).clamp(0.0, 1.0);
                    up = add(up, scale(sub(measured_up, up), k));
                }

                if let Some(up) = normalize(up) {
                    *up_body = up;
                }

                let vertical_accel = dot(accel, *up_body) - G;
                self.predict(vertical_accel, dt);
            }
        }
    }

    fn on_baro(&mut self, pressure_pa: f32) {
        match &mut self.phase {
            Phase::Calibrating(cal) => {
                cal.pressure_sum += pressure_pa;
                cal.pressure_count = cal.pressure_count.saturating_add(1);
                self.try_finish_calibration();
            }
            Phase::Running {
                ground_pressure_pa, ..
            } => {
                let ground = *ground_pressure_pa;
                self.update_baro_lockout();
                if self.baro_trusted
                    && let Some(alt) = pressure_altitude(pressure_pa, ground)
                {
                    self.update_altitude(alt);
                }
            }
        }
    }

    /// Time since the previous IMU sample, if it is usable for integration.
    fn imu_dt(&mut self, time_us: u64) -> Option<f32> {
        let previous = self.last_imu_us.replace(time_us)?;
        let dt_us = time_us.checked_sub(previous)?;
        #[expect(
            clippy::cast_precision_loss,
            reason = "dt is small; µs precision is plenty"
        )]
        let dt = dt_us as f32 * 1e-6;
        (dt > 0.0 && dt <= self.config.max_dt_s).then_some(dt)
    }

    fn try_finish_calibration(&mut self) {
        let Phase::Calibrating(cal) = self.phase else {
            return;
        };
        let needed = self.config.calibration_samples.max(1);
        if cal.pressure_count < needed || cal.accel_count < needed {
            return;
        }
        let ground_pressure_pa = cal.pressure_sum / f32::from(cal.pressure_count);
        let Some(up_body) = normalize(cal.accel_sum) else {
            // Degenerate accel data; start calibration again.
            self.phase = Phase::Calibrating(Calibration {
                pressure_sum: 0.0,
                pressure_count: 0,
                accel_sum: [0.0; 3],
                accel_count: 0,
            });
            return;
        };
        self.phase = Phase::Running {
            ground_pressure_pa,
            up_body,
        };
    }

    fn update_baro_lockout(&mut self) {
        let speed = fabsf(self.x[1]);
        if self.baro_trusted && speed > self.config.baro_lockout_enter_ms {
            self.baro_trusted = false;
        } else if !self.baro_trusted && speed < self.config.baro_lockout_exit_ms {
            self.baro_trusted = true;
        }
    }

    /// Propagate state and covariance by `dt` with vertical accel `u`.
    fn predict(&mut self, u: f32, dt: f32) {
        let [alt, vel, bias] = self.x;
        let accel = u - bias;
        let half_dt2 = 0.5 * dt * dt;
        self.x = [alt + vel * dt + accel * half_dt2, vel + accel * dt, bias];
        self.last_accel_ms2 = accel;

        // P = F P Fᵀ, using (F P)ᵀ = P Fᵀ for symmetric P.
        let mut p = apply_f(transpose(apply_f(self.p, dt)), dt);

        // Q = σa² g gᵀ + diag(0, 0, σb² dt), with g = [dt²/2, dt, 0].
        let qa = self.config.accel_noise * self.config.accel_noise;
        let qb = self.config.accel_bias_walk * self.config.accel_bias_walk * dt;
        p[0][0] += qa * half_dt2 * half_dt2;
        p[0][1] += qa * half_dt2 * dt;
        p[1][0] += qa * half_dt2 * dt;
        p[1][1] += qa * dt * dt;
        p[2][2] += qb;
        self.p = p;
    }

    /// Scalar Kalman update with a direct altitude measurement (H = [1 0 0]).
    fn update_altitude(&mut self, alt_m: f32) {
        let [row0, row1, row2] = self.p;
        let [p00, _, _] = row0;
        let [p10, _, _] = row1;
        let [p20, _, _] = row2;

        let s = p00 + self.config.baro_noise_m * self.config.baro_noise_m;
        if s <= 0.0 || !s.is_finite() {
            return;
        }
        let gain = [p00 / s, p10 / s, p20 / s];
        let innovation = alt_m - self.x[0];
        self.x = add(self.x, scale(gain, innovation));

        // P = (I - K H) P, then re-symmetrise against rounding drift.
        let [k0, k1, k2] = gain;
        let p = [
            sub(row0, scale(row0, k0)),
            sub(row1, scale(row0, k1)),
            sub(row2, scale(row0, k2)),
        ];
        self.p = symmetrise(p);
    }
}

/// Altitude above the reference pressure, via the standard-atmosphere formula.
fn pressure_altitude(pressure_pa: f32, ground_pressure_pa: f32) -> Option<f32> {
    if pressure_pa <= 0.0 || ground_pressure_pa <= 0.0 {
        return None;
    }
    let alt = 44_330.0 * (1.0 - powf(pressure_pa / ground_pressure_pa, 0.190_263));
    alt.is_finite().then_some(alt)
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax + bx, ay + by, az + bz]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax - bx, ay - by, az - bz]
}

fn scale(a: Vec3, s: f32) -> Vec3 {
    a.map(|v| v * s)
}

fn dot(a: Vec3, b: Vec3) -> f32 {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    ax * bx + ay * by + az * bz
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn norm(a: Vec3) -> f32 {
    sqrtf(dot(a, a))
}

fn normalize(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n > 1e-6 && n.is_finite()).then(|| scale(a, 1.0 / n))
}

/// Left-multiply by the state transition F = [[1, dt, -dt²/2], [0, 1, -dt], [0, 0, 1]].
fn apply_f(m: Mat3, dt: f32) -> Mat3 {
    let [r0, r1, r2] = m;
    [
        add(add(r0, scale(r1, dt)), scale(r2, -0.5 * dt * dt)),
        add(r1, scale(r2, -dt)),
        r2,
    ]
}

fn transpose(m: Mat3) -> Mat3 {
    let [[a, b, c], [d, e, f], [g, h, i]] = m;
    [[a, d, g], [b, e, h], [c, f, i]]
}

fn symmetrise(m: Mat3) -> Mat3 {
    let [r0, r1, r2] = m;
    let [c0, c1, c2] = transpose(m);
    [
        scale(add(r0, c0), 0.5),
        scale(add(r1, c1), 0.5),
        scale(add(r2, c2), 0.5),
    ]
}

#[cfg(test)]
impl Estimate {
    /// Stationary on the pad, calibrated, at `time_us`.
    pub(crate) fn at_rest(time_us: u64) -> Self {
        Self {
            time_us,
            alt_m: 0.0,
            vel_ms: 0.0,
            accel_ms2: 0.0,
            axial_accel_ms2: G,
            tilt_deg: 0.0,
            baro_trusted: true,
            up_body: Some([0.0, 0.0, 1.0]),
        }
    }
}

#[cfg(test)]
#[allow(
    clippy::arithmetic_side_effects,
    reason = "test timestamps cannot overflow"
)]
mod tests {
    use super::*;

    fn sample(time_us: u64, reading: Reading) -> SensorSample {
        SensorSample { time_us, reading }
    }

    fn calibrated(pressure_pa: f32) -> (Estimator, u64) {
        let mut est = Estimator::new(EstimatorConfig::DEFAULT);
        let mut t = 0;
        for _ in 0..EstimatorConfig::DEFAULT.calibration_samples {
            t += 10_000;
            est.on_sensor(&sample(
                t,
                Reading::Imu {
                    accel: [0.0, 0.0, G],
                    gyro: [0.0; 3],
                },
            ));
            est.on_sensor(&sample(
                t,
                Reading::Baro {
                    pressure_pa,
                    temp_c: 15.0,
                },
            ));
        }
        (est, t)
    }

    #[test]
    fn no_up_vector_until_calibrated() {
        let est = Estimator::new(EstimatorConfig::DEFAULT);
        let e = est.estimate();
        assert!(e.up_body.is_none());
    }

    #[test]
    fn stationary_on_pad_stays_at_zero() {
        let (mut est, mut t) = calibrated(101_325.0);
        let e = est.estimate();
        assert_eq!(e.up_body, Some([0.0, 0.0, 1.0]));
        assert!(e.tilt_deg < 0.1);

        for _ in 0..500 {
            t += 10_000;
            est.on_sensor(&sample(
                t,
                Reading::Imu {
                    accel: [0.0, 0.0, G],
                    gyro: [0.0; 3],
                },
            ));
            est.on_sensor(&sample(
                t,
                Reading::Baro {
                    pressure_pa: 101_325.0,
                    temp_c: 15.0,
                },
            ));
        }
        let e = est.estimate();
        assert!(fabsf(e.alt_m) < 0.5, "alt {}", e.alt_m);
        assert!(fabsf(e.vel_ms) < 0.5, "vel {}", e.vel_ms);
    }

    #[test]
    fn tracks_constant_upward_acceleration() {
        let (mut est, mut t) = calibrated(101_325.0);
        let a = 50.0;
        let duration_s = 2.0;
        let steps = 200;
        for _ in 0..steps {
            t += 10_000;
            est.on_sensor(&sample(
                t,
                Reading::Imu {
                    accel: [0.0, 0.0, G + a],
                    gyro: [0.0; 3],
                },
            ));
        }
        let e = est.estimate();
        let expected_v = a * duration_s;
        let expected_h = 0.5 * a * duration_s * duration_s;
        assert!(fabsf(e.vel_ms - expected_v) < 1.0, "vel {}", e.vel_ms);
        assert!(fabsf(e.alt_m - expected_h) < 2.0, "alt {}", e.alt_m);
    }

    #[test]
    fn baro_locks_out_at_transonic_speed() {
        let (mut est, mut t) = calibrated(101_325.0);
        for _ in 0..100 {
            t += 10_000;
            est.on_sensor(&sample(
                t,
                Reading::Imu {
                    accel: [0.0, 0.0, G + 300.0],
                    gyro: [0.0; 3],
                },
            ));
        }
        est.on_sensor(&sample(
            t,
            Reading::Baro {
                pressure_pa: 101_325.0,
                temp_c: 15.0,
            },
        ));
        let e = est.estimate();
        assert!(!e.baro_trusted);
        // A stale "on the ground" baro reading must not drag altitude down.
        assert!(e.alt_m > 100.0, "alt {}", e.alt_m);
    }

    #[test]
    fn pressure_altitude_matches_standard_atmosphere() {
        let alt = pressure_altitude(89_874.6, 101_325.0).unwrap_or(f32::NAN);
        assert!(fabsf(alt - 1000.0) < 5.0, "alt {alt}");
    }
}
