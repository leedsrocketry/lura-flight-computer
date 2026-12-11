//! Raw sensor samples, as produced by the firmware's drivers.

/// One reading from one sensor.
#[derive(Clone, Debug)]
pub struct SensorSample {
    /// µs since boot.
    pub time_us: u64,
    pub reading: Reading,
}

#[derive(Clone, Debug)]
pub enum Reading {
    /// Body frame. `accel` is specific force in m/s² (+1 g up at rest),
    /// `gyro` is angular rate in rad/s.
    Imu { accel: [f32; 3], gyro: [f32; 3] },
    Baro { pressure_pa: f32, temp_c: f32 },
    /// `lat`/`lon` in 1e-7 degrees.
    Gnss {
        lat: i32,
        lon: i32,
        alt_m: f32,
        sats: u8,
    },
}
