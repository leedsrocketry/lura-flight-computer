/// Version of the telemetry protocol. Bump this whenever the message format
/// changes, so the ground station can tell it is talking to old firmware.
pub const PROTOCOL_VERSION: u8 = 2;

#[derive(serde::Serialize, serde::Deserialize, Debug, Clone)]
pub struct Frame {
    pub header: Header,
    pub message: Message,
}

#[derive(serde::Serialize, serde::Deserialize, Debug, Clone)]
pub struct Header {
    /// will wrap around, incremented by one
    pub sequence: u16,
    /// time the frame was sent,
    /// may differ from reading time
    pub time_ms: u32,
}

#[derive(serde::Serialize, serde::Deserialize, Debug, Clone)]
pub enum Message {
    /// Flight computer status: mission state and vertical estimate.
    Flight {
        time_ms: u32,
        /// `StateId`; names come from the mission's `STATE_NAMES`.
        state: u8,
        /// Altitude above the pad, m.
        alt_m: f32,
        /// Vertical velocity, m/s, positive up.
        vel_ms: f32,
    },
    Imu {
        time_ms: u32,
        /// Body-frame specific force, cm/s².
        accel: [i16; 3],
        /// Body-frame angular rate, mrad/s.
        gyro: [i16; 3],
    },
    Baro {
        time_ms: u32,
        pressure_pa: u32,
        /// Temperature, centi-°C.
        temp_cc: i16,
    },
    Gps {
        time_ms: u32,
        lat_e7: i32,
        lon_e7: i32,
        alt_m: i32,
        sats: u8,
    },
}
