//! Radio link: turns `Message`s into framed bytes and hands them to a radio.
//!
//! The chip driver sits behind the [`Radio`] trait, implemented by the
//! firmware crate for real hardware and by test doubles on the host.

use proto::rf::{Frame, Header, Message};

/// Largest encoded frame we will send. The biggest `Message` is ~40 bytes
/// after postcard + COBS; LoRa itself allows 255.
pub const MAX_FRAME_LEN: usize = 64;

/// What the telemetry code needs from a radio chip.
#[allow(async_fn_in_trait)] // only used with concrete types, never `dyn` / `Send`-bounded
pub trait Radio {
    type Error: core::fmt::Debug;

    /// Send one packet and return once it is on air.
    async fn transmit(&mut self, payload: &[u8]) -> Result<(), Self::Error>;
}

#[allow(dead_code)] // payloads are only read through Debug
#[derive(Debug)]
pub enum Error<E> {
    /// The frame did not fit or could not be serialised.
    Coding(postcard::Error),
    /// The radio driver failed.
    Radio(E),
}

pub struct RF<R: Radio> {
    radio: R,
    sequence: u16,
}

impl<R: Radio> RF<R> {
    pub fn new(radio: R) -> Self {
        RF { radio, sequence: 0 }
    }

    pub fn radio(&self) -> &R {
        &self.radio
    }

    /// Stamp, encode (postcard + COBS) and transmit one message.
    /// `now_ms` is the send time, wrapped to 32 bits.
    pub async fn transmit_message(&mut self, message: Message, now_ms: u32) -> Result<(), Error<R::Error>> {
        self.sequence = self.sequence.wrapping_add(1);
        let frame = Frame {
            header: Header {
                sequence: self.sequence,
                time_ms: now_ms,
            },
            message,
        };

        let mut buf = [0u8; MAX_FRAME_LEN];
        let encoded = postcard::to_slice_cobs(&frame, &mut buf).map_err(Error::Coding)?;
        self.radio.transmit(encoded).await.map_err(Error::Radio)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::panic, clippy::arithmetic_side_effects)]
mod tests {
    extern crate std;

    use super::*;
    use embassy_futures::block_on;
    use std::vec::Vec;

    /// Records every payload instead of transmitting.
    #[derive(Default)]
    struct CaptureRadio {
        sent: Vec<Vec<u8>>,
    }

    impl Radio for CaptureRadio {
        type Error = core::convert::Infallible;

        async fn transmit(&mut self, payload: &[u8]) -> Result<(), Self::Error> {
            self.sent.push(payload.to_vec());
            Ok(())
        }
    }

    fn imu() -> Message {
        Message::Imu {
            time_ms: 5,
            accel: [1, -2, 3],
            gyro: [-4, 5, -6],
        }
    }

    #[test]
    fn frames_decode_and_sequence_increments() {
        let mut rf = RF::new(CaptureRadio::default());
        block_on(rf.transmit_message(imu(), 100)).unwrap();
        block_on(rf.transmit_message(imu(), 200)).unwrap();

        let sent = &rf.radio().sent;
        assert_eq!(sent.len(), 2);
        for (i, payload) in sent.iter().enumerate() {
            // COBS frames are zero-terminated and contain no other zeros.
            assert_eq!(payload.last(), Some(&0));
            assert!(payload.len() <= MAX_FRAME_LEN);

            let mut bytes = payload.clone();
            let frame: Frame = postcard::from_bytes_cobs(&mut bytes).unwrap();
            assert_eq!(usize::from(frame.header.sequence), i + 1);
            assert_eq!(frame.header.time_ms, if i == 0 { 100 } else { 200 });
            let Message::Imu { accel, gyro, .. } = frame.message else {
                panic!("wrong message variant");
            };
            assert_eq!(accel, [1, -2, 3]);
            assert_eq!(gyro, [-4, 5, -6]);
        }
    }
}
