//! Board-specific radio drivers implementing [`onboard_core::hal::Radio`].
//!
//! The hardware is not designed yet, so [`Sx1262Radio`] targets the common
//! SX1262 (868 MHz EU) through the `lora-phy` crate; [`LogRadio`] is a
//! print-only stand-in.

use embassy_time::Instant;
use onboard_core::hal::Radio;

/// Carrier frequency: EU 868 MHz sub-band g1 (868.0-868.6 MHz, 1 % duty
/// cycle, 25 mW ERP). 868.1 MHz is the first standard LoRaWAN channel.
pub const FREQUENCY_HZ: u32 = 868_100_000;

/// Transmit power. 14 dBm is the EU default limit for the g1 sub-band.
pub const TX_POWER_DBM: i32 = 14;

/// Milliseconds since boot, deliberately wrapped to 32 bits (~49 days).
pub fn now_ms() -> u32 {
    let low_bits = Instant::now().as_millis() & u64::from(u32::MAX);
    u32::try_from(low_bits).unwrap_or(0)
}

/// Stand-in radio that prints instead of transmitting.
#[allow(dead_code)] // for bench testing without hardware
pub struct LogRadio;

impl Radio for LogRadio {
    type Error = core::convert::Infallible;

    async fn transmit(&mut self, payload: &[u8]) -> Result<(), Self::Error> {
        defmt::info!("radio(sim): {} bytes {=[u8]:02x}", payload.len(), payload);
        Ok(())
    }
}

// ---- SX1262 driver ---------------------------------------------------------

use embedded_hal_bus::spi::ExclusiveDevice;
use embassy_stm32::{
    exti::ExtiInput,
    gpio::Output,
    mode::Async,
    spi::{Spi, mode::Master},
};
use lora_phy::{
    LoRa,
    iv::GenericSx126xInterfaceVariant,
    mod_params::{Bandwidth, CodingRate, ModulationParams, PacketParams, RadioError, SpreadingFactor},
    sx126x::{self, Sx126x, Sx1262},
};

type SpiDev = ExclusiveDevice<Spi<'static, Async, Master>, Output<'static>, embassy_time::Delay>;
/// BUSY and DIO1 are EXTI inputs so the driver can `await` their edges.
type Iv = GenericSx126xInterfaceVariant<Output<'static>, ExtiInput<'static, Async>>;

/// Build the SPI device (bus + chip-select) for the radio.
pub fn spi_device(bus: Spi<'static, Async, Master>, cs: Output<'static>) -> Result<SpiDev, core::convert::Infallible> {
    ExclusiveDevice::new(bus, cs, embassy_time::Delay)
}

/// SX1262 over SPI. DIO2 drives the RF switch, as on most modules.
pub struct Sx1262Radio {
    lora: LoRa<Sx126x<SpiDev, Iv, Sx1262>, embassy_time::Delay>,
    modulation: ModulationParams,
    packet: PacketParams,
}

impl Sx1262Radio {
    pub async fn new(
        spi: SpiDev,
        reset: Output<'static>,
        dio1: ExtiInput<'static, Async>,
        busy: ExtiInput<'static, Async>,
    ) -> Result<Self, RadioError> {
        let iv = GenericSx126xInterfaceVariant::new(reset, dio1, busy, None, None)?;
        let config = sx126x::Config {
            chip: Sx1262,
            // Set to Some(..) if the module has a TCXO on DIO3 (e.g. Ebyte E22).
            tcxo_ctrl: None,
            use_dcdc: true,
            rx_boost: false,
        };
        // Private sync word: other LoRa networks (LoRaWAN) won't be decoded.
        let mut lora = LoRa::new(Sx126x::new(spi, iv, config), false, embassy_time::Delay).await?;
        let modulation =
            lora.create_modulation_params(SpreadingFactor::_7, Bandwidth::_125KHz, CodingRate::_4_5, FREQUENCY_HZ)?;
        let packet = lora.create_tx_packet_params(8, false, true, false, &modulation)?;
        Ok(Sx1262Radio { lora, modulation, packet })
    }
}

impl Radio for Sx1262Radio {
    type Error = RadioError;

    async fn transmit(&mut self, payload: &[u8]) -> Result<(), RadioError> {
        self.lora
            .prepare_for_tx(&self.modulation, &mut self.packet, TX_POWER_DBM, payload)
            .await?;
        self.lora.tx().await
    }
}
