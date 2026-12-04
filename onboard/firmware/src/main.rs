#![no_std]
#![no_main]

mod rf;

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use embassy_stm32::{
    Config, Peri, bind_interrupts, dma,
    exti::{self, ExtiInput},
    gpio::{Level, Output, Pull, Speed},
    interrupt, peripherals,
    rcc::{Pll, PllMul, PllPreDiv, PllRDiv, PllSource, Sysclk},
    spi::{Config as SpiConfig, Spi},
    time::Hertz,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, Ticker, Timer};
use onboard_core::rf::RF;
use proto::rf::Message;
use {defmt_rtt as _, panic_probe as _};

use crate::rf::Sx1262Radio;

type Rf = RF<Sx1262Radio>;

// Route the interrupts used by async drivers to embassy's handlers.
bind_interrupts!(struct Irqs {
    EXTI1 => exti::InterruptHandler<interrupt::typelevel::EXTI1>;
    EXTI2 => exti::InterruptHandler<interrupt::typelevel::EXTI2>;
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
});

/// A queue that passes readings from the sensor task to the telemetry task.
/// It holds up to 16 readings; if it is full, the sender waits.
static READINGS: Channel<CriticalSectionRawMutex, Message, 16> = Channel::new();

/// Pretend sensor: produces a reading 10 times per second.
#[embassy_executor::task]
async fn sensor_task() {
    let mut ticker = Ticker::every(Duration::from_hz(10));
    loop {
        let message = Message::Imu {
            time_ms: rf::now_ms(),
            accel: [1, 0, 1],
            gyro: [0, 1, 0],
        };
        READINGS.send(message).await;
        ticker.next().await;
    }
}

/// Takes readings out of the channel and transmits them. While this task
/// waits on the radio, the others run.
#[embassy_executor::task]
async fn telemetry_task(radio: Sx1262Radio) {
    // The task owns the RF, so nothing needs to be borrowed for 'static.
    let mut rf = Rf::new(radio);
    loop {
        let message = READINGS.receive().await;
        if let Err(err) = rf.transmit_message(message, rf::now_ms()).await {
            warn!("TX failed: {}", defmt::Debug2Format(&err));
        }
    }
}

/// SX1262 wiring. Provisional; change to match the PCB.
///   SPI1: SCK=PA5  MISO=PA6  MOSI=PA7  NSS=PA4
///   RESET=PB0  BUSY=PB1 (EXTI1)  DIO1=PB2 (EXTI2)
/// BUSY and DIO1 must be on different EXTI line numbers.
struct RadioPins {
    spi: Peri<'static, peripherals::SPI1>,
    sck: Peri<'static, peripherals::PA5>,
    miso: Peri<'static, peripherals::PA6>,
    mosi: Peri<'static, peripherals::PA7>,
    nss: Peri<'static, peripherals::PA4>,
    reset: Peri<'static, peripherals::PB0>,
    busy: Peri<'static, peripherals::PB1>,
    busy_exti: Peri<'static, peripherals::EXTI1>,
    dio1: Peri<'static, peripherals::PB2>,
    dio1_exti: Peri<'static, peripherals::EXTI2>,
    tx_dma: Peri<'static, peripherals::DMA1_CH1>,
    rx_dma: Peri<'static, peripherals::DMA1_CH2>,
}

/// Bring up SPI, the control pins and the SX1262. Returns `None` (after
/// logging why) if any step fails.
async fn init_radio(p: RadioPins) -> Option<Sx1262Radio> {
    let mut spi_config = SpiConfig::default();
    spi_config.frequency = Hertz::mhz(8);
    let bus = Spi::new(p.spi, p.sck, p.mosi, p.miso, p.tx_dma, p.rx_dma, Irqs, spi_config);

    let nss = Output::new(p.nss, Level::High, Speed::VeryHigh);
    let reset = Output::new(p.reset, Level::High, Speed::Low);
    let busy = ExtiInput::new(p.busy, p.busy_exti, Pull::None, Irqs);
    let dio1 = ExtiInput::new(p.dio1, p.dio1_exti, Pull::Down, Irqs);

    let Ok(spi) = rf::spi_device(bus, nss);
    match Sx1262Radio::new(spi, reset, dio1, busy).await {
        Ok(radio) => Some(radio),
        Err(err) => {
            error!("SX1262 init error: {}", defmt::Debug2Format(&err));
            None
        }
    }
}

/// 170 MHz SYSCLK from the internal 16 MHz HSI: 16 / 4 * 85 / 2.
/// Swap `PllSource::HSI` for an HSE config once the board has a crystal.
fn clock_config() -> Config {
    let mut config = Config::default();
    config.rcc.pll = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL85,
        divp: None,
        divq: None,
        divr: Some(PllRDiv::DIV2),
    });
    config.rcc.sys = Sysclk::PLL1_R;
    config.rcc.boost = true; // required above 150 MHz
    config
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let p = embassy_stm32::init(clock_config());

    info!("onboard: telemetry protocol v{}", proto::rf::PROTOCOL_VERSION);

    match sensor_task() {
        Ok(token) => spawner.spawn(token),
        Err(err) => error!("could not start sensor_task: {}", err),
    }

    let radio_pins = RadioPins {
        spi: p.SPI1,
        sck: p.PA5,
        miso: p.PA6,
        mosi: p.PA7,
        nss: p.PA4,
        reset: p.PB0,
        busy: p.PB1,
        busy_exti: p.EXTI1,
        dio1: p.PB2,
        dio1_exti: p.EXTI2,
        tx_dma: p.DMA1_CH1,
        rx_dma: p.DMA1_CH2,
    };
    match init_radio(radio_pins).await {
        Some(radio) => match telemetry_task(radio) {
            Ok(token) => spawner.spawn(token),
            Err(err) => error!("could not start telemetry_task: {}", err),
        },
        // Keep flying without telemetry rather than halting.
        None => warn!("radio init failed; telemetry disabled"),
    }

    // main is a task too: use it as a once-per-second heartbeat.
    loop {
        info!("heartbeat: alive, uptime {} s", Instant::now().as_secs());
        Timer::after(Duration::from_secs(1)).await;
    }
}
