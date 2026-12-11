#![no_std]
#![no_main]

mod outputs;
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
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    channel::{Channel, Sender},
};
use embassy_time::{Duration, Instant, Ticker, Timer};
use onboard_core::{
    flight::{FlightComputer, FlightConfig},
    hal::TelemetrySink,
    mission::{MISSION, STATE_NAMES, StateId},
    sensors::{Reading, SensorSample},
    telemetry::rf::RF,
};
use proto::rf::Message;
use {defmt_rtt as _, panic_probe as _};

use crate::{outputs::BoardOutputs, rf::Sx1262Radio};

type Rf = RF<Sx1262Radio>;

/// How often the control loop runs.
const CONTROL_RATE_HZ: u64 = 100;
const SAMPLE_QUEUE: usize = 32;
const TELEMETRY_QUEUE: usize = 16;

// Route the interrupts used by async drivers to embassy's handlers.
bind_interrupts!(struct Irqs {
    EXTI1 => exti::InterruptHandler<interrupt::typelevel::EXTI1>;
    EXTI2 => exti::InterruptHandler<interrupt::typelevel::EXTI2>;
    DMA1_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
    DMA1_CHANNEL2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
});

/// Sensor samples, from the sensor tasks to the control task.
static SAMPLES: Channel<CriticalSectionRawMutex, SensorSample, SAMPLE_QUEUE> = Channel::new();

/// Telemetry, from the control task to the radio task. The control loop never
/// waits on this: when it's full, messages are dropped (and counted).
static TELEMETRY: Channel<CriticalSectionRawMutex, Message, TELEMETRY_QUEUE> = Channel::new();

fn now_us() -> u64 {
    Instant::now().as_micros()
}

fn state_name(id: StateId) -> &'static str {
    STATE_NAMES.get(usize::from(id.0)).copied().unwrap_or("?")
}

/// Stand-in until real drivers exist: a rocket at rest on the pad, IMU at
/// 100 Hz and baro at 20 Hz.
#[embassy_executor::task]
async fn sensor_task() {
    let mut ticker = Ticker::every(Duration::from_hz(100));
    let mut until_baro: u8 = 0;
    loop {
        let time_us = now_us();
        SAMPLES
            .send(SensorSample {
                time_us,
                reading: Reading::Imu {
                    accel: [0.0, 0.0, 9.806_65],
                    gyro: [0.0; 3],
                },
            })
            .await;
        if until_baro == 0 {
            until_baro = 5;
            SAMPLES
                .send(SensorSample {
                    time_us,
                    reading: Reading::Baro {
                        pressure_pa: 101_325.0,
                        temp_c: 15.0,
                    },
                })
                .await;
        }
        until_baro = until_baro.saturating_sub(1);
        ticker.next().await;
    }
}

struct TelemetryQueue(Sender<'static, CriticalSectionRawMutex, Message, TELEMETRY_QUEUE>);

impl TelemetrySink for TelemetryQueue {
    fn push(&mut self, message: Message) -> bool {
        self.0.try_send(message).is_ok()
    }
}

/// Runs the flight computer: drains samples, then ticks at a fixed rate.
#[embassy_executor::task]
async fn control_task(mut pins: BoardOutputs) {
    let mut computer = FlightComputer::new(&MISSION, FlightConfig::DEFAULT, now_us());
    let mut telemetry = TelemetryQueue(TELEMETRY.sender());
    let mut ticker = Ticker::every(Duration::from_hz(CONTROL_RATE_HZ));
    info!("mission start: {}", state_name(computer.state_id()));
    loop {
        while let Ok(sample) = SAMPLES.try_receive() {
            computer.on_sample(&sample);
        }
        if let Some(change) = computer.tick(now_us(), &mut pins, &mut telemetry) {
            info!(
                "state {} -> {}",
                state_name(change.from),
                state_name(change.to)
            );
        }
        ticker.next().await;
    }
}

/// Sends queued telemetry. While this task waits on the radio, the others run.
#[embassy_executor::task]
async fn telemetry_task(radio: Sx1262Radio) {
    // The task owns the RF, so nothing needs to be borrowed for 'static.
    let mut rf = Rf::new(radio);
    loop {
        let message = TELEMETRY.receive().await;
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
    let bus = Spi::new(
        p.spi, p.sck, p.mosi, p.miso, p.tx_dma, p.rx_dma, Irqs, spi_config,
    );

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

    info!(
        "onboard: telemetry protocol v{}",
        proto::rf::PROTOCOL_VERSION
    );

    // Outputs start low; the flight computer sets them on its first tick.
    // Pins follow board.yaml `outputs:`.
    let pins = BoardOutputs {
        drogue: Output::new(p.PC6, Level::Low, Speed::Low),
        main: Output::new(p.PC7, Level::Low, Speed::Low),
        buzzer: Output::new(p.PB6, Level::Low, Speed::Low),
    };
    match control_task(pins) {
        Ok(token) => spawner.spawn(token),
        Err(err) => error!("could not start control_task: {}", err),
    }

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
